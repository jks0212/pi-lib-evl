/*
 * MIT License
 *
 * Copyright (c) 2025 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include "spi1.h"

static volatile uint32_t *s_aux_reg = NULL;
static uint32_t           s_aux_clk_hz = 0;
static int                s_active_slot = -1;   /* 직전 전송이 실제로 프로그램해둔 디바이스 (-1=미상) */
static int                s_selected_slot = -1; /* CS를 유지한 분할 전송 중인 디바이스 */

typedef struct {
    bool     used;
    int      cs_gpio;
    uint32_t cntl0_base;   /* ENABLE|MSBF_OUT|mode 비트 — speed 만 매 전송 전 OR */
    uint32_t cntl1;
    uint32_t speed_field;  /* CNTL0_SPEED_MASK 에 들어갈 값 (이미 shift 적용됨) */
} spi1_dev_t;

static spi1_dev_t s_dev[SPI1_MAX_DEVICES];

/* GPIO19/20/21 을 ALT4(SPI1 MISO/MOSI/SCLK) 로 전환. CS 핀은 여기서 안 건드림. */
static void s_spi1_gpio_init(void)
{
    pibase_gpio_set_alt(19, 3 /* ALT4 */);
    pibase_gpio_set_alt(20, 3 /* ALT4 */);
    pibase_gpio_set_alt(21, 3 /* ALT4 */);
}

int spi1_init(uint32_t aux_clk_hz)
{
    s_aux_reg = pibase_map_segment((uint32_t)PHYS_AUX_BASE, PAGE_SIZE);
    if (!s_aux_reg) {
        fprintf(stderr, "spi1: mmap failed at 0x%08lX\n",
                (unsigned long)PHYS_AUX_BASE);
        return -1;
    }

    s_aux_clk_hz = aux_clk_hz;
    s_active_slot = -1;
    s_selected_slot = -1;
    for (int i = 0; i < SPI1_MAX_DEVICES; i++)
        s_dev[i].used = false;

    /* 이 채널("SPI1") 활성화 — bit1. 다른 AUX 서브블록(mini-UART bit0, "SPI2" bit2)
     * 은 건드리지 않도록 read-modify-write. */
    s_aux_reg[AUX_ENABLES] |= AUX_ENABLES_SPI1;

    s_spi1_gpio_init();

    /* CNTL0/1 초기값 — 디바이스별 값은 spi1_transfer 가 매번 다시 씀. 여기선
     * FIFO 클리어 + 비활성 상태로 안전하게 시작. */
    s_aux_reg[AUX_SPI1_CNTL0] = CNTL0_CLEARFIFO;
    s_aux_reg[AUX_SPI1_CNTL1] = 0;

    return 0;
}

int spi1_add_device(const Spi1DevCfg *cfg)
{
    if (!s_aux_reg)
        return -1;

    int slot = -1;
    for (int i = 0; i < SPI1_MAX_DEVICES; i++) {
        if (!s_dev[i].used) { slot = i; break; }
    }
    if (slot < 0)
        return -1;

    /* CS 핀 = plain GPIO 출력, 기본 비선택(high). ALT4 아님 — 소프트웨어가 직접 제어. */
    pibase_gpio_set_mode_output(cfg->cs_gpio);
    pibase_gpio_set(cfg->cs_gpio);

    uint32_t speed_field = 0;
    if (cfg->speed_hz > 0 && s_aux_clk_hz > 0) {
        uint32_t div = s_aux_clk_hz / (2u * cfg->speed_hz);
        speed_field = (div > 0) ? (div - 1) : 0;
    }
    if (speed_field > 0xFFFu)
        speed_field = 0xFFFu;   /* CNTL0_SPEED 는 12비트 폭 — 상한 클램프 */

    /* VAR_WIDTH 모드 사용 — Linux drivers/spi/spi-bcm2835aux.c 가 실제로 쓰는
     * 유일한 경로(고정폭/SHIFTLEN 모드는 커널도 안 씀, 검증되지 않아 회피).
     * 바이트 수(길이)는 CNTL0 가 아니라 매 IO 레지스터 write 에 실어 보낸다
     * (spi1_transfer 참조). */
    uint32_t cntl0 = CNTL0_ENABLE | CNTL0_VAR_WIDTH | CNTL0_MSBF_OUT;
    /*
     * PMW3901 uses mode 3: SCLK idles high and MISO is sampled on the rising
     * edge.  CNTL0_IN_RISING selects that input edge; OUT_RISING would sample
     * on the opposite edge and shift every received byte by one bit.
     */
    cntl0 |= cfg->cpol
           ? (CNTL0_CPOL | CNTL0_IN_RISING | CNTL0_OUT_RISING)
           : CNTL0_IN_RISING;

    s_dev[slot].used        = true;
    s_dev[slot].cs_gpio      = cfg->cs_gpio;
    s_dev[slot].cntl0_base   = cntl0;
    s_dev[slot].cntl1        = CNTL1_MSBF_IN;
    s_dev[slot].speed_field  = speed_field << CNTL0_SPEED_SHIFT;

    return slot;
}

int spi1_begin(int slot)
{
    if (slot < 0 || slot >= SPI1_MAX_DEVICES || !s_dev[slot].used || !s_aux_reg)
        return -1;
    if (s_selected_slot >= 0)
        return -1;

    spi1_dev_t *d = &s_dev[slot];

    /* mode+speed(CNTL0/1) 재프로그램은 "직전 호출과 다른 디바이스로 바뀌었을 때만"
     * 한다. 원래는 매 호출마다(같은 nRF24 를 반복 호출하는 경우까지) CLEARFIFO 를
     * 껐다 켜며 재설정했는데, 이 재설정 자체가 매 전송마다 고정 오버헤드로 붙어서
     * 하드웨어 SPI 로 바꾼 뒤에도 nrf24_rc_poll() 이 여전히 300µs대에 머무른 원인
     * 중 하나였다(바이트당 시프트 시간은 줄었는데 호출당 고정비용이 안 줄었음).
     * CLEARFIFO 는 원래 에러 복구용이지 정상 전송마다 필요한 게 아니다(같은
     * 디바이스로 계속 통신할 땐 매번 걸 필요 없음 — Linux 드라이버도 매 메시지가
     * 아니라 prepare_message 1회에서만 처리). */
    if (s_active_slot != slot) {
        s_aux_reg[AUX_SPI1_CNTL0] = d->cntl0_base | d->speed_field | CNTL0_CLEARFIFO;
        s_aux_reg[AUX_SPI1_CNTL1] = d->cntl1;
        s_aux_reg[AUX_SPI1_CNTL0] = d->cntl0_base | d->speed_field;   /* CLEARFIFO 해제 */
        s_active_slot = slot;
    }

    pibase_gpio_clear(d->cs_gpio);   /* CS 선택(active low) */
    s_selected_slot = slot;
    return 0;
}

int spi1_transfer_selected(int slot, const uint8_t *tx, uint8_t *rx, int len)
{
    if (slot < 0 || slot >= SPI1_MAX_DEVICES || !s_dev[slot].used ||
        !s_aux_reg || s_selected_slot != slot || len < 0)
        return -1;

    /* VAR_WIDTH 레지스터는 최대 3바이트/전송을 한 번의 IO write 로 묶을 수 있다
     * (bits[31:24]=길이(비트수) bits[23:0]=최대 3바이트, MSB-first) — Linux
     * bcm2835aux_wr_fifo 가 실제로 하는 배칭과 동일. 1바이트씩 레지스터
     * write+busy폴링+read 를 반복하던 예전 버전은 MMIO 왕복 횟수가 3배 많아
     * 클럭을 올려도 안 줄던 고정 오버헤드의 정체였다 — 청크 크기를 3으로 올려
     * 그 왕복 횟수 자체를 줄인다. */
    for (int i = 0; i < len; ) {
        int chunk = len - i;
        if (chunk > 3) chunk = 3;

        uint32_t data = (uint32_t)(chunk * 8) << 24;
        for (int k = 0; k < chunk; k++) {
            uint8_t out = tx ? tx[i + k] : 0xFFu;
            data |= (uint32_t)out << (8 * (2 - k));
        }
        s_aux_reg[AUX_SPI1_IO] = data;
        while (s_aux_reg[AUX_SPI1_STAT] & STAT_BUSY) { /* spin */ }

        /* IO 레지스터 read 는 항상 실행한다(수신 FIFO/래치를 비우는 역할까지
         * 겸함) — rx==NULL 이어도 읽어야 한다. 이전 버전의 실제 버그: 이 read
         * 자체를 "if (rx)" 안에 넣어서 rx=NULL 로 호출되는 reg_write_buf()(초기화
         * 중 RX_ADDR_P1/TX_ADDR 설정에 사용)/preload_ack()/announce_channel() 에서
         * read 가 통째로 스킵됐고, 그게 다음 청크·다음 전송에 안 좋은 상태를
         * 남겨 재현된 "초기화 실패"의 원인이었다. */
        uint32_t din = s_aux_reg[AUX_SPI1_IO];
        if (rx) {
            /* 수신 바이트는 청크 크기에 따라 다른 위치에서 나온다(count=1/2/3
             * read 규약, bcm2835aux_rd_fifo 참조) — fallthrough 없이 그대로 대응. */
            switch (chunk) {
            case 3: rx[i + 0] = (uint8_t)(din >> 16);
                    rx[i + 1] = (uint8_t)(din >> 8);
                    rx[i + 2] = (uint8_t)din;
                    break;
            case 2: rx[i + 0] = (uint8_t)(din >> 8);
                    rx[i + 1] = (uint8_t)din;
                    break;
            case 1: rx[i + 0] = (uint8_t)din;
                    break;
            }
        }
        i += chunk;
    }

    return 0;
}

int spi1_end(int slot)
{
    if (slot < 0 || slot >= SPI1_MAX_DEVICES || !s_dev[slot].used ||
        !s_aux_reg || s_selected_slot != slot)
        return -1;

    pibase_gpio_set(s_dev[slot].cs_gpio);     /* CS 해제 */
    s_selected_slot = -1;
    return 0;
}

int spi1_transfer(int slot, const uint8_t *tx, uint8_t *rx, int len)
{
    if (spi1_begin(slot) < 0)
        return -1;

    int rc = spi1_transfer_selected(slot, tx, rx, len);
    int end_rc = spi1_end(slot);
    return rc < 0 ? rc : end_rc;
}

void spi1_exit(void)
{
    if (!s_aux_reg)
        return;
    if (s_selected_slot >= 0)
        pibase_gpio_set(s_dev[s_selected_slot].cs_gpio);
    s_aux_reg[AUX_ENABLES] &= ~AUX_ENABLES_SPI1;
    munmap((void *)s_aux_reg, PAGE_SIZE);
    s_aux_reg = NULL;
    s_active_slot = -1;
    s_selected_slot = -1;
}
