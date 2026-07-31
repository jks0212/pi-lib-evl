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

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "pwm.h"        /* PWM_TI, DELAY_TI, PWM_CTL/RNG1/DMAC/FIF1, CM_PWM*,
                            * PWM_ENAB, PWM_CTL_USEF1, PWM_DMAC_ENAB/THRSHLD,
                            * DMA_CHAN(5), PHYS_PWM_BASE, PHYS_CLOCK_BASE,
                            * BUS_GPIO_BASE, GPSET0, GPCLR0, BUS_PWM_BASE, PWM_FIF1 */
#include "dshot.h"

#define DSHOT_BITS        16
#define EV_PER_FRAME      (DSHOT_BITS * 3)          /* 48: 비트마다 SET/CLR0/CLR1 */
#define CB_PER_FRAME      (EV_PER_FRAME * 2 + 1)    /* 이벤트당 gpio+delay, +idle */
#define IDLE_CB_IDX       (EV_PER_FRAME * 2)        /* 프레임 꼬리 idle CB 인덱스 */

/* 트리플 버퍼 — pwm.c(BUF_0/1/2)와 동일한 이유로 3개가 필요하다:
 * DMA 는 CB 를 로드하는 순간 next_cb 를 내부에 래치하므로, idle CB 실행 중에
 * 스플라이스가 떨어지면 구 프레임을 1회 더 재생하고 체인을 1노드 늦게 따라온다.
 * 매 사이클 send 시 DMA 가 (tail-1) 버퍼를 아직 읽고 있을 수 있어, 빌드 대상
 * (tail+1)은 세 번째 버퍼여야 충돌이 없다. */
#define DSHOT_NBUF        3

/* =========================================================================
 * DMA 버퍼 (PWM 영역) — CB 먼저(32-정렬), 뒤에 dummy/gpio 값
 * ========================================================================= */
typedef struct {
    DMA_CB   cb[CB_PER_FRAME];              /* [0] 32-정렬 */
    uint32_t dummy;                         /* delay src (임의값) */
    uint32_t gpio_val[EV_PER_FRAME];        /* 이벤트별 GPIO 마스크 */
} __attribute__((aligned(32))) DshotDmaBuf; /* 배열 원소도 32-정렬 유지 */

/* =========================================================================
 * File-scope state
 * ========================================================================= */
static bool     s_initialized = false;
static int      s_count       = 0;
static int      s_gpios[DSHOT_MAX_MOTORS];
static uint32_t s_pin_mask[DSHOT_MAX_MOTORS];
static uint32_t s_all_mask   = 0;

static volatile uint32_t *s_pwm_reg   = NULL;
static volatile uint32_t *s_clock_reg = NULL;
static DshotDmaBuf       *s_bufs      = NULL;   /* [DSHOT_NBUF] (PWM 영역) */
static int      s_tail    = 0;       /* 체인 꼬리 = 마지막으로 빌드된 버퍼 */
static bool     s_running = false;
static uint32_t s_stall_recover = 0; /* DMA 스톨 복구 횟수 (관측용) */

/* 속도별 1µs 그리드 근사 (µs) */
typedef struct {
    int         bit_us, t0h_us, t1h_us;
    int         kbit;
    const char *name;
} DshotSpec;

static const DshotSpec SPECS[DSHOT_SPEED_COUNT] = {
    [DSHOT_SPEED_150] = { 6, 2, 4, 167, "DShot150" },  /* ★검증·권장 */
    [DSHOT_SPEED_300] = { 3, 1, 2, 333, "DShot300" },  /* ⚠실험 전용: 간헐 지터
                                                              * (1µs 해상도 한계), 정밀
                                                              * 제어 부적합. 헤더 참조 */
};

static DshotSpec s_spec;                /* 선택된 속도 사양 */
static int       s_frame_high_us = 0;   /* 16×bit_us */
static int       s_idle_us       = 0;   /* period - frame_high */

/* 프레임 = frame_high + idle 로 프레임레이트 맞춤. 재전송 주파수는 init 의
 * frame_hz 인자(출처: esc_protocols.c PROTO_TABLE.freq_hz)로 결정된다. */
static int       s_frame_hz  = 0;
static int       s_period_us = 0;       /* 1e6 / s_frame_hz */

/* GPIO 레지스터 버스 주소 */
#define BUS_GPSET0   (BUS_GPIO_BASE + GPSET0)
#define BUS_GPCLR0   (BUS_GPIO_BASE + GPCLR0)
#define BUS_FIF1     (BUS_PWM_BASE + PWM_FIF1)

/* =========================================================================
 * DShot 프레임 인코딩
 * ========================================================================= */
static uint16_t build_frame(uint16_t value)
{
    uint16_t packet = (uint16_t)((value & 0x7FF) << 1);   /* telem=0 */
    uint16_t crc    = (uint16_t)((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F);
    return (uint16_t)((packet << 4) | crc);
}

/* =========================================================================
 * PWM 1MHz 페이서 구성 (pwm 계승)
 * ========================================================================= */
static void s_start_pwm_pacer(void)
{
    int div = pibase_clock_khz / 1000;   /* → 1 MHz */

    s_pwm_reg[REG_IDX(PWM_CTL)] = 0;
    usleep(10);
    s_clock_reg[REG_IDX(CM_PWMCTL)] = CM_PASSWORD | (1 << 5);       /* KILL */
    usleep(10);
    s_clock_reg[REG_IDX(CM_PWMDIV)] = CM_PASSWORD | (div << 12);
    usleep(10);
    s_clock_reg[REG_IDX(CM_PWMCTL)] = CM_PASSWORD | 6 | (1 << 4);   /* PLLD, ENAB */
    usleep(10);
    s_pwm_reg[REG_IDX(PWM_RNG1)] = 1;                               /* 1워드=1µs */
    usleep(10);
    s_pwm_reg[REG_IDX(PWM_DMAC)] = PWM_DMAC_ENAB | PWM_DMAC_THRSHLD;
    usleep(10);
    s_pwm_reg[REG_IDX(PWM_CTL)]  = PWM_CTL_USEF1 | PWM_ENAB;
    usleep(10);
}

static volatile uint32_t *s_dma_ch(void)
{
    return (volatile uint32_t *)
           ((uint8_t *)pibase_get_dma_reg() + DMA_CHAN * DMA_CHAN_STRIDE);
}

/* PWM FIFO clear + 재-ENAB. 클럭은 init 에서 이미 구동(BUSY). 이전 언더런
 * (GAPO) 으로 채널이 전송 정지에 고착되면 FIFO 를 비우고 재시작해야 복구된다.
 * 최초 시동 + 스톨 복구 전용(핫패스 아님). 스톨 복구는 OOB 컨텍스트에서 불릴
 * 수 있으므로 세틀 지연은 usleep(in-band syscall→SYSDEMOTE 강등)이 아니라
 * pibase_busy_wait_ns 를 쓴다. */
static void s_pwm_kick(void)
{
    s_pwm_reg[REG_IDX(PWM_CTL)]  = 0;              /* stop */
    pibase_busy_wait_ns(10000);
    s_pwm_reg[REG_IDX(PWM_CTL)]  = (1u << 6);      /* CLRF1: clear FIFO */
    pibase_busy_wait_ns(10000);
    s_pwm_reg[REG_IDX(PWM_DMAC)] = PWM_DMAC_ENAB | PWM_DMAC_THRSHLD;
    pibase_busy_wait_ns(10000);
    s_pwm_reg[REG_IDX(PWM_CTL)]  = PWM_CTL_USEF1 | PWM_ENAB;
    pibase_busy_wait_ns(10000);
}

/* pwm 의 검증된 시작 시퀀스: END clear → DEBUG 에러비트 clear → ACTIVE.
 * pibase_dma_start_ch(=CB_AD, CS=ACTIVE|END 한 번) 는 잔류 에러비트를 안 지워
 * 이전 언더런 에러가 남으면 DMA 가 즉시 정지 → 신호 부재.
 * s_pwm_kick 과 마찬가지로 최초 시동 + 스톨 복구 전용, OOB-safe 세틀. */
static void s_start_dma_seq(const DshotDmaBuf *b)
{
    volatile uint32_t *c = s_dma_ch();
    c[REG_IDX(DMA_CB_AD)] = pibase_convert_to_bus_addr((void *)&b->cb[0]);
    pibase_busy_wait_ns(10000);
    c[REG_IDX(DMA_CS)]    = 2;   /* clear END */
    pibase_busy_wait_ns(10000);
    c[REG_IDX(DMA_DEBUG)] = 7;   /* clear READ/FIFO/READ_LAST error bits */
    pibase_busy_wait_ns(10000);
    c[REG_IDX(DMA_CS)]    = 1;   /* ACTIVE */
    pibase_busy_wait_ns(10000);
}

/* =========================================================================
 * 프레임 CB 체인 빌드 — 이벤트 그리드를 GPIO CB + delay CB 로.
 * b 는 DMA 가 현재 읽고 있지 않은 버퍼여야 한다(트리플 버퍼 순환이 보장).
 * 완성된 체인은 자기 idle → 자기 cb[0] 으로 self-loop 한다.
 * ========================================================================= */
static void s_build(DshotDmaBuf *b, const uint16_t *values)
{
    uint16_t frame[DSHOT_MAX_MOTORS];
    for (int m = 0; m < s_count; m++)
        frame[m] = build_frame(values[m]);

    /* 이벤트별 GPIO 마스크: 비트 i → SET(all), CLR0(0핀), CLR1(1핀) */
    for (int i = 0; i < DSHOT_BITS; i++) {
        uint32_t clr0 = 0, clr1 = 0;
        uint16_t bitsel = (uint16_t)(1u << (15 - i));   /* MSB first */
        for (int m = 0; m < s_count; m++) {
            if (frame[m] & bitsel) clr1 |= s_pin_mask[m];
            else                   clr0 |= s_pin_mask[m];
        }
        b->gpio_val[i * 3 + 0] = s_all_mask;   /* SET  at iT      */
        b->gpio_val[i * 3 + 1] = clr0;         /* CLR0 at iT+T0H  */
        b->gpio_val[i * 3 + 2] = clr1;         /* CLR1 at iT+T1H  */
    }

    /* 이벤트 e: gpio_cb(mask→GPSET0/GPCLR0) + delay_cb(간격 µs).
     * SET→CLR0=T0H, CLR0→CLR1=T1H-T0H, CLR1→다음SET=T-T1H.
     * 150(6/2/4)이면 세 간격 모두 2µs, 300(3/1/2)이면 모두 1µs 로 균일. */
    const int seg_us[3] = {
        s_spec.t0h_us,                     /* SET  → CLR0 */
        s_spec.t1h_us - s_spec.t0h_us,     /* CLR0 → CLR1 */
        s_spec.bit_us - s_spec.t1h_us,     /* CLR1 → 다음 SET */
    };

    for (int e = 0; e < EV_PER_FRAME; e++) {
        DMA_CB *gpio_cb  = &b->cb[e * 2];
        DMA_CB *delay_cb = &b->cb[e * 2 + 1];
        int slot = e % 3;   /* 0=SET, 1=CLR0, 2=CLR1 */

        /* gpio 쓰기도 PWM DREQ 페이싱(PWM_TI). delay_cb 가 FIFO 를 채워 거의
         * full 이 된 뒤, PWM 이 클럭으로 1워드 소비해 여유가 생기는 순간 이 엣지
         * 가 실행된다 → 엣지가 PWM 하드웨어 클럭(1MHz) 그리드에 락되어 지터
         * 10ns 급(pwm 과 동일 특성). no-DREQ(DELAY_TI)로 하면 엣지가 버스 도착
         * 시각에 실행돼 200ns 급 지터가 노출됨(실측 확인). 데드락(첫 gpio 가
         * DREQ 를 못 받아 교착)은 s_pwm_kick 의 CLRF 가 FIFO 를 비워 DREQ 를
         * 활성화함으로써 방지한다 — 그게 데드락의 실제 원인(GAPO 고착)이었다. */
        gpio_cb->ti       = PWM_TI;
        gpio_cb->srce_ad  = pibase_convert_to_bus_addr(&b->gpio_val[e]);
        gpio_cb->dest_ad  = (slot == 0) ? BUS_GPSET0 : BUS_GPCLR0;
        gpio_cb->txfr_len = 4;
        gpio_cb->stride   = 0;
        gpio_cb->next_cb  = pibase_convert_to_bus_addr(delay_cb);
        gpio_cb->debug    = 0;
        gpio_cb->unused   = 0;

        delay_cb->ti       = PWM_TI;
        delay_cb->srce_ad  = pibase_convert_to_bus_addr(&b->dummy);
        delay_cb->dest_ad  = BUS_FIF1;
        delay_cb->txfr_len = 4u * (uint32_t)seg_us[slot];   /* µs → 워드×4 */
        delay_cb->stride   = 0;
        delay_cb->debug    = 0;
        delay_cb->unused   = 0;

        if (e < EV_PER_FRAME - 1)
            delay_cb->next_cb = pibase_convert_to_bus_addr(&b->cb[e * 2 + 2]);
        else
            delay_cb->next_cb = pibase_convert_to_bus_addr(&b->cb[IDLE_CB_IDX]);  /* idle */
    }

    /* idle CB: 프레임 끝 → idle µs 지연 → 프레임 시작(self-loop).
     * 다음 send 가 이 next_cb 를 새 버퍼로 스플라이스할 때까지 같은 프레임을
     * 자율 반복한다. */
    DMA_CB *idle = &b->cb[IDLE_CB_IDX];
    idle->ti       = PWM_TI;
    idle->srce_ad  = pibase_convert_to_bus_addr(&b->dummy);
    idle->dest_ad  = BUS_FIF1;
    idle->txfr_len = 4u * (uint32_t)s_idle_us;
    idle->stride   = 0;
    idle->next_cb  = pibase_convert_to_bus_addr(&b->cb[0]);   /* 루프 */
    idle->debug    = 0;
    idle->unused   = 0;
    __sync_synchronize();
}

/* =========================================================================
 * Public API
 * ========================================================================= */
/* idle 갭 하한 — ESC 프레임 경계 리셋 마진(경험적 안전선). 이 미만으로
 * 좁히려면 해당 ESC 에서 프레임 동기 유지를 스코프로 실측 후 낮출 것. */
#define DSHOT_MIN_IDLE_US 20

int dshot_init(const int *gpios, int count, DshotSpeed speed, int frame_hz)
{
    if (s_initialized) return 0;
    if (!gpios || count < 1 || count > DSHOT_MAX_MOTORS) {
        fprintf(stderr, "dshot_init: motor count 1-%d, got %d\n",
                DSHOT_MAX_MOTORS, count);
        return -1;
    }
    if (speed < 0 || speed >= DSHOT_SPEED_COUNT) {
        fprintf(stderr, "dshot_init: invalid speed %d\n", speed);
        return -1;
    }
    if (frame_hz < 1 || frame_hz > 1000000) {
        fprintf(stderr, "dshot_init: invalid frame_hz %d\n", frame_hz);
        return -1;
    }
    s_spec          = SPECS[speed];
    s_frame_high_us = DSHOT_BITS * s_spec.bit_us;
    s_frame_hz      = frame_hz;
    s_period_us     = 1000000 / frame_hz;
    s_idle_us       = s_period_us - s_frame_high_us;
    if (s_idle_us < DSHOT_MIN_IDLE_US) {
        fprintf(stderr, "dshot_init: idle %dµs < min %dµs (frame %dµs, period %dµs)"
                " — frame_hz %d 과속\n",
                s_idle_us, DSHOT_MIN_IDLE_US, s_frame_high_us, s_period_us,
                frame_hz);
        return -1;
    }
    for (int i = 0; i < count; i++) {
        if (gpios[i] < 1 || gpios[i] > 27) {
            fprintf(stderr, "dshot_init: GPIO %d out of bank0 range (1-27)\n",
                    gpios[i]);
            return -1;
        }
    }

    s_pwm_reg   = pibase_map_segment((uint32_t)PHYS_PWM_BASE,   PAGE_SIZE);
    s_clock_reg = pibase_map_segment((uint32_t)PHYS_CLOCK_BASE, PAGE_SIZE);
    if (!s_pwm_reg || !s_clock_reg) {
        fprintf(stderr, "dshot_init: mmap failed\n");
        if (s_pwm_reg)   munmap((void *)s_pwm_reg,   PAGE_SIZE);
        if (s_clock_reg) munmap((void *)s_clock_reg, PAGE_SIZE);
        s_pwm_reg = s_clock_reg = NULL;
        return -1;
    }

    s_bufs = (DshotDmaBuf *)pibase_get_pwm_buf();   /* 페이지 정렬 → 32-정렬 충족 */
    memset(s_bufs, 0, sizeof(DshotDmaBuf) * DSHOT_NBUF);
    s_tail = 0;

    s_count    = count;
    s_all_mask = 0;
    for (int i = 0; i < count; i++) {
        s_gpios[i]    = gpios[i];
        s_pin_mask[i] = 1u << gpios[i];
        s_all_mask   |= s_pin_mask[i];
        pibase_gpio_set_mode_output(gpios[i]);
    }
    pibase_gpio_clear_mask(s_all_mask);   /* idle low */

    s_start_pwm_pacer();
    pibase_dma_enable_ch(DMA_CHAN);
    pibase_dma_reset_ch(DMA_CHAN);

    s_initialized = true;

    /* 워밍업: value 0 프레임 1회 */
    uint16_t z[DSHOT_MAX_MOTORS] = { 0 };
    dshot_send(z);

    printf("dshot: init OK (DMA→GPIO, 1µs pacer)  %s~%dkbit  ch=%d\n"
           "  bit T=%dµs T0H=%d T1H=%d  frame=%dµs+idle%dµs (%dHz)\n",
           s_spec.name, s_spec.kbit, s_count,
           s_spec.bit_us, s_spec.t0h_us, s_spec.t1h_us,
           s_frame_high_us, s_idle_us, s_frame_hz);
    return 0;
}

int dshot_send(const uint16_t *values)
{
    if (!s_initialized || !values) return -1;

    /* --- 최초 시동 (dshot_init 워밍업, in-band 1회) --- */
    if (!s_running) {
        s_build(&s_bufs[0], values);
        s_tail = 0;
        s_pwm_kick();                    /* FIFO clear + PWM 시작 */
        s_start_dma_seq(&s_bufs[0]);     /* DMA active */
        s_running = true;
        return 0;
    }

    /* --- 핫패스: 무정지 스플라이스 (pwm.c 방식, OOB-safe) ---
     * DMA 를 멈추지 않는다. 새 프레임 체인을 유휴 버퍼에 빌드한 뒤, 현재
     * 꼬리 버퍼의 idle CB next_cb 만 새 체인으로 돌린다. DMA 는 진행 중인
     * 프레임을 끝내고(idle CB 를 이미 래치했다면 한 번 더 재생하고) 새
     * 체인으로 넘어간다 → 반영 지연 최대 ~2 프레임(1ms), 정지/재시작·세틀
     * 대기·GAPO 복구가 전부 불필요해져 syscall 0회·수 µs 에 끝난다. */
    int next = (s_tail + 1) % DSHOT_NBUF;
    s_build(&s_bufs[next], values);      /* 끝에 __sync_synchronize() 포함 */

    s_bufs[s_tail].cb[IDLE_CB_IDX].next_cb =
        pibase_convert_to_bus_addr(&s_bufs[next].cb[0]);   /* 스플라이스 */
    __sync_synchronize();
    s_tail = next;

    /* --- 스톨 안전망 --- 정상 경로에선 DMA 가 영원히 돌아 ACTIVE 가 유지된다.
     * (구 설계의 매프레임 kick 이 갖던 자가복구 성질을 희귀 경로로 보존.
     *  kick/start 는 busy-wait 세틀이라 OOB 에서도 안전, ~80µs 소요) */
    if (!pibase_dma_active_ch(DMA_CHAN)) {
        s_stall_recover++;
        s_pwm_kick();
        s_start_dma_seq(&s_bufs[s_tail]);
    }
    return 0;
}

void dshot_exit(void)
{
    if (!s_initialized) return;

    uint16_t z[DSHOT_MAX_MOTORS] = { 0 };
    dshot_send(z);
    /* 스플라이스 반영 지연(최대 ~2프레임: idle 래치 재생 + 전환) + 0-프레임
     * 1회 방출을 덮도록 3주기 대기. (in-band 종료 경로라 usleep 무방) */
    usleep(3 * s_period_us);

    pibase_dma_reset_ch(DMA_CHAN);
    s_pwm_reg[REG_IDX(PWM_CTL)] = 0;
    usleep(10);
    pibase_gpio_clear_mask(s_all_mask);   /* 전 핀 low */

    if (s_pwm_reg)   { munmap((void *)s_pwm_reg,   PAGE_SIZE); s_pwm_reg   = NULL; }
    if (s_clock_reg) { munmap((void *)s_clock_reg, PAGE_SIZE); s_clock_reg = NULL; }

    s_initialized = false;
    s_running = false;
    s_count = 0;
}

void dshot_dump(void)
{
    if (!s_pwm_reg || !s_clock_reg) {
        printf("dshot_dump: not initialized\n");
        return;
    }
    volatile uint32_t *c = s_dma_ch();
    uint32_t ctl = s_pwm_reg[REG_IDX(PWM_CTL)];
    uint32_t cmc = s_clock_reg[REG_IDX(CM_PWMCTL)];
    uint32_t cmd = s_clock_reg[REG_IDX(CM_PWMDIV)];

    printf("---- dshot dump ----\n");
    printf("speed=%s (T=%dµs T0H=%d T1H=%d, frame=%dµs+idle%dµs)\n",
           s_spec.name, s_spec.bit_us, s_spec.t0h_us, s_spec.t1h_us,
           s_frame_high_us, s_idle_us);
    printf("PWM_CTL=0x%08X  PWM_STA=0x%08X  PWM_DMAC=0x%08X  PWM_RNG1=%u\n",
           ctl, s_pwm_reg[REG_IDX(PWM_STA)],
           s_pwm_reg[REG_IDX(PWM_DMAC)], s_pwm_reg[REG_IDX(PWM_RNG1)]);
    printf("  PWM_STA: STA1=%d FULL=%d EMPTY=%d WERR=%d RERR=%d GAPO=%d BERR=%d\n",
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 9)),
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 0)),
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 1)),
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 2)),
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 3)),
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 4)),
           !!(s_pwm_reg[REG_IDX(PWM_STA)] & (1 << 8)));
    uint32_t divi = (cmd >> 12) & 0xFFF;
    printf("CM_PWMCTL=0x%08X(BUSY=%d)  CM_PWMDIV=0x%08X(DIVI=%u)  → %d kHz pacer\n",
           cmc, !!(cmc & (1 << 7)), cmd, divi,
           divi ? pibase_clock_khz / (int)divi : 0);
    printf("DMA ch%d: CS=0x%08X CB_AD=0x%08X DEBUG=0x%08X  (active=%d)\n",
           DMA_CHAN, c[REG_IDX(DMA_CS)], c[REG_IDX(DMA_CB_AD)],
           c[REG_IDX(DMA_DEBUG)], pibase_dma_active_ch(DMA_CHAN));
    printf("buf: tail=%d/%d  stall_recover=%u\n",
           s_tail, DSHOT_NBUF, s_stall_recover);
    volatile uint32_t *gpio = pibase_get_gpio_reg();
    if (gpio) {
        printf("FSEL   :");
        for (int i = 0; i < s_count; i++) {
            int g = s_gpios[i];
            printf(" GPIO%d=%u", g, (gpio[g / 10] >> ((g % 10) * 3)) & 7);
        }
        printf("  (1=output 정상)\n");
    }
    printf("--------------------------\n");
}
