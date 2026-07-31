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

#include "spi0.h"

/* =========================================================================
 * File-scope State
 * ========================================================================= */
static bool              s_initialized  = false;
static int               s_dma_ch_tx;
static int               s_dma_ch_rx;
static volatile uint32_t *s_spi_reg    = NULL;
static uint32_t          s_dma_xfer_n  = 0;   /* byte count of in-flight DMA */

/* =========================================================================
 * SPI Buffer Accessors (within the SPI region of the shared DMA buffer)
 * ========================================================================= */
static DMA_CB  *s_tx_cb(void)   { return (DMA_CB  *)((char *)pibase_get_spi_buf() + SPI_TX_CB_OFS);   }
static DMA_CB  *s_rx_cb(void)   { return (DMA_CB  *)((char *)pibase_get_spi_buf() + SPI_RX_CB_OFS);   }
static uint8_t *s_tx_data(void) { return (uint8_t *)((char *)pibase_get_spi_buf() + SPI_TX_DATA_OFS); }
static uint8_t *s_rx_data(void) { return (uint8_t *)((char *)pibase_get_spi_buf() + SPI_RX_DATA_OFS); }

/* =========================================================================
 * SPI0 Hardware Init / Reset
 * ========================================================================= */

/* Configure GPIO 7-11 to ALT0 (SPI0: CE1, CE0, MISO, MOSI, CLK) */
static void s_spi0_gpio_init(void)
{
    for (int p = 7; p <= 11; ++p)
        pibase_gpio_set_alt(p, 4 /* ALT0 */);
}

static void s_spi_hw_init(int clk_div)
{
    s_spi0_gpio_init();
    s_spi_reg[SPI_CS_REG] = SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_CLK]    = (uint32_t)clk_div;
    s_spi_reg[SPI_DLEN]   = 0;   /* 이전 실행이 남긴 DLEN 초기화 */
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;
}

static void s_spi_hw_reset(void)
{
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_DLEN]   = 0;
}

/* =========================================================================
 * Public API
 * ========================================================================= */
int init_spi_module(int clk_div, int dma_ch_tx, int dma_ch_rx)
{
    if (s_initialized) return 0;

    s_dma_ch_tx = dma_ch_tx;
    s_dma_ch_rx = dma_ch_rx;

    s_spi_reg = pibase_map_segment((uint32_t)PHYS_SPI0_BASE, PAGE_SIZE);
    if (!s_spi_reg) {
        fprintf(stderr, "spi: mmap failed at 0x%08lX\n",
                (unsigned long)PHYS_SPI0_BASE);
        return -1;
    }

    pibase_dma_enable_ch(dma_ch_tx);
    pibase_dma_enable_ch(dma_ch_rx);

    s_spi_hw_init(clk_div);

    s_initialized = true;
    return 0;
}

void spi_set_clkdiv(int clk_div)
{
    /* 런타임 SPI 클럭 분주 변경. 전송 사이에 호출. SPI freq = core_clk / clk_div.
     * MPU9250 등 config 레지스터 접근(≤1MHz)과 센서 데이터 읽기(≤20MHz)의
     * 클럭 한계가 달라, config 구간만 느리게 전환할 때 사용한다. */
    if (!s_initialized) return;
    s_spi_reg[SPI_CLK] = (uint32_t)clk_div;
}

void exit_spi_module(void)
{
    if (!s_initialized) return;

    s_spi_hw_reset();
    pibase_dma_reset_ch(s_dma_ch_tx);
    pibase_dma_reset_ch(s_dma_ch_rx);

    if (s_spi_reg) {
        munmap((void *)s_spi_reg, PAGE_SIZE);
        s_spi_reg = NULL;
    }

    s_initialized = false;
}

/* =========================================================================
 * spi_poll_xfer — CPU-polling SPI transfer
 * ========================================================================= */
int spi_poll_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (!s_initialized || !tx || len == 0) return -1;

    /* BCM SPI 의 DLEN 레지스터는 DMA 전용이지만, 이전 DMA 전송이 DLEN=N 을
     * 남긴 채 종료되면 poll 모드에서도 CS 가 N 바이트 동안 유지돼 TX FIFO 가
     * 비어도 0x00 이 추가 전송된다. MPU9250 SPI auto-increment 로 인접
     * 레지스터(GYRO_CONFIG 등)가 0x00 으로 오염되는 버그를 막는다.
     * DLEN=0 은 TA 세팅 직전에 써야 하며, CLEAR_TX|CLEAR_RX|TA 는 원자적으로
     * 한 번에 써야 BCM2835 SPI 하드웨어가 올바르게 동작한다. */
    s_spi_reg[SPI_DLEN]   = 0;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX |
                             SPI_CS_CLEAR_RX | SPI_CS_TA;

    size_t ti = 0, ri = 0;
    while (ti < len || ri < len) {
        uint32_t cs = s_spi_reg[SPI_CS_REG];
        while ((cs & SPI_CS_TXD) && ti < len) {
            s_spi_reg[SPI_FIFO] = tx[ti++];
            cs = s_spi_reg[SPI_CS_REG];
        }
        while ((cs & SPI_CS_RXD) && ri < len) {
            uint8_t b = (uint8_t)(s_spi_reg[SPI_FIFO] & 0xFFu);
            if (rx) rx[ri] = b;
            ri++;
            cs = s_spi_reg[SPI_CS_REG];
        }
    }

    while (!(s_spi_reg[SPI_CS_REG] & SPI_CS_DONE)) {}
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;
    return 0;
}

/* =========================================================================
 * spi_dma_xfer — DMA-driven SPI transfer
 *
 * TX DMA CB:  uncached memory  →  SPI FIFO   (paced by SPI TX DREQ)
 * RX DMA CB:  SPI FIFO         →  uncached memory  (paced by SPI RX DREQ)
 *
 * RX channel is started before TX to avoid losing the first byte.
 * ========================================================================= */
int spi_dma_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    if (!s_initialized)             return -1;
    if (!tx || !rx || n == 0 || n > SPI_MAX_XFER) return -1;

    /* 1. Build TX payload: 4-byte DMA header followed by data */
    uint8_t *td  = s_tx_data();
    uint32_t hdr = SPI_DMA_HDR(n, SPI_CS_CS0 | SPI_CS_TA);
    td[0] = (uint8_t)(hdr);
    td[1] = (uint8_t)(hdr >>  8);
    td[2] = (uint8_t)(hdr >> 16);
    td[3] = (uint8_t)(hdr >> 24);
    memcpy(td + 4, tx, n);

    /* 2. Prepare SPI: clear FIFOs, set DMAEN + ADCS */
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_DLEN]   = n;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_DMAEN | SPI_CS_ADCS;

    /* 3. TX DMA CB: memory → SPI FIFO */
    DMA_CB *tcb = s_tx_cb();
    memset(tcb, 0, sizeof(*tcb));
    tcb->ti       = SPI_TI_SRC_INC | SPI_TI_DEST_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_TX << SPI_TI_PERMAP_SHIFT);
    tcb->srce_ad  = pibase_convert_to_bus_addr(td);
    tcb->dest_ad  = BUS_SPI0_FIFO;
    tcb->txfr_len = 4 + n;     // header + data
    tcb->stride   = 0;
    tcb->next_cb  = 0;

    /* 4. RX DMA CB: SPI FIFO → memory */
    DMA_CB *rcb = s_rx_cb();
    memset(rcb, 0, sizeof(*rcb));
    rcb->ti       = SPI_TI_DEST_INC | SPI_TI_SRC_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_RX << SPI_TI_PERMAP_SHIFT);
    rcb->srce_ad  = BUS_SPI0_FIFO;
    rcb->dest_ad  = pibase_convert_to_bus_addr(s_rx_data());
    rcb->txfr_len = n;
    rcb->stride   = 0;
    rcb->next_cb  = 0;

    /* 5. Start RX first (must be ready before first byte arrives), then TX */
    pibase_dma_reset_ch(s_dma_ch_rx);
    pibase_dma_reset_ch(s_dma_ch_tx);
    pibase_dma_start_ch(s_dma_ch_rx, pibase_convert_to_bus_addr(rcb));
    pibase_dma_start_ch(s_dma_ch_tx, pibase_convert_to_bus_addr(tcb));

    /* 6. Wait for both channels (10 ms timeout each) */
    int ret = 0;
    if (pibase_dma_wait_ch(s_dma_ch_tx, 10000) < 0) ret = -1;
    if (pibase_dma_wait_ch(s_dma_ch_rx, 10000) < 0) ret = -1;

    /* 7. Deassert SPI CS */
    while (!(s_spi_reg[SPI_CS_REG] & SPI_CS_DONE)) {}
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;

    if (ret == 0)
        memcpy(rx, s_rx_data(), n);

    return ret;
}

/* =========================================================================
 * spi_dma_start — kick off a DMA SPI transfer without waiting (OOB-safe)
 * ========================================================================= */
int spi_dma_start(const uint8_t *tx, uint32_t n)
{
    return spi_dma_start_ex(tx, n, true);
}

int spi_dma_start_ex(const uint8_t *tx, uint32_t n, bool reset_channels)
{
    if (!s_initialized)             return -1;
    if (!tx || n == 0 || n > SPI_MAX_XFER) return -1;

    /* Build TX payload: 4-byte DMA header + data */
    uint8_t *td  = s_tx_data();
    uint32_t hdr = SPI_DMA_HDR(n, SPI_CS_CS0 | SPI_CS_TA);
    td[0] = (uint8_t)(hdr);
    td[1] = (uint8_t)(hdr >>  8);
    td[2] = (uint8_t)(hdr >> 16);
    td[3] = (uint8_t)(hdr >> 24);
    memcpy(td + 4, tx, n);

    /* Prepare SPI hardware */
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_DLEN]   = n;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_DMAEN | SPI_CS_ADCS;

    /* TX CB */
    DMA_CB *tcb = s_tx_cb();
    memset(tcb, 0, sizeof(*tcb));
    tcb->ti       = SPI_TI_SRC_INC | SPI_TI_DEST_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_TX << SPI_TI_PERMAP_SHIFT);
    tcb->srce_ad  = pibase_convert_to_bus_addr(td);
    tcb->dest_ad  = BUS_SPI0_FIFO;
    tcb->txfr_len = 4 + n;
    tcb->stride   = 0;
    tcb->next_cb  = 0;

    /* RX CB */
    DMA_CB *rcb = s_rx_cb();
    memset(rcb, 0, sizeof(*rcb));
    rcb->ti       = SPI_TI_DEST_INC | SPI_TI_SRC_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_RX << SPI_TI_PERMAP_SHIFT);
    rcb->srce_ad  = BUS_SPI0_FIFO;
    rcb->dest_ad  = pibase_convert_to_bus_addr(s_rx_data());
    rcb->txfr_len = n;
    rcb->stride   = 0;
    rcb->next_cb  = 0;

    /* Start RX before TX to avoid losing the first byte */
    if (reset_channels) {
        pibase_dma_reset_ch(s_dma_ch_rx);
        pibase_dma_reset_ch(s_dma_ch_tx);
    }
    pibase_dma_start_ch(s_dma_ch_rx, pibase_convert_to_bus_addr(rcb));
    pibase_dma_start_ch(s_dma_ch_tx, pibase_convert_to_bus_addr(tcb));

    s_dma_xfer_n = n;
    return 0;
}

/* =========================================================================
 * spi_dma_collect — poll DMA completion and copy RX data (OOB-safe)
 *
 * Returns  0  on success (data copied into rx).
 * Returns -1  on DMA error.
 * Returns -2  if transfer is still in progress (call again later).
 * ========================================================================= */
int spi_dma_collect(uint8_t *rx, uint32_t n)
{
    if (!s_initialized || !rx || s_dma_xfer_n == 0) return -1;

    /* Check TX channel — still active means DMA is running */
    if (pibase_dma_active_ch(s_dma_ch_tx)) return -2;
    if (pibase_dma_active_ch(s_dma_ch_rx)) return -2;

    /* Check for DMA errors */
    if (pibase_dma_error_ch(s_dma_ch_tx) || pibase_dma_error_ch(s_dma_ch_rx))
        return -1;

    /* Wait for SPI hardware to deassert (should be immediate) */
    while (!(s_spi_reg[SPI_CS_REG] & SPI_CS_DONE)) {}
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;

    uint32_t copy_n = (n < s_dma_xfer_n) ? n : s_dma_xfer_n;
    memcpy(rx, s_rx_data(), copy_n);
    s_dma_xfer_n = 0;
    return 0;
}
