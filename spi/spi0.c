/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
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

static bool              s_initialized  = false;
static int               s_dma_ch_tx;
static int               s_dma_ch_rx;
static volatile uint32_t *s_spi_reg    = NULL;
static uint32_t          s_dma_xfer_n  = 0;   /* byte count of in-flight DMA */

/* spi_pio_* — the open CPU-driven transfer */
#define SPI_PIO_FIFO_BYTES 64u
static struct {
    const uint8_t *tx;
    uint8_t       *rx;
    uint32_t       n, ti, ri;
    bool           open;
} s_pio;

static DMA_CB  *s_tx_cb(void)   { return (DMA_CB  *)((char *)pibase_get_spi_buf() + SPI_TX_CB_OFS);   }
static DMA_CB  *s_rx_cb(void)   { return (DMA_CB  *)((char *)pibase_get_spi_buf() + SPI_RX_CB_OFS);   }
static uint8_t *s_tx_data(void) { return (uint8_t *)((char *)pibase_get_spi_buf() + SPI_TX_DATA_OFS); }
static uint8_t *s_rx_data(void) { return (uint8_t *)((char *)pibase_get_spi_buf() + SPI_RX_DATA_OFS); }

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
    s_spi_reg[SPI_DLEN]   = 0;   /* clear any DLEN left by a previous run */
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;
}

static void s_spi_hw_reset(void)
{
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_DLEN]   = 0;
}

int init_spi_module(int clk_div, int dma_ch_tx, int dma_ch_rx)
{
    if (s_initialized) return 0;

    if (!pibase_has_dmabuf()) {
        fprintf(stderr, "spi0: init_pilib(PIBASE_INIT_DMABUF) is required "
                        "(DMA CB/payload buffer not mapped)\n");
        return -1;
    }

    if (!pibase_dma_ch_usable(dma_ch_tx) || !pibase_dma_ch_usable(dma_ch_rx)) {
        fprintf(stderr, "spi0: DMA channel %d/%d is kept by the firmware "
                        "(brcm,dma-channel-mask)\n", dma_ch_tx, dma_ch_rx);
        return -1;
    }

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
    /* Change the SPI clock divider at runtime, between transfers.
     * SPI freq = core_clk / clk_div. Useful on devices whose config-register
     * access and bulk reads have different clock limits, to slow only the
     * config phase. */
    if (!s_initialized) return;
    s_spi_reg[SPI_CLK] = (uint32_t)clk_div;
}

int spi_clkdiv_for_hz(int hz)
{
    /* Round up so SCLK stays at or below hz, then up to even: the hardware
     * drops the low bit of CDIV. */
    int core = pibase_core_clock_hz();
    if (hz <= 0) hz = 1;
    long div = ((long)core + hz - 1) / hz;
    if (div & 1) div++;
    if (div < 2) div = 2;
    if (div > 0xFFFE) div = 0xFFFE;
    return (int)div;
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

int spi_poll_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (!s_initialized || !tx || len == 0 || s_pio.open) return -1;

    /* The BCM SPI DLEN register is meant for DMA, but if a previous DMA
     * transfer ended leaving DLEN=N, poll mode also holds CS for N bytes and
     * keeps shifting 0x00 even once the TX FIFO is empty. Clearing it prevents
     * neighbouring registers being corrupted with 0x00 on devices that use
     * auto-increment. DLEN=0 must be written immediately before setting TA,
     * and CLEAR_TX|CLEAR_RX|TA must go out in one atomic write for the BCM2835
     * SPI hardware to behave. */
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
 * spi_pio_* — non-blocking CPU-driven transfer
 *
 * Same register sequence as spi_poll_xfer, split so the caller never waits:
 * the FIFOs (64 bytes each way) absorb the gap between polls. The shift clock
 * stops by itself when the TX FIFO runs dry or the RX FIFO is full, so a late
 * poll only delays the transfer; it never loses or adds bytes.
 * ========================================================================= */
static void pio_move(void)
{
    uint32_t cs = s_spi_reg[SPI_CS_REG];
    while ((cs & SPI_CS_RXD) && s_pio.ri < s_pio.n) {
        s_pio.rx[s_pio.ri++] = (uint8_t)(s_spi_reg[SPI_FIFO] & 0xFFu);
        cs = s_spi_reg[SPI_CS_REG];
    }
    while ((cs & SPI_CS_TXD) && s_pio.ti < s_pio.n) {
        s_spi_reg[SPI_FIFO] = s_pio.tx[s_pio.ti++];
        cs = s_spi_reg[SPI_CS_REG];
    }
}

int spi_pio_start(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    if (!s_initialized || !tx || !rx || n == 0) return -1;
    if (s_pio.open || s_dma_xfer_n != 0) return -1;
    s_pio.tx = tx;
    s_pio.rx = rx;
    s_pio.n  = n;
    s_pio.ti = 0;
    s_pio.ri = 0;
    s_pio.open = true;
    /* DLEN=0 and one atomic CLEAR|TA write, as in spi_poll_xfer. */
    s_spi_reg[SPI_DLEN]   = 0;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX |
                             SPI_CS_CLEAR_RX | SPI_CS_TA;
    /* The TX FIFO was just cleared, so its 64 bytes take writes without a TXD
     * check each (as the Linux driver does); polls top up the rest. */
    uint32_t blind = n < SPI_PIO_FIFO_BYTES ? n : SPI_PIO_FIFO_BYTES;
    while (s_pio.ti < blind)
        s_spi_reg[SPI_FIFO] = tx[s_pio.ti++];
    return 0;
}

int spi_pio_poll(void)
{
    if (!s_pio.open) return -1;
    pio_move();
    if (s_pio.ri < s_pio.n) return (int)s_pio.ri;
    /* The last byte is in, so the shift is over; DONE follows within a clock.
     * Bounded so a wedged peripheral cannot hang an RT caller. */
    for (int i = 0; i < 1000 && !(s_spi_reg[SPI_CS_REG] & SPI_CS_DONE); i++) {}
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;
    s_pio.open = false;
    return (int)s_pio.n;
}

void spi_pio_abort(void)
{
    if (!s_pio.open) return;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;
    s_pio.open = false;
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
    if (!s_initialized || s_pio.open) return -1;
    if (!tx || !rx || n == 0 || n > SPI_MAX_XFER) return -1;

    uint8_t *td  = s_tx_data();
    uint32_t hdr = SPI_DMA_HDR(n, SPI_CS_CS0 | SPI_CS_TA);
    td[0] = (uint8_t)(hdr);
    td[1] = (uint8_t)(hdr >>  8);
    td[2] = (uint8_t)(hdr >> 16);
    td[3] = (uint8_t)(hdr >> 24);
    memcpy(td + 4, tx, n);

    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_DLEN]   = n;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_DMAEN | SPI_CS_ADCS;

    DMA_CB *tcb = s_tx_cb();
    memset(tcb, 0, sizeof(*tcb));
    tcb->ti       = SPI_TI_SRC_INC | SPI_TI_DEST_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_TX << SPI_TI_PERMAP_SHIFT);
    tcb->srce_ad  = pibase_convert_to_bus_addr(td);
    tcb->dest_ad  = BUS_SPI0_FIFO;
    tcb->txfr_len = 4 + n;     // header + data
    tcb->stride   = 0;
    tcb->next_cb  = 0;

    DMA_CB *rcb = s_rx_cb();
    memset(rcb, 0, sizeof(*rcb));
    rcb->ti       = SPI_TI_DEST_INC | SPI_TI_SRC_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_RX << SPI_TI_PERMAP_SHIFT);
    rcb->srce_ad  = BUS_SPI0_FIFO;
    rcb->dest_ad  = pibase_convert_to_bus_addr(s_rx_data());
    rcb->txfr_len = n;
    rcb->stride   = 0;
    rcb->next_cb  = 0;

    /* RX before TX: it must be armed before the first byte arrives. */
    pibase_dma_reset_ch(s_dma_ch_rx);
    pibase_dma_reset_ch(s_dma_ch_tx);
    pibase_dma_start_ch(s_dma_ch_rx, pibase_convert_to_bus_addr(rcb));
    pibase_dma_start_ch(s_dma_ch_tx, pibase_convert_to_bus_addr(tcb));

    int ret = 0;
    if (pibase_dma_wait_ch(s_dma_ch_tx, 10000) < 0) ret = -1;
    if (pibase_dma_wait_ch(s_dma_ch_rx, 10000) < 0) ret = -1;

    while (!(s_spi_reg[SPI_CS_REG] & SPI_CS_DONE)) {}
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;

    if (ret == 0)
        memcpy(rx, s_rx_data(), n);

    return ret;
}

int spi_dma_start(const uint8_t *tx, uint32_t n)
{
    return spi_dma_start_ex(tx, n, true);
}

int spi_dma_start_ex(const uint8_t *tx, uint32_t n, bool reset_channels)
{
    if (!s_initialized || s_pio.open) return -1;
    if (!tx || n == 0 || n > SPI_MAX_XFER) return -1;

    uint8_t *td  = s_tx_data();
    uint32_t hdr = SPI_DMA_HDR(n, SPI_CS_CS0 | SPI_CS_TA);
    td[0] = (uint8_t)(hdr);
    td[1] = (uint8_t)(hdr >>  8);
    td[2] = (uint8_t)(hdr >> 16);
    td[3] = (uint8_t)(hdr >> 24);
    memcpy(td + 4, tx, n);

    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_CLEAR_TX | SPI_CS_CLEAR_RX;
    s_spi_reg[SPI_DLEN]   = n;
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0 | SPI_CS_DMAEN | SPI_CS_ADCS;

    DMA_CB *tcb = s_tx_cb();
    memset(tcb, 0, sizeof(*tcb));
    tcb->ti       = SPI_TI_SRC_INC | SPI_TI_DEST_DREQ | SPI_TI_WAIT_RESP
                    | ((uint32_t)DREQ_SPI0_TX << SPI_TI_PERMAP_SHIFT);
    tcb->srce_ad  = pibase_convert_to_bus_addr(td);
    tcb->dest_ad  = BUS_SPI0_FIFO;
    tcb->txfr_len = 4 + n;
    tcb->stride   = 0;
    tcb->next_cb  = 0;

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

/* 0 (done, copied into rx) / -1 (DMA error) / -2 (still running, retry). */
int spi_dma_collect(uint8_t *rx, uint32_t n)
{
    if (!s_initialized || !rx || s_dma_xfer_n == 0) return -1;

    if (pibase_dma_active_ch(s_dma_ch_tx)) return -2;
    if (pibase_dma_active_ch(s_dma_ch_rx)) return -2;

    if (pibase_dma_error_ch(s_dma_ch_tx) || pibase_dma_error_ch(s_dma_ch_rx))
        return -1;

    while (!(s_spi_reg[SPI_CS_REG] & SPI_CS_DONE)) {}
    s_spi_reg[SPI_CS_REG] = SPI_CS_CS0;

    uint32_t copy_n = (n < s_dma_xfer_n) ? n : s_dma_xfer_n;
    memcpy(rx, s_rx_data(), copy_n);
    s_dma_xfer_n = 0;
    return 0;
}
