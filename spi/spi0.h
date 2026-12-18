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

#ifndef SPI0_H
#define SPI0_H

#include "pibase.h"

/* word index — offset = index × 4 */
#define SPI_CS_REG  0   // 0x00 — Control and Status
#define SPI_FIFO    1   // 0x04 — TX/RX FIFO
#define SPI_CLK     2   // 0x08 — Clock divider
#define SPI_DLEN    3   // 0x0C — DMA data length

/* SPI CS register bits */
#define SPI_CS_CS0       (0u << 0)
#define SPI_CS_CLEAR_TX  (1u << 4)
#define SPI_CS_CLEAR_RX  (1u << 5)
#define SPI_CS_TA        (1u << 7)
#define SPI_CS_DMAEN     (1u << 8)
#define SPI_CS_ADCS      (1u << 11)  // Auto-deassert CS when transfer ends
#define SPI_CS_DONE      (1u << 16)
#define SPI_CS_RXD       (1u << 17)
#define SPI_CS_TXD       (1u << 18)

/* SPI DMA header (first 4 bytes of TX payload in DMA mode):
 *   [31:16] = transfer length in bytes
 *   [15: 0] = SPI CS register value (must include SPI_CS_TA)
 */
#define SPI_DMA_HDR(len, cs) ((((uint32_t)(len)) << 16) | ((cs) & 0xFFFFu))

#define SPI_TI_SRC_INC      (1u << 8)
#define SPI_TI_SRC_DREQ     (1u << 10)
#define SPI_TI_DEST_INC     (1u << 4)
#define SPI_TI_DEST_DREQ    (1u << 6)
#define SPI_TI_WAIT_RESP    (1u << 3)
#define SPI_TI_PERMAP_SHIFT 16

#define DREQ_SPI0_TX        6
#define DREQ_SPI0_RX        7

/* Default DMA channels for SPI (channel 5 is reserved for pwm). 8 and 9 are in
 * the OS share of every supported Pi (brcm,dma-channel-mask) and come last in
 * the kernel's allocation order. 6 and 7 belong to the firmware on
 * BCM2835/2837. */
#define SPI_DEFAULT_DMA_CH_TX   8
#define SPI_DEFAULT_DMA_CH_RX   9

/* =========================================================================
 * SPI DMA Buffer Layout (within the SPI region: [0, PAGE_SIZE))
 *
 *  Offset  Size    Content
 *  ------  ----    -------
 *    0      32 B   TX DMA Control Block  (32-byte aligned)
 *   32      32 B   RX DMA Control Block  (32-byte aligned)
 *   64     260 B   TX payload: 4 B DMA header + up to 256 B data
 *  324     256 B   RX payload: up to 256 B data
 *  ------
 *  Total: 580 B  (well within 4 KB SPI region)
 * ========================================================================= */
#define SPI_TX_CB_OFS    0
#define SPI_RX_CB_OFS    32
#define SPI_TX_DATA_OFS  64
#define SPI_RX_DATA_OFS  324

#define SPI_MAX_XFER     256    // max bytes per DMA SPI transfer

/* Call after init_pilib(PIBASE_INIT_DMABUF), and call exit_spi_module()
 * before exit_pilib(). DMA control blocks and payloads live in the DMA buffer,
 * so this fails if pibase was initialised without DMABUF.
 *
 * clk_div: SPI freq = core_clk / clk_div (200 gives 1 MHz on a 200 MHz core).
 *          The core clock differs by board and firmware setting, so derive it
 *          with spi_clkdiv_for_hz() rather than hard-coding it.
 * Returns 0 / -1. */
int  init_spi_module(int clk_div, int dma_ch_tx, int dma_ch_rx);

/* Divider that keeps SCLK at or below hz: sized for pibase_core_clock_hz()
 * (the core clock, or the top of its range when config.txt does not pin it),
 * rounded up, and to an even value since the hardware ignores bit 0. SCLK is
 * the core clock at the moment divided by the divider, so it reaches hz only
 * on a pinned clock. Call after init_pilib(). */
int  spi_clkdiv_for_hz(int hz);

/* Call between transfers. Useful on devices whose config-register access and
 * bulk reads have different clock limits, to slow only the config phase.
 * No-op before init. */
void spi_set_clkdiv(int clk_div);

void exit_spi_module(void);

/* Blocking CPU-polled transfer. A NULL rx discards received data. 0 / -1. */
int spi_poll_xfer(const uint8_t *tx, uint8_t *rx, size_t len);

/*
 * OOB-safe non-blocking CPU-driven transfer: no DMA, so nothing of it goes
 * through DRAM, and the caller can use the first received bytes while the rest
 * is still shifting.
 *   start  asserts CS, writes as much of tx as the TX FIFO takes and returns.
 *          tx and rx must stay valid until the transfer is over. -1 if a
 *          transfer (this kind or DMA) is still open.
 *   poll   tops up the TX FIFO, drains the RX FIFO into rx and returns how many
 *          bytes have been received so far (rx[0..ret) are valid); once it
 *          returns n the transfer is over and CS is released. -1 if no transfer.
 *   abort  ends an open transfer at once (CS released, FIFOs cleared).
 * Nothing waits: call poll as often as needed. 1 <= n.
 */
int  spi_pio_start(const uint8_t *tx, uint8_t *rx, uint32_t n);
int  spi_pio_poll(void);
void spi_pio_abort(void);

/* Runs TX and RX DMA together, blocking until completion via usleep(), so it
 * is NOT safe in OOB context. 1 <= n <= SPI_MAX_XFER.
 * Returns 0 / -1 (DMA error) / -2 (timeout). */
int spi_dma_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n);

/*
 * OOB-safe non-blocking pair: use start and collect together in a loop. start
 * returns immediately without waiting for completion, and collect reads DMA_CS
 * (no syscall) and copies RX out only once the transfer is done.
 *   collect returns: 0 (done) / -1 (DMA error) / -2 (still running)
 * A start() must precede the first collect(), otherwise it returns -2.
 */
int spi_dma_start(const uint8_t *tx, uint32_t n);
int spi_dma_collect(uint8_t *rx, uint32_t n);

/* Same as spi_dma_start(), but chooses whether to reset the DMA channels
 * (about 10 us of busy-wait settle each). collect() only reports success after
 * confirming both channels are idle, so back-to-back calls can safely skip the
 * reset with reset_channels=false. */
int spi_dma_start_ex(const uint8_t *tx, uint32_t n, bool reset_channels);

#endif /* SPI0_H */
