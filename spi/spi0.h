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

#ifndef SPI0_H
#define SPI0_H

#include "pibase.h"

/* =========================================================================
 * SPI0 Register Offsets (word index — offset = index × 4)
 * ========================================================================= */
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

/* =========================================================================
 * SPI DMA Transfer Info Bits
 * ========================================================================= */
#define SPI_TI_SRC_INC      (1u << 8)
#define SPI_TI_SRC_DREQ     (1u << 10)
#define SPI_TI_DEST_INC     (1u << 4)
#define SPI_TI_DEST_DREQ    (1u << 6)
#define SPI_TI_WAIT_RESP    (1u << 3)
#define SPI_TI_PERMAP_SHIFT 16

#define DREQ_SPI0_TX        6
#define DREQ_SPI0_RX        7

/* Default DMA channels for SPI (channel 5 is reserved for pwm) */
#define SPI_DEFAULT_DMA_CH_TX   6
#define SPI_DEFAULT_DMA_CH_RX   7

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

/* =========================================================================
 * SPI Module Public API
 * =========================================================================
 * Call init_pilib() before init_spi_module().
 * Call exit_spi_module() before exit_pilib().
 * ========================================================================= */

/*
 * init_spi_module — Initialise SPI0 hardware and DMA channels.
 *
 * @clk_div:    SPI clock divider.  SPI freq = core_clk / clk_div.
 *              e.g. 200 → 1 MHz on a 200 MHz core.
 * @dma_ch_tx:  DMA channel for SPI TX.  Recommend SPI_DEFAULT_DMA_CH_TX (6).
 * @dma_ch_rx:  DMA channel for SPI RX.  Recommend SPI_DEFAULT_DMA_CH_RX (7).
 *
 * NOTE: DMA channel 5 is reserved for pwm.  Do not pass 5 here.
 *
 * Returns 0 on success, -1 on error.
 */
int  init_spi_module(int clk_div, int dma_ch_tx, int dma_ch_rx);

/*
 * spi_set_clkdiv — change SPI clock divider at runtime (call between transfers).
 * Used to slow the bus for config-register access (e.g. MPU9250 ≤1 MHz) while
 * keeping a fast divider for sensor-data reads.  No-op before init_spi_module().
 */
void spi_set_clkdiv(int clk_div);

/* Stop SPI, release register map, reset DMA channels. */
void exit_spi_module(void);

/*
 * spi_poll_xfer — Blocking (CPU-polling) SPI transfer.
 * Use for low-rate register access during device initialisation.
 *
 * @tx:  Transmit buffer (len bytes).
 * @rx:  Receive  buffer (len bytes); may be NULL to discard received data.
 * @len: Number of bytes.
 *
 * Returns 0 on success, -1 on error.
 */
int spi_poll_xfer(const uint8_t *tx, uint8_t *rx, size_t len);

/*
 * spi_dma_xfer — DMA-driven SPI transfer (TX and RX run concurrently).
 * Blocks until completion via usleep() — NOT safe in OOB context.
 *
 * @tx:  Transmit buffer (n bytes).
 * @rx:  Receive  buffer (n bytes).
 * @n:   Number of bytes.  1 ≤ n ≤ SPI_MAX_XFER (256).
 *
 * Returns 0 on success, -1 on DMA error, -2 on timeout.
 */
int spi_dma_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n);

/*
 * OOB-safe non-blocking DMA SPI API — use these two together in an OOB loop:
 *
 *   spi_dma_start()   — Arms SPI hardware and kicks off TX+RX DMA channels.
 *                        Returns immediately without waiting for completion.
 *                        Safe to call from OOB context.
 *
 *   spi_dma_collect() — Checks DMA_CS registers (no syscall, pure spin if
 *                        still running).  Copies RX data out on success.
 *                        Returns  0  if transfer complete and data is valid.
 *                        Returns -1  if a DMA error occurred.
 *                        Returns -2  if transfer is still in progress.
 *
 * Typical pipelined usage inside a 1 ms OOB loop:
 *
 *   [cycle N]
 *     spi_dma_collect(rx, n);   // instant — DMA finished during previous idle
 *     parse_imu(rx, ...);
 *     spi_dma_start(tx, n);     // kick next transfer; completes in ~15 µs
 *     ... do PWM work ...       // 1 ms idle: DMA runs in background
 *
 * Note: spi_dma_start() must be called before the first spi_dma_collect().
 *       The first collect() after power-on will return -2 if called without
 *       a preceding start().
 */
int spi_dma_start(const uint8_t *tx, uint32_t n);
int spi_dma_collect(uint8_t *rx, uint32_t n);

/*
 * spi_dma_start_ex — spi_dma_start() 와 동일하지만 RX/TX DMA 채널 리셋(각 ~10us
 * 세틀 busy-wait) 여부를 직접 제어한다. spi_dma_collect() 가 이미 두 채널의
 * 유휴 상태를 확인한 뒤에만 성공 처리하므로, 연속 호출 구간에서는
 * reset_channels=false 로 리셋을 생략해도 안전하다(imu_dup_check A/B 실측으로
 * DMA 에러/데이터 정합성에 영향 없음을 확인 — mpu9250.c/icm20948.c 의
 * dma_kick() 이 최초 1회 + 에러 발생 시에만 reset_channels=true 로 호출).
 * spi_dma_start() 는 항상 reset_channels=true 로 이 함수를 호출한다.
 */
int spi_dma_start_ex(const uint8_t *tx, uint32_t n, bool reset_channels);

#endif /* SPI0_H */
