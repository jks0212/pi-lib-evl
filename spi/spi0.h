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

/* init_pilib(PIBASE_INIT_DMABUF) 이후 호출하고, exit_pilib() 이전에
 * exit_spi_module() 을 부른다. DMA CB/페이로드를 DMA 버퍼에 배치하므로
 * DMABUF 없이 초기화되면 실패한다.
 *
 * clk_div: SPI freq = core_clk / clk_div (200 MHz 코어에서 200 → 1 MHz).
 * 반환 0 / -1. */
int  init_spi_module(int clk_div, int dma_ch_tx, int dma_ch_rx);

/* 전송 사이에 호출. config 레지스터 접근과 대량 데이터 읽기의 클럭 한계가
 * 다른 디바이스에서 config 구간만 느리게 전환할 때 쓴다. init 전에는 no-op. */
void spi_set_clkdiv(int clk_div);

void exit_spi_module(void);

/* CPU 폴링 블로킹 전송. rx 는 NULL 이면 수신을 버린다. 0 / -1. */
int spi_poll_xfer(const uint8_t *tx, uint8_t *rx, size_t len);

/* TX/RX DMA 동시 구동. usleep() 으로 완료까지 블로킹 — OOB 에서 안전하지 않다.
 * 1 ≤ n ≤ SPI_MAX_XFER. 0 / -1(DMA 에러) / -2(타임아웃). */
int spi_dma_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n);

/*
 * OOB 안전 논블로킹 쌍 — 루프에서 start 와 collect 를 짝지어 쓴다. start 는
 * 완료를 기다리지 않고 즉시 반환하고, collect 는 DMA_CS 를 읽어(syscall 없음)
 * 완료됐을 때만 RX 를 복사한다.
 *   collect 반환: 0(완료) / -1(DMA 에러) / -2(진행 중)
 * 첫 collect() 이전에 반드시 start() 가 선행돼야 한다 — 아니면 -2 가 난다.
 */
int spi_dma_start(const uint8_t *tx, uint32_t n);
int spi_dma_collect(uint8_t *rx, uint32_t n);

/* spi_dma_start() 와 같되 DMA 채널 리셋(각 ~10us 세틀 busy-wait) 여부를 고른다.
 * collect() 가 두 채널의 유휴를 확인한 뒤에만 성공 처리하므로, 연속 호출
 * 구간에서는 reset_channels=false 로 생략해도 안전하다. */
int spi_dma_start_ex(const uint8_t *tx, uint32_t n, bool reset_channels);

#endif /* SPI0_H */
