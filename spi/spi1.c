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

#include "spi1.h"

#include <time.h>

static volatile uint32_t *s_aux_reg = NULL;
static uint32_t           s_timeouts = 0;
static uint32_t           s_aux_clk_hz = 0;
static int                s_active_slot = -1;   /* device the last transfer actually programmed (-1 = unknown) */
static int                s_selected_slot = -1; /* device in a split transfer holding CS low */

typedef struct {
    bool     used;
    int      cs_gpio;
    uint32_t cntl0_base;   /* ENABLE|MSBF_OUT|mode bits; only speed is OR'd per transfer */
    uint32_t cntl1;
    uint32_t speed_field;  /* value for CNTL0_SPEED_MASK, already shifted */
    int64_t  bit_ns;       /* one SCLK period */
} spi1_dev_t;

/* Gap between STAT reads once a chunk has outlived its shift time. Short
 * enough that a chunk ends at most this late, long enough that a channel
 * clocked slower than assumed is read a few times a microsecond, not every
 * bus round trip. */
#define SPI1_POLL_GAP_NS   250
/* Core clock assumed for the shift time when init was given none. The lowest
 * core clock makes the longest bit, so the first wait is never too short to
 * be safe, only longer than needed. */
#define SPI1_MIN_CORE_HZ   250000000ull

static int64_t s_now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}

/*
 * Wait for the chunk written at t0 to finish shifting. The shift time is
 * spent on the CPU clock, which does not touch the peripheral bus; tight STAT
 * polling did hundreds of bus reads per chunk and slowed peripheral access on
 * the other cores. STAT is read only after that, then once per
 * SPI1_POLL_GAP_NS. Each STAT read follows the clock read it is judged by, so
 * a wait that was preempted past the limit still gets one look at STAT before
 * it reports a hang.
 */
static int s_wait_chunk(const spi1_dev_t *d, int chunk, int64_t t0)
{
    int64_t shift = (int64_t)(chunk * 8 + 1) * d->bit_ns;   /* +1 bit: BUSY drops after the last edge */
    int64_t limit = 4 * shift + 20000;
    int64_t now;

    do {
        now = s_now_ns();
    } while (now - t0 < shift);

    for (;;) {
        if (!(s_aux_reg[AUX_SPI1_STAT] & STAT_BUSY))
            return 0;
        if (now - t0 >= limit)
            return -1;
        int64_t next = now + SPI1_POLL_GAP_NS;
        do {
            now = s_now_ns();
        } while (now < next);
    }
}

static spi1_dev_t s_dev[SPI1_MAX_DEVICES];

/* Switch GPIO19/20/21 to ALT4 (SPI1 MISO/MOSI/SCLK). CS pins untouched. */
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

    /* The AUX block runs on the core clock. */
    s_aux_clk_hz = aux_clk_hz ? aux_clk_hz : (uint32_t)pibase_core_clock_hz();
    s_active_slot = -1;
    s_selected_slot = -1;
    s_timeouts = 0;
    for (int i = 0; i < SPI1_MAX_DEVICES; i++)
        s_dev[i].used = false;

    /* Enable this channel ("SPI1") via bit1, read-modify-write so the other
     * AUX sub-blocks (mini-UART bit0, "SPI2" bit2) are left alone. */
    s_aux_reg[AUX_ENABLES] |= AUX_ENABLES_SPI1;

    s_spi1_gpio_init();

    /* Initial CNTL0/1 values; per-device values are rewritten by
     * spi1_transfer. Start safely with the FIFO cleared and disabled. */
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

    /* CS pin = plain GPIO output, deselected (high) by default. Not ALT4 - it is driven in software. */
    pibase_gpio_set_mode_output(cfg->cs_gpio);
    pibase_gpio_set(cfg->cs_gpio);

    /* SCLK = clk / (2 * (speed_field + 1)). Round the divider up so SCLK stays
     * at or below speed_hz, as spi0's spi_clkdiv_for_hz does. */
    uint32_t speed_field = 0;
    if (cfg->speed_hz > 0 && s_aux_clk_hz > 0) {
        uint64_t two_hz = 2ull * cfg->speed_hz;
        uint64_t div = ((uint64_t)s_aux_clk_hz + two_hz - 1) / two_hz;
        speed_field = (div > 0x1000u) ? 0xFFFu : (div > 0 ? (uint32_t)div - 1 : 0);
    }
    if (speed_field > 0xFFFu)
        speed_field = 0xFFFu;   /* CNTL0_SPEED is 12 bits wide, so clamp */

    /* Use VAR_WIDTH mode, the only path Linux drivers/spi/spi-bcm2835aux.c
     * actually takes; the fixed-width/SHIFTLEN mode is unused by the kernel
     * too and is avoided as unverified. The byte count travels with each IO
     * register write rather than in CNTL0 (see spi1_transfer). */
    uint32_t cntl0 = CNTL0_ENABLE | CNTL0_VAR_WIDTH | CNTL0_MSBF_OUT;
    /*
     * mode 3: SCLK idles high and MISO is sampled on the rising edge.
     * CNTL0_IN_RISING selects that input edge; OUT_RISING would sample on the
     * opposite edge and shift every received byte by one bit.
     */
    cntl0 |= cfg->cpol
           ? (CNTL0_CPOL | CNTL0_IN_RISING | CNTL0_OUT_RISING)
           : CNTL0_IN_RISING;

    s_dev[slot].used        = true;
    s_dev[slot].cs_gpio      = cfg->cs_gpio;
    s_dev[slot].cntl0_base   = cntl0;
    s_dev[slot].cntl1        = CNTL1_MSBF_IN;
    s_dev[slot].speed_field  = speed_field << CNTL0_SPEED_SHIFT;
    uint64_t clk = s_aux_clk_hz ? s_aux_clk_hz : SPI1_MIN_CORE_HZ;
    s_dev[slot].bit_ns       = (int64_t)((2ull * (speed_field + 1) * 1000000000ull + clk - 1) / clk);

    return slot;
}

int spi1_begin(int slot)
{
    if (slot < 0 || slot >= SPI1_MAX_DEVICES || !s_dev[slot].used || !s_aux_reg)
        return -1;
    if (s_selected_slot >= 0)
        return -1;

    spi1_dev_t *d = &s_dev[slot];

    /* Reprogram mode+speed (CNTL0/1) only when the device changed since the
     * previous call; doing it every transfer adds a fixed per-call overhead.
     * CLEARFIFO is for error recovery, not something a normal transfer needs
     * (the Linux driver also does it once in prepare_message, not per
     * message). */
    if (s_active_slot != slot) {
        s_aux_reg[AUX_SPI1_CNTL0] = d->cntl0_base | d->speed_field | CNTL0_CLEARFIFO;
        s_aux_reg[AUX_SPI1_CNTL1] = d->cntl1;
        s_aux_reg[AUX_SPI1_CNTL0] = d->cntl0_base | d->speed_field;   /* drop CLEARFIFO */
        s_active_slot = slot;
    }

    pibase_gpio_clear(d->cs_gpio);   /* select CS (active low) */
    s_selected_slot = slot;
    return 0;
}

int spi1_transfer_selected(int slot, const uint8_t *tx, uint8_t *rx, int len)
{
    if (slot < 0 || slot >= SPI1_MAX_DEVICES || !s_dev[slot].used ||
        !s_aux_reg || s_selected_slot != slot || len < 0)
        return -1;

    /* The VAR_WIDTH register can batch up to 3 bytes per transfer into a
     * single IO write (bits[31:24] = length in bits, bits[23:0] = up to 3
     * bytes, MSB first) - the same batching Linux bcm2835aux_wr_fifo performs.
     * The earlier version looped register write + busy poll + read one byte at
     * a time, tripling the MMIO round trips; that was the fixed overhead that
     * would not shrink when the clock was raised. Using a chunk size of 3 cuts
     * the number of round trips itself. */
    for (int i = 0; i < len; ) {
        int chunk = len - i;
        if (chunk > 3) chunk = 3;

        uint32_t data = (uint32_t)(chunk * 8) << 24;
        for (int k = 0; k < chunk; k++) {
            uint8_t out = tx ? tx[i + k] : 0xFFu;
            data |= (uint32_t)out << (8 * (2 - k));
        }
        s_aux_reg[AUX_SPI1_IO] = data;
        if (s_wait_chunk(&s_dev[slot], chunk, s_now_ns()) < 0) {
            uint32_t cntl0 = s_aux_reg[AUX_SPI1_CNTL0];
            s_aux_reg[AUX_SPI1_CNTL0] = cntl0 | CNTL0_CLEARFIFO;
            s_aux_reg[AUX_SPI1_CNTL0] = cntl0;
            s_active_slot = -1;
            s_timeouts++;
            return SPI1_ETIMEDOUT;
        }

        /* Always perform the IO register read; it also drains the receive
         * FIFO/latch, so it must happen even when rx == NULL. A real bug in an
         * earlier version put this read inside "if (rx)", which skipped it
         * entirely for callers passing rx = NULL. That left bad state for the
         * next chunk and the next transfer, and was the cause of the
         * reproducible "init failed" reports. */
        uint32_t din = s_aux_reg[AUX_SPI1_IO];
        if (rx) {
            /* Received bytes land at different positions depending on the
             * chunk size (the count=1/2/3 read convention; see
             * bcm2835aux_rd_fifo), so handle each case without fallthrough. */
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

    pibase_gpio_set(s_dev[slot].cs_gpio);     /* release CS */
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

uint32_t spi1_timeouts(void)
{
    return s_timeouts;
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
