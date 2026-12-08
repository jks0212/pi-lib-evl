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

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "pwm.h"
#include "dshot.h"

#define DSHOT_BITS        16
#define EV_PER_FRAME      (DSHOT_BITS * 3)          /* 48: SET/CLR0/CLR1 per bit */
#define CB_PER_FRAME      (EV_PER_FRAME * 2 + 1)    /* gpio+delay per event, plus idle */
#define IDLE_CB_IDX       (EV_PER_FRAME * 2)        /* index of the frame's trailing idle CB */

/* Triple buffered for the same reason as pwm.c (BUF_0/1/2): DMA latches
 * next_cb internally the moment it loads a CB, so a splice landing while the
 * idle CB runs replays the old frame once and follows the chain one node late.
 * When send runs every cycle DMA may still be reading the (tail-1) buffer, so
 * the build target (tail+1) has to be a third buffer to avoid a collision. */
#define DSHOT_NBUF        3

typedef struct {
    DMA_CB   cb[CB_PER_FRAME];              /* [0] is 32-byte aligned */
    uint32_t dummy;                         /* delay src (value is irrelevant) */
    uint32_t gpio_val[EV_PER_FRAME];        /* GPIO mask per event */
} __attribute__((aligned(32))) DshotDmaBuf; /* keeps array elements 32-byte aligned */

static bool     s_initialized = false;
static int      s_count       = 0;
static int      s_gpios[DSHOT_MAX_MOTORS];
static uint32_t s_pin_mask[DSHOT_MAX_MOTORS];
static uint32_t s_all_mask   = 0;

static volatile uint32_t *s_pwm_reg   = NULL;
static volatile uint32_t *s_clock_reg = NULL;
static DshotDmaBuf       *s_bufs      = NULL;   /* [DSHOT_NBUF] in the PWM region */
static int      s_tail    = 0;       /* chain tail = last buffer built */
static bool     s_running = false;
static uint32_t s_stall_recover = 0; /* DMA stall recoveries, for observation */

/* per-speed 1 us grid approximation (us) */
typedef struct {
    int         bit_us, t0h_us, t1h_us;
    int         kbit;
    const char *name;
} DshotSpec;

static const DshotSpec SPECS[DSHOT_SPEED_COUNT] = {
    [DSHOT_SPEED_150] = { 6, 2, 4, 167, "DShot150" },  /* verified, recommended */
    [DSHOT_SPEED_300] = { 3, 1, 2, 333, "DShot300" },  /* experimental: intermittent jitter */
};

static DshotSpec s_spec;                /* the selected speed spec */
static int       s_frame_high_us = 0;   /* 16×bit_us */
static int       s_idle_us       = 0;   /* period - frame_high */

/* A frame is frame_high + idle so the frame rate works out. The retransmit
 * rate comes from init's frame_hz (sourced from PROTO_TABLE.freq_hz). */
static int       s_frame_hz  = 0;
static int       s_period_us = 0;       /* 1e6 / s_frame_hz */

#define BUS_GPSET0   (BUS_GPIO_BASE + GPSET0)
#define BUS_GPCLR0   (BUS_GPIO_BASE + GPCLR0)
#define BUS_FIF1     (BUS_PWM_BASE + PWM_FIF1)

static uint16_t build_frame(uint16_t value)
{
    uint16_t packet = (uint16_t)((value & 0x7FF) << 1);   /* telem=0 */
    uint16_t crc    = (uint16_t)((packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F);
    return (uint16_t)((packet << 4) | crc);
}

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
    s_pwm_reg[REG_IDX(PWM_RNG1)] = 1;                               /* one word = 1 us */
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

/* Clear the PWM FIFO and re-enable. The clock already runs from init (BUSY).
 * If a previous underrun (GAPO) wedged the channel into a stopped state, only
 * draining the FIFO and restarting recovers it. First start and stall recovery
 * only, never the hot path. Stall recovery can be reached from OOB context, so
 * the settle delay uses pibase_busy_wait_ns rather than usleep (an in-band
 * syscall, which would force a SYSDEMOTE). */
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

/* The start sequence proven in pwm: clear END, clear the DEBUG error bits,
 * then set ACTIVE. pibase_dma_start_ch (CB_AD plus one CS=ACTIVE|END write)
 * leaves stale error bits, so a leftover underrun error stops DMA immediately
 * and no signal appears. Like s_pwm_kick this is first start and stall
 * recovery only, with an OOB-safe settle. */
static void s_start_dma_seq(const DshotDmaBuf *b)
{
    volatile uint32_t *c = s_dma_ch();
    pibase_dma_wmb();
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
 * Build a frame's CB chain, turning the event grid into GPIO CBs plus delay
 * CBs. b must be a buffer DMA is not currently reading (the triple-buffer
 * rotation guarantees that). The finished chain self-loops from its own idle
 * CB back to its own cb[0].
 * ========================================================================= */
static void s_build(DshotDmaBuf *b, const uint16_t *values)
{
    uint16_t frame[DSHOT_MAX_MOTORS];
    for (int m = 0; m < s_count; m++)
        frame[m] = build_frame(values[m]);

    /* GPIO mask per event: bit i -> SET(all), CLR0(pins sending 0), CLR1(1) */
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

    /* Event e: gpio_cb(mask -> GPSET0/GPCLR0) + delay_cb(gap in us).
     * SET->CLR0 = T0H, CLR0->CLR1 = T1H-T0H, CLR1->next SET = T-T1H.
     * For 150 (6/2/4) all three gaps are 2 us; for 300 (3/1/2) all are 1 us. */
    const int seg_us[3] = {
        s_spec.t0h_us,                     /* SET  → CLR0 */
        s_spec.t1h_us - s_spec.t0h_us,     /* CLR0 → CLR1 */
        s_spec.bit_us - s_spec.t1h_us,     /* CLR1 -> next SET */
    };

    for (int e = 0; e < EV_PER_FRAME; e++) {
        DMA_CB *gpio_cb  = &b->cb[e * 2];
        DMA_CB *delay_cb = &b->cb[e * 2 + 1];
        int slot = e % 3;   /* 0=SET, 1=CLR0, 2=CLR1 */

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
        delay_cb->txfr_len = 4u * (uint32_t)seg_us[slot];   /* us -> words * 4 */
        delay_cb->stride   = 0;
        delay_cb->debug    = 0;
        delay_cb->unused   = 0;

        if (e < EV_PER_FRAME - 1)
            delay_cb->next_cb = pibase_convert_to_bus_addr(&b->cb[e * 2 + 2]);
        else
            delay_cb->next_cb = pibase_convert_to_bus_addr(&b->cb[IDLE_CB_IDX]);  /* idle */
    }

    /* idle CB: frame end -> idle us delay -> frame start (self-loop). The
     * same frame repeats on its own until the next send splices this next_cb
     * over to a new buffer. */
    DMA_CB *idle = &b->cb[IDLE_CB_IDX];
    idle->ti       = PWM_TI;
    idle->srce_ad  = pibase_convert_to_bus_addr(&b->dummy);
    idle->dest_ad  = BUS_FIF1;
    idle->txfr_len = 4u * (uint32_t)s_idle_us;
    idle->stride   = 0;
    idle->next_cb  = pibase_convert_to_bus_addr(&b->cb[0]);   /* loop */
    idle->debug    = 0;
    idle->unused   = 0;
    pibase_dma_wmb();
}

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
                " - frame_hz %d is too fast\n",
                s_idle_us, DSHOT_MIN_IDLE_US, s_frame_high_us, s_period_us,
                frame_hz);
        return -1;
    }
    /* Waveforms leave through GPSET0/GPCLR0 only, so bank0 (GPIO 0-31) is the
     * bound - the same constraint pwm has. From 32 up, 1u<<32 evaluates to 0
     * and no mask can be formed. The 40-pin header only exposes up to 27, but
     * that is a board fact rather than a driver limit; boards such as the
     * Compute Module can use 28-31 as well. */
    for (int i = 0; i < count; i++) {
        if (gpios[i] < 1 || gpios[i] > 31) {
            fprintf(stderr, "dshot_init: GPIO %d out of bank0 range (1-31)\n",
                    gpios[i]);
            return -1;
        }
    }
    if (!pibase_dma_ch_usable(DMA_CHAN)) {
        fprintf(stderr, "dshot_init: DMA channel %d is kept by the firmware "
                        "(brcm,dma-channel-mask)\n", DMA_CHAN);
        return -1;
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

    s_bufs = (DshotDmaBuf *)pibase_get_pwm_buf();   /* page aligned, so 32-byte alignment holds */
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

    /* warm-up: one value-0 frame */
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

    if (!s_running) {
        s_build(&s_bufs[0], values);
        s_tail = 0;
        s_pwm_kick();                    /* FIFO clear + PWM start */
        s_start_dma_seq(&s_bufs[0]);     /* DMA active */
        s_running = true;
        return 0;
    }

    /* --- hot path: splice without stopping (pwm.c style, OOB-safe) ---
     * DMA keeps running. Build the new frame chain in the idle buffer, then
     * point only the current tail buffer's idle-CB next_cb at it. DMA finishes
     * the frame in flight (replaying once more if it already latched the idle
     * CB) and moves to the new chain, so the change lands within ~2 frames
     * (about 1 ms) while stop/restart, settle waits and GAPO recovery all
     * disappear - no syscalls and a few us. */
    int next = (s_tail + 1) % DSHOT_NBUF;
    s_build(&s_bufs[next], values);      /* ends with pibase_dma_wmb() */

    s_bufs[s_tail].cb[IDLE_CB_IDX].next_cb =
        pibase_convert_to_bus_addr(&s_bufs[next].cb[0]);   /* splice */
    __sync_synchronize();
    s_tail = next;

    /* --- stall safety net --- on the normal path DMA runs forever and stays
     * ACTIVE. This keeps the self-healing property the old per-frame kick had,
     * but only on a rare path. kick/start settle with busy-wait, so they stay
     * OOB-safe and cost about 80 us. */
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
    /* Wait three periods to cover the splice latency (up to ~2 frames: idle
     * latch replay plus the switch) and the single 0-frame emission. This is
     * the in-band shutdown path, so usleep is fine. */
    usleep(3 * s_period_us);

    pibase_dma_reset_ch(DMA_CHAN);
    s_pwm_reg[REG_IDX(PWM_CTL)] = 0;
    usleep(10);
    pibase_gpio_clear_mask(s_all_mask);   /* drive every pin low */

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
        printf("  (1 = output, as expected)\n");
    }
    printf("--------------------------\n");
}
