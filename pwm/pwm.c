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

#include "pwm.h"

/* =========================================================================
 * File-scope State
 * ========================================================================= */
static bool     s_initialized    = false;
static bool     s_waveform_started = false;
static int      s_waveform_period  = 0;
static int      s_curr_cb_num      = 0;
static int      s_prev_cb_num      = 0;

static BufferIdx  s_buffer_idx  = BUF_0;
static DMA_CB    *s_prev_dma_cbs = NULL;
static DMA_CB    *s_prev_last_cb = NULL;
static Wave       s_waves[WAVE_NUM];

/* PWM/Clock register maps (PWM-module-private) */
static volatile uint32_t *s_pwm_reg   = NULL;
static volatile uint32_t *s_clock_reg = NULL;

/* =========================================================================
 * PWM Buffer Layout
 *
 * All PWM buffers live in the PWM region of the shared DMA buffer.
 * pibase_get_pwm_buf() → base pointer at offset PWM_BUF_OFFSET (4 KB).
 *
 * Within the PWM region:
 *   GPIO buffers   BUF_0/1/2 :  3 × (CB_MAX * 2 * sizeof(uint32_t))
 *                             =  3 × 48 000 B  = 144 000 B
 *   DMA CB buffers BUF_0/1/2 :  3 × (CB_MAX+1) × sizeof(DMA_CB)
 *                             =  3 × 192 032 B = 576 096 B
 *   Dummy buffer              :  4 B
 *   Total                     : 720 100 B ≈ 703 KB  (fits in 1020 KB available)
 * ========================================================================= */
static void *s_get_gpio_buff(BufferIdx buf_i)
{
    size_t stride = sizeof(uint32_t) * CB_MAX * 2;
    return (char *)pibase_get_pwm_buf() + stride * buf_i;
}

static void *s_get_dma_cb_buff(BufferIdx buf_i)
{
    /* base = end of all three GPIO buffers */
    char *base = (char *)s_get_gpio_buff(BUF_2) +
                 sizeof(uint32_t) * CB_MAX * 2;
    size_t stride = sizeof(DMA_CB) * (CB_MAX + 1);
    return base + stride * buf_i;
}

static void *s_get_dummy_buff(void)
{
    /* immediately after the three DMA CB buffers */
    return (char *)s_get_dma_cb_buff(BUF_2) +
           sizeof(DMA_CB) * (CB_MAX + 1);
}

/* =========================================================================
 * DMA Channel 5 Helpers (PWM-specific)
 * ========================================================================= */
static volatile uint32_t *s_dma_chan_reg(void)
{
    return (volatile uint32_t *)
           ((uint8_t *)pibase_get_dma_reg() + DMA_CHAN * DMA_CHAN_STRIDE);
}

static void s_enable_dma(void)
{
    pibase_dma_enable_ch(DMA_CHAN);
    volatile uint32_t *c = s_dma_chan_reg();
    c[REG_IDX(DMA_CS)] = DMA_CS_RESET;
    usleep(10);
}

static void s_start_dma(DMA_CB *dma_cb)
{
    volatile uint32_t *c = s_dma_chan_reg();
    c[REG_IDX(DMA_CB_AD)] = pibase_convert_to_bus_addr(dma_cb);
    usleep(10);
    c[REG_IDX(DMA_CS)] = 2;    // clear END flag
    usleep(10);
    c[REG_IDX(DMA_DEBUG)] = 7; // clear error bits
    usleep(10);
    c[REG_IDX(DMA_CS)] = 1;    // ACTIVE
    usleep(10);
}

static void s_stop_dma(int millis)
{
    volatile uint32_t *c = s_dma_chan_reg();
    c[REG_IDX(DMA_CS)] = DMA_CS_RESET;
    // usleep(10);
    usleep(1000 * millis); // wait for any waveforms end (END flag set)
}

static uint32_t s_get_dma_cb_ad(void)
{
    return s_dma_chan_reg()[REG_IDX(DMA_CB_AD)];
}

/* =========================================================================
 * PWM Clock + Hardware
 * ========================================================================= */
static void s_init_pwm(void)
{
    int div = pibase_clock_khz / 1000;

    /* stop PWM */
    s_pwm_reg[REG_IDX(PWM_CTL)] = 0;
    usleep(10);

    /* configure CM_PWM clock: stop → set divider → start with MASH=0 */
    s_clock_reg[REG_IDX(CM_PWMCTL)] = CM_PASSWORD | (1 << 5);   // KILL
    usleep(10);
    s_clock_reg[REG_IDX(CM_PWMDIV)] = CM_PASSWORD | (div << 12);
    usleep(10);
    s_clock_reg[REG_IDX(CM_PWMCTL)] = CM_PASSWORD | 6 | (1 << 4); // SRC=PLLD, ENAB
    usleep(10);
    s_pwm_reg[REG_IDX(PWM_RNG1)] = 1;
    usleep(10);
}

static void s_start_pwm(void)
{
    s_pwm_reg[REG_IDX(PWM_DMAC)] = PWM_DMAC_ENAB | PWM_DMAC_THRSHLD;
    usleep(10);
    s_pwm_reg[REG_IDX(PWM_CTL)]  = PWM_CTL_USEF1 | PWM_ENAB;
    usleep(10);
}

static void s_stop_pwm(void)
{
    s_pwm_reg[REG_IDX(PWM_CTL)] = 0;
    usleep(10);
}

/* =========================================================================
 * Wave Helpers
 * ========================================================================= */
static int s_gcd(int a, int b)
{
    while (b) { int t = b; b = a % b; a = t; }
    return a;
}

static int s_lcm(int a, int b) { return a / s_gcd(a, b) * b; }

static int s_freq_to_period(int freq) { return MILLION / freq; }

static void s_init_waves(void)
{
    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w       = &s_waves[i];
        w->gpio       = 1u << (i + 1);
        w->freq       = 0;
        w->range      = 0;
        w->period     = 0;
        w->range_value  = 0;
        w->period_value = 0;
        w->spot_num   = 0;
        w->set_spots  = NULL;
        w->clr_spots  = NULL;
        w->active     = false;
        w->always_on  = false;
        w->always_off = false;
        w->need_update = false;
    }
}

static Wave *s_get_wave(int gpio) { return &s_waves[gpio - 1]; }

static int s_cal_waveform_period(Wave *waves)
{
    int combined = 0;
    for (int i = 0; i < WAVE_NUM; i++) {
        if (waves[i].freq > 0) {
            int p = s_freq_to_period(waves[i].freq);
            combined = (combined == 0) ? p : s_lcm(combined, p);
        }
    }
    return combined;
}

static void s_free_all_spots(void)
{
    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        free(w->clr_spots); w->clr_spots = NULL;
        free(w->set_spots); w->set_spots = NULL;
    }
}

static void s_clear_all_waves(void)
{
    uint32_t mask = 0;
    for (int i = 0; i < WAVE_NUM; i++)
        if (s_waves[i].freq > 0) mask |= s_waves[i].gpio;
    pibase_gpio_clear_mask(mask);
}

/* =========================================================================
 * Validation
 * ========================================================================= */
static int s_validate_gpio(int gpio)
{
    if (gpio < MIN_GPIO_NUM || gpio > MAX_GPIO_NUM) {
        printf("Supported GPIO %d ~ %d\n", MIN_GPIO_NUM, MAX_GPIO_NUM);
        return -1;
    }
    return 0;
}

static int s_validate_freq(int freq)
{
    if (freq < MIN_FREQ || freq > MAX_FREQ) {
        printf("Supported Frequency %d ~ %d Hz\n", MIN_FREQ, MAX_FREQ);
        return -1;
    }
    if (MILLION % freq != 0) {
        printf("Frequency must be a divisor of 1,000,000\n");
        return -1;
    }
    return 0;
}

static int s_validate_range(int range)
{
    if (range < MIN_RANGE || range > MAX_RANGE) {
        printf("Supported Range %d ~ %d\n", MIN_RANGE, MAX_RANGE);
        return -1;
    }
    return 0;
}

/* =========================================================================
 * Waveform Generation
 * ========================================================================= */
static bool s_is_staying_previous_buffer(void)
{
    if (!s_prev_dma_cbs) return false;
    uintptr_t start = pibase_convert_to_bus_addr(s_prev_dma_cbs);
    uintptr_t end   = pibase_convert_to_bus_addr(s_prev_dma_cbs + CB_MAX);
    uintptr_t curr  = s_get_dma_cb_ad();
    return (curr != 0 && curr >= start && curr <= end);
}

static void s_sort_events(WaveformEvent events[], int n)
{
    for (int i = 1; i < n; i++) {
        WaveformEvent key = events[i];
        int j = i - 1;
        while (j >= 0 && events[j].spot > key.spot) {
            events[j + 1] = events[j];
            j--;
        }
        events[j + 1] = key;
    }
}

static void s_start_waveform(DMA_CB *dma_cb)
{
    if (!s_waveform_started) {
        s_init_pwm();
        s_start_pwm();
        s_start_dma(dma_cb);
    }
    s_waveform_started = true;
}

/* --- select next triple buffer slot --- */
static void s_next_buffer(DMA_CB **dma_cbs, uint32_t **gpios)
{
    switch (s_buffer_idx) {
        case BUF_0:
            *dma_cbs = s_get_dma_cb_buff(BUF_0);
            *gpios   = s_get_gpio_buff(BUF_0);
            s_prev_dma_cbs = s_get_dma_cb_buff(BUF_1);
            s_buffer_idx   = BUF_1;
            break;
        case BUF_1:
            *dma_cbs = s_get_dma_cb_buff(BUF_1);
            *gpios   = s_get_gpio_buff(BUF_1);
            s_prev_dma_cbs = s_get_dma_cb_buff(BUF_2);
            s_buffer_idx   = BUF_2;
            break;
        case BUF_2:
            *dma_cbs = s_get_dma_cb_buff(BUF_2);
            *gpios   = s_get_gpio_buff(BUF_2);
            s_prev_dma_cbs = s_get_dma_cb_buff(BUF_0);
            s_buffer_idx   = BUF_0;
            break;
    }
}

static int s_update_asynced_waveform(void)
{
    if (s_is_staying_previous_buffer()) return -1;

    DMA_CB   *curr_last_cb = NULL;
    DMA_CB   *dma_cbs;
    uint32_t *gpios;
    uint32_t *dummy = s_get_dummy_buff();

    int event_count = 0;
    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        if (!w->active) continue;

        if (w->range > w->period)
            w->period_value = w->range_value / (w->range / w->period);
        else
            w->period_value = w->range_value * (w->period / w->range);

        w->always_on  = (w->period_value == w->period);
        w->always_off = (w->period_value == 0);

        event_count += (w->always_on || w->always_off) ? w->spot_num
                                                        : w->spot_num * 2;

        for (int n = 0; n < w->spot_num; n++) {
            int np     = w->period * n;
            int set_np = w->always_off ? 0 : np;
            int clr_np = w->always_on  ? 0 : np;
            if (!w->always_on && !w->always_off) clr_np += w->period_value;
            w->set_spots[n] = set_np;
            w->clr_spots[n] = clr_np;
        }
    }

    int idx = 0;
    WaveformEvent events[event_count];

    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        if (!w->active) continue;

        if (w->always_on) {
            for (int k = 0; k < w->spot_num; k++) {
                events[idx++] = (WaveformEvent){ w->gpio, GPSET0, w->set_spots[k] };
            }
        } else if (w->always_off) {
            for (int k = 0; k < w->spot_num; k++) {
                events[idx++] = (WaveformEvent){ w->gpio, GPCLR0, w->clr_spots[k] };
            }
        } else {
            for (int k = 0; k < w->spot_num; k++) {
                events[idx++] = (WaveformEvent){ w->gpio, GPSET0, w->set_spots[k] };
                events[idx++] = (WaveformEvent){ w->gpio, GPCLR0, w->clr_spots[k] };
            }
        }
    }

    s_sort_events(events, event_count);
    s_next_buffer(&dma_cbs, &gpios);

    uint32_t merged_set = 0, merged_clr = 0;
    s_prev_cb_num = s_curr_cb_num;
    s_curr_cb_num = 0;
    idx = 0;

    for (int i = 0; i < event_count; i++) {
        WaveformEvent ev = events[i];
        int spot_diff = (i == event_count - 1)
                        ? s_waveform_period - ev.spot
                        : events[i + 1].spot - ev.spot;

        if (ev.gpio_reg == GPSET0) merged_set |= ev.gpio;
        else                        merged_clr |= ev.gpio;

        if (spot_diff > 0) {
            uint32_t *set_gpio  = gpios + (idx * 2);
            uint32_t *clr_gpio  = set_gpio + 1;
            DMA_CB   *set_cb    = dma_cbs + (idx * 3);
            DMA_CB   *clr_cb    = set_cb + 1;
            DMA_CB   *delay_cb  = clr_cb + 1;

            *set_gpio = merged_set;
            *clr_gpio = merged_clr;

            set_cb->ti       = PWM_TI;
            set_cb->srce_ad  = pibase_convert_to_bus_addr(set_gpio);
            set_cb->dest_ad  = BUS_GPIO_BASE + GPSET0;
            set_cb->txfr_len = 4;
            set_cb->stride   = 0;
            set_cb->next_cb  = pibase_convert_to_bus_addr(clr_cb);

            clr_cb->ti       = PWM_TI;
            clr_cb->srce_ad  = pibase_convert_to_bus_addr(clr_gpio);
            clr_cb->dest_ad  = BUS_GPIO_BASE + GPCLR0;
            clr_cb->txfr_len = 4;
            clr_cb->stride   = 0;
            clr_cb->next_cb  = pibase_convert_to_bus_addr(delay_cb);

            delay_cb->ti       = PWM_TI;
            delay_cb->srce_ad  = pibase_convert_to_bus_addr(dummy);
            delay_cb->dest_ad  = BUS_PWM_BASE + PWM_FIF1;
            delay_cb->txfr_len = 4 * spot_diff;
            delay_cb->stride   = 0;

            if (i == event_count - 1) {
                delay_cb->next_cb = pibase_convert_to_bus_addr(dma_cbs);
                curr_last_cb = delay_cb;
            } else {
                delay_cb->next_cb = pibase_convert_to_bus_addr(delay_cb + 1);
            }

            merged_set = 0;
            merged_clr = 0;
            idx++;
            s_curr_cb_num += 3;
        }
    }

    /* Smooth handoff: find where prev and curr CB chains align */
    int update_period = 0;
    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        if (w->need_update) {
            update_period = update_period > w->period ? update_period : w->period;
            w->need_update = false;
        }
    }

    int curr_accum = 0, prev_accum = 0;
    int curr_dcb_num = s_curr_cb_num / 3;
    int prev_dcb_num = s_prev_cb_num / 3;

    for (int i = 0, k = 0; i < curr_dcb_num; i++) {
        DMA_CB *curr_dcb = dma_cbs + (i * 3) + 2;
        curr_accum += curr_dcb->txfr_len;

        DMA_CB *prev_dcb = NULL;
        while (curr_accum > prev_accum && k < prev_dcb_num) {
            prev_dcb = s_prev_dma_cbs + (k * 3) + 2;
            prev_accum += prev_dcb->txfr_len;
            k++;
        }

        if (curr_accum == prev_accum && prev_dcb &&
            ((curr_accum / 4) % update_period == 0)) {
            prev_dcb->next_cb = pibase_convert_to_bus_addr(
                (i == curr_dcb_num - 1) ? dma_cbs : (curr_dcb + 1));
        }
    }

    if (s_prev_last_cb)
        s_prev_last_cb->next_cb = pibase_convert_to_bus_addr(dma_cbs);
    s_prev_last_cb = curr_last_cb;

    s_start_waveform(dma_cbs);
    return 0;
}

static int s_update_synced_waveform(int freq)
{
    if (s_is_staying_previous_buffer()) return -1;

    DMA_CB   *dma_cbs;
    uint32_t *gpios;
    uint32_t *dummy = s_get_dummy_buff();

    int period = s_freq_to_period(freq);
    int event_count = 0;
    WaveformEvent events[WAVE_NUM * 2];

    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        if (!w->active) continue;

        int pv = (w->range > period)
                 ? w->range_value / (w->range / period)
                 : w->range_value * (period / w->range);

        if (pv == period) {
            events[event_count++] = (WaveformEvent){ w->gpio, GPSET0, 0 };
        } else if (pv == 0) {
            events[event_count++] = (WaveformEvent){ w->gpio, GPCLR0, 0 };
        } else {
            events[event_count++] = (WaveformEvent){ w->gpio, GPSET0, 0 };
            events[event_count++] = (WaveformEvent){ w->gpio, GPCLR0, pv };
        }
    }

    s_sort_events(events, event_count);
    s_next_buffer(&dma_cbs, &gpios);

    DMA_CB   *curr_last_cb = NULL;
    DMA_CB   *all_set_cb  = dma_cbs;
    DMA_CB   *all_clr_cb  = dma_cbs + 1;
    uint32_t *all_set_gpio = gpios;
    uint32_t *all_clr_gpio = gpios + 1;
    uint32_t  merged_gpio  = 0;

    *all_set_gpio = 0;
    *all_clr_gpio = 0;

    all_set_cb->ti       = PWM_TI;
    all_set_cb->srce_ad  = pibase_convert_to_bus_addr(all_set_gpio);
    all_set_cb->dest_ad  = BUS_GPIO_BASE + GPSET0;
    all_set_cb->txfr_len = 4;
    all_set_cb->stride   = 0;
    all_set_cb->next_cb  = pibase_convert_to_bus_addr(dma_cbs + 1);

    all_clr_cb->ti       = PWM_TI;
    all_clr_cb->srce_ad  = pibase_convert_to_bus_addr(all_clr_gpio);
    all_clr_cb->dest_ad  = BUS_GPIO_BASE + GPCLR0;
    all_clr_cb->txfr_len = 4;
    all_clr_cb->stride   = 0;
    all_clr_cb->next_cb  = pibase_convert_to_bus_addr(dma_cbs + 2);

    int idx = 0;

    for (int i = 0; i < event_count; i++) {
        WaveformEvent ev    = events[i];
        uint32_t     *gpio  = gpios + 2 + idx;
        int spot_diff = (i == event_count - 1)
                        ? period - ev.spot
                        : events[i + 1].spot - ev.spot;

        if (ev.spot == 0) {
            if (ev.gpio_reg == GPSET0) *all_set_gpio |= ev.gpio;
            else                        *all_clr_gpio |= ev.gpio;
        } else {
            merged_gpio |= ev.gpio;
        }

        if (spot_diff > 0) {
            if (ev.spot == 0) {
                DMA_CB *delay_cb = dma_cbs + 2;
                delay_cb->ti       = PWM_TI;
                delay_cb->srce_ad  = pibase_convert_to_bus_addr(dummy);
                delay_cb->dest_ad  = BUS_PWM_BASE + PWM_FIF1;
                delay_cb->txfr_len = 4 * spot_diff;
                delay_cb->stride   = 0;
                if (i == event_count - 1) {
                    delay_cb->next_cb = pibase_convert_to_bus_addr(dma_cbs);
                    curr_last_cb = delay_cb;
                } else {
                    delay_cb->next_cb = pibase_convert_to_bus_addr(delay_cb + 1);
                }
            } else {
                DMA_CB *gpio_cb  = dma_cbs + 3 + (idx * 2);
                DMA_CB *delay_cb = gpio_cb + 1;

                *gpio = merged_gpio;

                gpio_cb->ti       = PWM_TI;
                gpio_cb->srce_ad  = pibase_convert_to_bus_addr(gpio);
                gpio_cb->dest_ad  = BUS_GPIO_BASE + ev.gpio_reg;
                gpio_cb->txfr_len = 4;
                gpio_cb->stride   = 0;
                gpio_cb->next_cb  = pibase_convert_to_bus_addr(delay_cb);

                delay_cb->ti       = PWM_TI;
                delay_cb->srce_ad  = pibase_convert_to_bus_addr(dummy);
                delay_cb->dest_ad  = BUS_PWM_BASE + PWM_FIF1;
                delay_cb->txfr_len = 4 * spot_diff;
                delay_cb->stride   = 0;
                if (i == event_count - 1) {
                    delay_cb->next_cb = pibase_convert_to_bus_addr(dma_cbs);
                    curr_last_cb = delay_cb;
                } else {
                    delay_cb->next_cb = pibase_convert_to_bus_addr(delay_cb + 1);
                }

                merged_gpio = 0;
                idx++;
            }
        }
    }

    if (s_prev_last_cb)
        s_prev_last_cb->next_cb = pibase_convert_to_bus_addr(dma_cbs);
    s_prev_last_cb = curr_last_cb;

    s_start_waveform(dma_cbs);
    return 0;
}

/* =========================================================================
 * set_frequency — internal; rebuilds spot arrays after frequency change
 * ========================================================================= */
static int s_set_frequency(int gpio, int freq)
{
    /* Simulate the change on a temporary wave array to check CB budget */
    Wave t_waves[WAVE_NUM];
    for (int i = 0; i < WAVE_NUM; i++) t_waves[i] = s_waves[i];
    t_waves[gpio - 1].freq = freq;

    int t_period = s_cal_waveform_period(t_waves);
    int total_spots = 0;
    for (int i = 0; i < WAVE_NUM; i++) {
        if (t_waves[i].freq > 0) {
            t_waves[i].spot_num = t_period / s_freq_to_period(t_waves[i].freq);
            total_spots += t_waves[i].spot_num;
        }
    }

    int required_cbs = total_spots * 2 * 3;
    if (required_cbs > CB_MAX) {
        printf("Cannot set GPIO %d to %d Hz: requires %d DMA blocks (max %d)\n",
               gpio, freq, required_cbs, CB_MAX);
        return -1;
    }

    /* Apply to real wave array */
    Wave *target     = s_get_wave(gpio);
    target->freq     = freq;
    target->range_value = 0;
    target->period   = s_freq_to_period(freq);

    s_waveform_period = s_cal_waveform_period(s_waves);

    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        if (w->freq <= 0) continue;

        w->spot_num = s_waveform_period / w->period;
        free(w->clr_spots); w->clr_spots = NULL;
        free(w->set_spots); w->set_spots = NULL;

        w->clr_spots = malloc(sizeof(int) * w->spot_num);
        w->set_spots = malloc(sizeof(int) * w->spot_num);
        if (!w->clr_spots || !w->set_spots) {
            fprintf(stderr, "pwm: malloc failed for spots\n");
            return -1;
        }
        /* prefault: 이 배열들은 OOB 루프(apply_pwm→s_update_*_waveform)가 매
         * 파형 재구성마다 읽고 쓴다. malloc 은 페이지를 0-터치하지 않으므로 첫
         * OOB 접근에서 demand-paging 폴트(EXDEMOTE)가 날 수 있다. 여기(in-band)서
         * memset 으로 미리 커밋해 두면 mlockall(MCL_FUTURE)로 고정된다. */
        memset(w->clr_spots, 0, sizeof(int) * w->spot_num);
        memset(w->set_spots, 0, sizeof(int) * w->spot_num);
    }
    return 0;
}

/* =========================================================================
 * Public API
 * ========================================================================= */
int init_pwm_module(void)
{
    if (s_initialized) return 0;

    /* Map Clock and PWM registers (additional to pibase's DMA+GPIO) */
#define MAP_OR_FAIL(ptr, addr) \
    do { \
        (ptr) = pibase_map_segment((uint32_t)(addr), PAGE_SIZE); \
        if (!(ptr)) { \
            fprintf(stderr, "pwm: mmap failed at 0x%08lX\n", \
                    (unsigned long)(addr)); \
            return -1; \
        } \
    } while (0)

    MAP_OR_FAIL(s_clock_reg, PHYS_CLOCK_BASE);
    MAP_OR_FAIL(s_pwm_reg,   PHYS_PWM_BASE);
#undef MAP_OR_FAIL

    s_enable_dma();
    s_init_waves();

    s_initialized = true;
    return 0;
}

void exit_pwm_module(int millis)
{
    if (!s_initialized) return;

    s_stop_pwm();
    s_stop_dma(millis);
    s_clear_all_waves();
    s_free_all_spots();

    if (s_clock_reg) { munmap((void *)s_clock_reg, PAGE_SIZE); s_clock_reg = NULL; }
    if (s_pwm_reg)   { munmap((void *)s_pwm_reg,   PAGE_SIZE); s_pwm_reg   = NULL; }

    s_waveform_started = false;
    s_initialized = false;
}

int set_pwm_gpio(int gpio)
{
    if (s_validate_gpio(gpio) < 0) return -1;
    pibase_gpio_set_mode_output(gpio);
    return 0;
}

int set_pwm_frequency(int gpio, int freq)
{
    if (s_validate_gpio(gpio) < 0 || s_validate_freq(freq) < 0) return -1;
    return s_set_frequency(gpio, freq);
}

int set_pwm_range(int gpio, int range)
{
    if (s_validate_gpio(gpio) < 0 || s_validate_range(range) < 0) return -1;
    Wave *w = s_get_wave(gpio);
    if (w->freq <= 0) { printf("Set frequency first on GPIO %d\n", gpio); return -1; }
    w->range       = range;
    w->range_value = 0;
    w->active      = true;
    return 0;
}

int set_pwm_value(int gpio, int value)
{
    if (s_validate_gpio(gpio) < 0) return -1;
    Wave *w = s_get_wave(gpio);
    if (value < 0 || value > w->range) {
        printf("GPIO %d: value %d out of range (0~%d)\n", gpio, value, w->range);
        return -1;
    }
    w->range_value = value;
    w->need_update = true;
    return 0;
}

int apply_pwm(void)
{
    int  synced_freq = 0;
    bool synced      = true;

    for (int i = 0; i < WAVE_NUM; i++) {
        Wave *w = &s_waves[i];
        if (!w->active) continue;
        if (synced_freq == 0) { synced_freq = w->freq; }
        else if (synced_freq != w->freq) { synced = false; break; }
    }

    return synced ? s_update_synced_waveform(synced_freq)
                  : s_update_asynced_waveform();
}
