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

#ifndef PWM_H
#define PWM_H

#include "pibase.h"

#define CM_PWMCTL   0xA0
#define CM_PWMDIV   0xA4
#define CM_PASSWORD (0x5A << 24)

#define PWM_CTL     0x00
#define PWM_STA     0x04
#define PWM_DMAC    0x08
#define PWM_RNG1    0x10
#define PWM_DAT1    0x14
#define PWM_FIF1    0x18
#define PWM_RNG2    0x20
#define PWM_DAT2    0x24

/* PWM control bits */
#define PWM_ENAB        1
#define PWM_CTL_USEF1   (1 << 5)
#define PWM_DMAC_ENAB   (1u << 31)
#define PWM_DMAC_THRSHLD ((15 << 8) | (15 << 0))

/* =========================================================================
 * PWM DMA Configuration
 * =========================================================================
 * Channel 5 is used for PWM pacing.
 * ========================================================================= */
#define DMA_CHAN        5
#define DMA_PWM_DREQ    5

#define DMA_NO_WIDE_BURSTS  (1u << 26)
#define DMA_WAIT_RESP       (1u << 3)
#define DMA_CB_DEST_INC     (1u << 4)
#define DMA_CB_SRC_INC      (1u << 8)

#define DELAY_TI    (DMA_NO_WIDE_BURSTS | DMA_WAIT_RESP)
#define PWM_TI      ((1u << 6) | ((uint32_t)DMA_PWM_DREQ << 16) | DELAY_TI)

#define MIN_GPIO_NUM    1
/* Waveforms are emitted through GPSET0/GPCLR0 only, so nothing outside bank0
 * (GPIO 0-31) can be expressed. Allowing 32 would make the mask 1u<<32, which
 * evaluates to 0 and silently emits nothing. */
#define MAX_GPIO_NUM    31
#define MIN_FREQ        1
#define MAX_FREQ        1000000
#define MIN_RANGE       1
#define MAX_RANGE       10000

#define WAVE_NUM    MAX_GPIO_NUM
#define CB_MAX      6000        // max DMA control blocks; enforced in set_frequency()

typedef enum {
    BUF_0,
    BUF_1,
    BUF_2
} BufferIdx;

typedef struct {
    uint32_t gpio;
    int freq;
    int range;
    int period;
    int range_value;
    int period_value;
    int spot_num;
    int *set_spots;
    int *clr_spots;
    bool active;
    bool always_on;
    bool always_off;
    bool need_update;
} Wave;

typedef struct {
    uint32_t gpio;
    uint32_t gpio_reg;
    int spot;
} WaveformEvent;

/* Call after init_pilib(PIBASE_INIT_DMABUF); the DMA waveform buffer is
 * required, so this fails if pibase was initialised without DMABUF. */
int  init_pwm_module(void);

/* millis is a delay taken *after* the DMA channel is reset. The waveform is
 * already stopped during that window, so each pin holds whatever level it
 * froze at — freezing HIGH reads as one pulse that wide. To shut down safely,
 * drive an all-low waveform yourself to settle the pins first, then call this
 * with millis=0 (which is what esc_proto_deinit does). */
void exit_pwm_module(int millis);

int set_pwm_gpio(int gpio);

/* Carrier frequency in Hz. Must be a divisor of 1,000,000. */
int set_pwm_frequency(int gpio, int frequency);

/* Duty denominator; set_pwm_value() supplies the numerator. */
int set_pwm_range(int gpio, int range);

/* 0 ≤ value ≤ range */
int set_pwm_value(int gpio, int value);

/* Build and start the DMA waveform from all pending changes. */
int apply_pwm(void);

#endif /* PWM_H */
