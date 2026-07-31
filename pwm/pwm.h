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

/* =========================================================================
 * Clock Register Offsets (byte offset from PHYS_CLOCK_BASE)
 * ========================================================================= */
#define CM_PWMCTL   0xA0
#define CM_PWMDIV   0xA4
#define CM_PASSWORD (0x5A << 24)

/* =========================================================================
 * PWM Register Offsets (byte offset from PHYS_PWM_BASE)
 * ========================================================================= */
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
 * Channel 5 is used for PWM pacing.  Do NOT assign this channel to spi.
 * ========================================================================= */
#define DMA_CHAN        5
#define DMA_PWM_DREQ    5

#define DMA_NO_WIDE_BURSTS  (1u << 26)
#define DMA_WAIT_RESP       (1u << 3)
#define DMA_CB_DEST_INC     (1u << 4)
#define DMA_CB_SRC_INC      (1u << 8)

#define DELAY_TI    (DMA_NO_WIDE_BURSTS | DMA_WAIT_RESP)
#define PWM_TI      ((1u << 6) | ((uint32_t)DMA_PWM_DREQ << 16) | DELAY_TI)

/* =========================================================================
 * PWM Waveform Limits
 * ========================================================================= */
#define MIN_GPIO_NUM    1
#define MAX_GPIO_NUM    32
#define MIN_FREQ        1
#define MAX_FREQ        1000000
#define MIN_RANGE       1
#define MAX_RANGE       10000

#define WAVE_NUM    MAX_GPIO_NUM
#define CB_MAX      6000        // max DMA control blocks; enforced in set_frequency()

/* =========================================================================
 * Types
 * ========================================================================= */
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

/* =========================================================================
 * PWM Module Public API
 * =========================================================================
 * Call init_pilib() before init_pwm_module().
 * Call exit_pwm_module() before exit_pilib().
 * ========================================================================= */

/* Initialise PWM hardware and DMA channel 5.  Returns 0 or -1. */
int  init_pwm_module(void);

/* Stop PWM, release clock/PWM register maps, free wave resources. */
void exit_pwm_module(int millis);

/* Configure a GPIO pin for PWM output. */
int set_pwm_gpio(int gpio);

/* Set carrier frequency (Hz).  Must be a divisor of 1,000,000. */
int set_pwm_frequency(int gpio, int frequency);

/* Set duty-cycle range (denominator).  Value is numerator in apply_pwm(). */
int set_pwm_range(int gpio, int range);

/* Set current duty-cycle value (0 ≤ value ≤ range). */
int set_pwm_value(int gpio, int value);

/* Build and start the DMA waveform with all pending changes. */
int apply_pwm(void);

#endif /* PWM_H */
