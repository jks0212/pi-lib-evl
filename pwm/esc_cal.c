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

/*
 * esc_cal.c — ESC Throttle Range Calibration Utility
 *
 * Generates precise PWM or OneShot signals via DMA-driven PWM for ESC
 * throttle range calibration.  Supports 1–8 ESCs simultaneously.
 *
 * Build  : make esc_cal
 * Run    : sudo ./esc_cal
 *
 * Calibration sequence:
 *   1. Select signal type and enter GPIO pin(s)
 *   2. ESC(s) must be POWERED OFF at program start
 *   3. Program outputs MAX throttle — power on ESC(s), wait for HIGH beeps
 *   4. Press Enter — program switches to MIN throttle
 *   5. Wait for calibration confirmation beeps
 *   6. Done — ESC throttle range is now set
 *
 * Signal types and pulse ranges:
 *   Standard PWM  50 Hz  : 1000–2000 µs  (standard servo protocol)
 *   Standard PWM 100 Hz  : 1000–2000 µs
 *   Standard PWM 200 Hz  : 1000–2000 µs
 *   Standard PWM 400 Hz  : 1000–2000 µs  (common flight controller rate)
 *   OneShot125   2000 Hz :  125– 250 µs  (8× faster than standard)
 *   OneShot42    5000 Hz :   42–  84 µs  (24× faster than standard)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "pibase.h"
#include "pwm.h"

/* =========================================================================
 * Signal Type Table
 * ========================================================================= */
typedef struct {
    const char *name;
    int         freq_hz;
    int         min_us;   /* min throttle pulse width in microseconds */
    int         max_us;   /* max throttle pulse width in microseconds */
} SignalType;

static const SignalType SIGNAL_TYPES[] = {
    { "Standard PWM  50 Hz  (1000–2000 µs)",   50,   1000, 2000 },
    { "Standard PWM 100 Hz  (1000–2000 µs)",  100,   1000, 2000 },
    { "Standard PWM 200 Hz  (1000–2000 µs)",  200,   1000, 2000 },
    { "Standard PWM 400 Hz  (1000–2000 µs)",  400,   1000, 2000 },
    { "OneShot125   2000 Hz  ( 125– 250 µs)", 2000,   125,  250 },
    { "OneShot42    5000 Hz  (  42–  84 µs)", 5000,    42,   84 },
};
#define SIGNAL_TYPE_COUNT ((int)(sizeof(SIGNAL_TYPES) / sizeof(SIGNAL_TYPES[0])))

/* =========================================================================
 * Constants
 * ========================================================================= */
#define PWM_RANGE   10000   /* denominator for all signal types; gives 0.01% resolution */
#define MAX_ESC     8

/*
 * SAFE_END_MS — short dwell that lets the DMA "all low" waveform hand off so
 * every pin is already settled LOW before exit_pwm_module() stops the channel.
 * 40 ms covers up to 2 full periods of the slowest protocol here (PWM50, 20 ms
 * period), preventing a stray partial pulse at teardown that could briefly
 * twitch an idle motor.
 */
#define SAFE_END_MS 40

/* =========================================================================
 * Helpers
 * ========================================================================= */

/*
 * pulse_to_value — convert pulse width to pwm value.
 *   duty = pulse_us / period_us = pulse_us * freq_hz / 1,000,000
 *   value = duty * range
 */
static int pulse_to_value(int pulse_us, int freq_hz)
{
    return (int)((int64_t)pulse_us * freq_hz * PWM_RANGE / 1000000);
}

static void set_all(const int gpios[], int count, int value)
{
    for (int i = 0; i < count; i++)
        set_pwm_value(gpios[i], value);
    apply_pwm();
}

/* Flush stdin then block until user presses Enter. */
static void wait_enter(const char *prompt)
{
    printf("%s", prompt);
    fflush(stdout);
    int c;
    while ((c = getchar()) != '\n' && c != EOF)
        ;
}

/* =========================================================================
 * Main
 * ========================================================================= */
int main(void)
{
    int gpios[MAX_ESC];
    int gpio_count = 0;

    printf("============================================================\n");
    printf("  ESC Throttle Range Calibration\n");
    printf("============================================================\n\n");

    /* ------------------------------------------------------------------ *
     * Signal type selection
     * ------------------------------------------------------------------ */
    printf("Signal type:\n");
    for (int i = 0; i < SIGNAL_TYPE_COUNT; i++)
        printf("  %d. %s\n", i + 1, SIGNAL_TYPES[i].name);
    printf("\nEnter choice [1-%d]: ", SIGNAL_TYPE_COUNT);
    fflush(stdout);

    int choice = 0;
    if (scanf("%d", &choice) != 1 || choice < 1 || choice > SIGNAL_TYPE_COUNT) {
        fprintf(stderr, "Invalid choice.\n");
        return 1;
    }
    const SignalType *sig = &SIGNAL_TYPES[choice - 1];

    /* ------------------------------------------------------------------ *
     * GPIO pin input
     * ------------------------------------------------------------------ */
    printf("\nNumber of ESCs [1-%d]: ", MAX_ESC);
    fflush(stdout);
    if (scanf("%d", &gpio_count) != 1 || gpio_count < 1 || gpio_count > MAX_ESC) {
        fprintf(stderr, "Invalid ESC count.\n");
        return 1;
    }

    printf("Enter GPIO pin(s), space-separated: ");
    fflush(stdout);
    for (int i = 0; i < gpio_count; i++) {
        if (scanf("%d", &gpios[i]) != 1 || gpios[i] < 1 || gpios[i] > 31) {
            fprintf(stderr, "\nInvalid GPIO number. Must be 1–31.\n");
            return 1;
        }
    }

    /* ------------------------------------------------------------------ *
     * Configuration summary
     * ------------------------------------------------------------------ */
    int val_max = pulse_to_value(sig->max_us, sig->freq_hz);
    int val_min = pulse_to_value(sig->min_us, sig->freq_hz);

    printf("\n------------------------------------------------------------\n");
    printf("  Signal : %s\n", sig->name);
    printf("  GPIO(s): ");
    for (int i = 0; i < gpio_count; i++)
        printf("%d%s", gpios[i], i < gpio_count - 1 ? ", " : "\n");
    printf("  MAX pulse: %d µs  (value %d / %d)\n", sig->max_us, val_max, PWM_RANGE);
    printf("  MIN pulse: %d µs  (value %d / %d)\n", sig->min_us, val_min, PWM_RANGE);
    printf("------------------------------------------------------------\n\n");

    /* ------------------------------------------------------------------ *
     * Hardware init
     * ------------------------------------------------------------------ */
    if (init_pilib() < 0) {
        fprintf(stderr, "init_pilib failed\n");
        return 1;
    }

    if (init_pwm_module() < 0) {
        fprintf(stderr, "init_pwm_module failed\n");
        exit_pilib();
        return 1;
    }

    for (int i = 0; i < gpio_count; i++) {
        int g = gpios[i];
        if (set_pwm_gpio(g) < 0 ||
            set_pwm_frequency(g, sig->freq_hz) < 0 ||
            set_pwm_range(g, PWM_RANGE) < 0 ||
            set_pwm_value(g, 0) < 0) {
            fprintf(stderr, "PWM setup failed for GPIO %d\n", g);
            exit_pwm_module(0);     /* no waveform running yet → no dwell needed */
            exit_pilib();
            return 1;
        }
    }

    /* ------------------------------------------------------------------ *
     * STEP 1 — MAX throttle
     * ------------------------------------------------------------------ */
    printf("============================================================\n");
    printf("  STEP 1 of 2 — MAX throttle signal active\n");
    printf("------------------------------------------------------------\n");
    printf("  > Make sure ESC(s) are POWERED OFF.\n");
    printf("  > Power ON your ESC(s) now.\n");
    printf("  > Wait for HIGH-pitched beeps (max throttle acknowledged).\n");
    printf("============================================================\n");

    set_all(gpios, gpio_count, val_max);

    wait_enter("\nPress Enter after you hear the HIGH beeps...");

    /* ------------------------------------------------------------------ *
     * STEP 2 — MIN throttle (triggers calibration)
     * ------------------------------------------------------------------ */
    set_all(gpios, gpio_count, val_min);

    printf("\n============================================================\n");
    printf("  STEP 2 of 2 — MIN throttle signal active\n");
    printf("------------------------------------------------------------\n");
    printf("  > Wait for confirmation beeps (calibration complete).\n");
    printf("  > Some ESCs play a short melody or repeated beeps.\n");
    printf("============================================================\n");

    wait_enter("\nPress Enter after the calibration beeps finish...");

    /* ------------------------------------------------------------------ *
     * Done
     * ------------------------------------------------------------------ */
    printf("\n============================================================\n");
    printf("  Calibration complete!\n");
    printf("  The ESC(s) throttle range is now saved.\n");
    printf("============================================================\n");

    wait_enter("\nPress Enter to exit (outputs will be silenced)...");

    /* Drive a steady "no pulse" (line low) waveform and let it hand off, so
     * every pin is settled LOW *before* exit_pwm_module() stops the channel.
     * Otherwise the pin can freeze mid-pulse and read as a stray throttle
     * pulse, briefly twitching an idle motor. exit_pwm_module(0) finishes
     * teardown without holding any frozen level. */
    set_all(gpios, gpio_count, 0);
    usleep(SAFE_END_MS * 1000);

    exit_pwm_module(0);
    exit_pilib();

    return 0;
}
