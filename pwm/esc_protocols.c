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
 * esc_protocols.c — ESC PWM/OneShot Protocol Library Implementation
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include "pibase.h"
#include "pwm.h"
#include "dshot.h"
#include "esc_protocols.h"

/* =========================================================================
 * Internal protocol table
 *
 * digital==0: analog (pwm). min_us/max_us are pulse widths in us and freq_hz
 *             is the PWM frequency.
 * digital!=0: digital (dshot). min_us/max_us hold DShot throttle values
 *             (48/2047) and freq_hz is the frame repeat rate, passed straight
 *             to dshot_init as the single source. dshot_speed selects the
 *             backend bitrate. freq_hz must be >= the esc_proto_apply call
 *             rate; see the constraints in dshot.h.
 * ========================================================================= */
typedef struct {
    const char  *name;
    int          freq_hz;
    int          min_us;
    int          max_us;
    int          digital;
    DshotSpeed   dshot_speed;
} EscProtoInfo;

static const EscProtoInfo PROTO_TABLE[ESC_PROTO_COUNT] = {
    [ESC_PROTO_PWM50]      = { "Standard PWM  50 Hz  (1000-2000 us)",    50, 1000, 2000, 0, 0 },
    [ESC_PROTO_PWM100]     = { "Standard PWM 100 Hz  (1000-2000 us)",   100, 1000, 2000, 0, 0 },
    [ESC_PROTO_PWM200]     = { "Standard PWM 200 Hz  (1000-2000 us)",   200, 1000, 2000, 0, 0 },
    [ESC_PROTO_PWM400]     = { "Standard PWM 400 Hz  (1000-2000 us)",   400, 1000, 2000, 0, 0 },
    [ESC_PROTO_ONESHOT125] = { "OneShot125   2000 Hz  ( 125- 250 us)", 2000,  125,  250, 0, 0 },
    [ESC_PROTO_ONESHOT42]  = { "OneShot42    5000 Hz  (  42-  84 us)", 5000,   42,   84, 0, 0 },
    [ESC_PROTO_DSHOT150]   = { "DShot150   (digital, value 48-2047) - verified",
                                4000, 48, 2047, 1, DSHOT_SPEED_150 },
    [ESC_PROTO_DSHOT300]   = { "DShot300   (digital, value 48-2047) - experimental/jitter",
                                8000, 48, 2047, 1, DSHOT_SPEED_300 },
};

#define PWM_RANGE 10000

struct EscProtoCtx {
    const EscProtoInfo *proto;
    int                 gpios[MAX_MOTORS];
    int                 current_us[MAX_MOTORS];
    int                 count;
};

static int pulse_to_value(int pulse_us, int freq_hz)
{
    return (int)((int64_t)pulse_us * freq_hz * PWM_RANGE / 1000000);
}

static int find_motor(const EscProtoCtx *ctx, int gpio)
{
    for (int i = 0; i < ctx->count; i++) {
        if (ctx->gpios[i] == gpio)
            return i;
    }
    return -1;
}

EscProtoCtx *esc_proto_init(EscProto proto, const int *gpios, int count)
{
    if (proto < 0 || proto >= ESC_PROTO_COUNT) {
        fprintf(stderr, "esc_proto_init: invalid protocol %d\n", proto);
        return NULL;
    }
    if (!gpios || count < 1 || count > MAX_MOTORS) {
        fprintf(stderr, "esc_proto_init: motor count must be 1-%d, got %d\n",
                MAX_MOTORS, count);
        return NULL;
    }
    for (int i = 0; i < count; i++) {
        if (gpios[i] < 1 || gpios[i] > 31) {
            fprintf(stderr, "esc_proto_init: invalid GPIO %d (must be 1-31)\n", gpios[i]);
            return NULL;
        }
    }

    EscProtoCtx *ctx = malloc(sizeof(*ctx));
    if (!ctx) return NULL;
    memset(ctx, 0, sizeof(*ctx));

    ctx->proto = &PROTO_TABLE[proto];
    ctx->count = count;
    for (int i = 0; i < count; i++) {
        ctx->gpios[i]      = gpios[i];
        ctx->current_us[i] = ctx->proto->min_us;
    }

    if (init_pilib(PIBASE_INIT_DMABUF) < 0) {
        fprintf(stderr, "esc_proto_init: init_pilib failed\n");
        free(ctx);
        return NULL;
    }

    if (ctx->proto->digital) {
        /* --- digital (dshot, DMA->GPIO) backend --- */
        if (dshot_init(ctx->gpios, count, ctx->proto->dshot_speed,
                       ctx->proto->freq_hz) < 0) {
            fprintf(stderr, "esc_proto_init: dshot_init failed\n");
            exit_pilib();
            free(ctx);
            return NULL;
        }
        /* dshot_init already emitted one value-0 warm-up frame (pins low =
         * MOTOR_STOP idle). Actual rotation starts from esc_proto_apply() after
         * esc_proto_arm(); unlike analog, min_us is not emitted here. */
        return ctx;
    }

    /* --- analog (pwm) backend --- */
    if (init_pwm_module() < 0) {
        fprintf(stderr, "esc_proto_init: init_pwm_module failed\n");
        exit_pilib();
        free(ctx);
        return NULL;
    }

    for (int i = 0; i < count; i++) {
        int g = ctx->gpios[i];
        if (set_pwm_gpio(g) < 0 ||
            set_pwm_frequency(g, ctx->proto->freq_hz) < 0 ||
            set_pwm_range(g, PWM_RANGE) < 0 ||
            set_pwm_value(g, pulse_to_value(ctx->proto->min_us,
                                            ctx->proto->freq_hz)) < 0) {
            fprintf(stderr, "esc_proto_init: PWM setup failed for GPIO %d\n", g);
            exit_pwm_module(SAFE_END_MILLIS);
            exit_pilib();
            free(ctx);
            return NULL;
        }
    }
    apply_pwm();

    return ctx;
}

void esc_proto_deinit(EscProtoCtx *ctx)
{
    if (!ctx) return;

    if (ctx->proto->digital) {
        /* DShot runs free-running DMA, so there is no SAFE_END handoff to do.
         * dshot_exit() finishes with a MOTOR_STOP frame and all pins low. */
        dshot_exit();
        exit_pilib();
        free(ctx);
        return;
    }

    /*
     * Safe shutdown sequence.
     *
     * The motor is normally already idle when we get here; the goal is to tear
     * down without emitting a stray pulse. The hazard is the teardown leaving a
     * pin frozen partway through a HIGH pulse and holding it: to an ESC that
     * reads as one wide throttle pulse and briefly twitches the motor.
     *
     * So command a steady "no pulse" (line low) and let the DMA waveform hand
     * off to the all-low waveform — with PWM+DMA still running — so every pin is
     * already settled LOW *before* we stop. Then exit_pwm_module(0) stops PWM,
     * resets the DMA channel, and drives the pins low with no dwell in between,
     * leaving no window in which a frozen HIGH level could be held.
     */
    for (int i = 0; i < ctx->count; i++)
        set_pwm_value(ctx->gpios[i], 0);
    apply_pwm();

    usleep(SAFE_END_MILLIS * 1000);   /* let the all-low waveform settle the pins */

    exit_pwm_module(0);
    exit_pilib();
    free(ctx);
}

int esc_proto_set(EscProtoCtx *ctx, int gpio, int pulse_us)
{
    if (!ctx) return -1;

    /* For DShot, 0 (MOTOR_STOP) is a separate valid value outside the throttle
     * range (min_us..max_us): it is a stop command, which is not the same as
     * min_us (48, the lowest spinning throttle). */
    int stop_ok = ctx->proto->digital && pulse_us == 0;
    if (!stop_ok && (pulse_us < ctx->proto->min_us || pulse_us > ctx->proto->max_us)) {
        fprintf(stderr, "esc_proto_set: GPIO %d pulse %d out of range [%d, %d]\n",
                gpio, pulse_us, ctx->proto->min_us, ctx->proto->max_us);
        return -1;
    }

    int idx = find_motor(ctx, gpio);
    if (idx < 0) {
        fprintf(stderr, "esc_proto_set: GPIO %d not registered\n", gpio);
        return -1;
    }

    if (!ctx->proto->digital)
        set_pwm_value(gpio, pulse_to_value(pulse_us, ctx->proto->freq_hz));
    ctx->current_us[idx] = pulse_us;
    return 0;
}

int esc_proto_set_all(EscProtoCtx *ctx, int pulse_us)
{
    if (!ctx) return -1;

    int digital = ctx->proto->digital;
    int stop_ok = digital && pulse_us == 0;   /* DShot MOTOR_STOP — see esc_proto_set() */
    if (!stop_ok && (pulse_us < ctx->proto->min_us || pulse_us > ctx->proto->max_us)) {
        fprintf(stderr, "esc_proto_set_all: pulse %d out of range [%d, %d]\n",
                pulse_us, ctx->proto->min_us, ctx->proto->max_us);
        return -1;
    }

    int val = digital ? 0 : pulse_to_value(pulse_us, ctx->proto->freq_hz);
    for (int i = 0; i < ctx->count; i++) {
        if (!digital) set_pwm_value(ctx->gpios[i], val);
        ctx->current_us[i] = pulse_us;
    }
    return 0;
}

int esc_proto_apply(EscProtoCtx *ctx)
{
    if (!ctx) return -1;

    if (ctx->proto->digital) {
        /* current_us[] holds DShot throttle values (48-2047). Emit one frame
         * now; DMA repeats it afterwards, so this only needs calling when the
         * values change. */
        uint16_t vals[MAX_MOTORS];
        for (int i = 0; i < ctx->count; i++)
            vals[i] = (uint16_t)ctx->current_us[i];
        return dshot_send(vals);
    }
    return apply_pwm();
}

int esc_proto_arm(EscProtoCtx *ctx)
{
    if (!ctx) return -1;

    if (ctx->proto->digital) {
        uint16_t zero[MAX_MOTORS] = { 0 };
        for (int i = 0; i < ctx->count; i++)
            ctx->current_us[i] = ctx->proto->min_us;
        return dshot_send(zero);
    }

    if (esc_proto_set_all(ctx, ctx->proto->min_us) < 0) return -1;
    return apply_pwm();
}

int esc_proto_stop(EscProtoCtx *ctx)
{
    if (!ctx) return -1;

    if (ctx->proto->digital) {
        uint16_t zero[MAX_MOTORS] = { 0 };
        return dshot_send(zero);
    }

    for (int i = 0; i < ctx->count; i++)
        set_pwm_value(ctx->gpios[i], 0);
    return apply_pwm();
}

int esc_proto_min_us(const EscProtoCtx *ctx)
{
    return ctx ? ctx->proto->min_us : -1;
}

int esc_proto_max_us(const EscProtoCtx *ctx)
{
    return ctx ? ctx->proto->max_us : -1;
}

int esc_proto_motor_count(const EscProtoCtx *ctx)
{
    return ctx ? ctx->count : 0;
}

int esc_proto_current_us(const EscProtoCtx *ctx, int motor_idx)
{
    if (!ctx || motor_idx < 0 || motor_idx >= ctx->count) return -1;
    return ctx->current_us[motor_idx];
}

const char *esc_proto_name(EscProto proto)
{
    if (proto < 0 || proto >= ESC_PROTO_COUNT) return "(unknown)";
    return PROTO_TABLE[proto].name;
}

int esc_proto_is_digital(const EscProtoCtx *ctx)
{
    return ctx ? ctx->proto->digital : 0;
}

void esc_proto_dump(const EscProtoCtx *ctx)
{
    if (!ctx) return;

    if (ctx->proto->digital) {
        dshot_dump();
        return;
    }
    printf("esc_proto_dump: analog (pwm) has no register dump\n");
}
