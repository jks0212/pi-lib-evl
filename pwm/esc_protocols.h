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
 * esc_protocols.h — ESC PWM/OneShot/DShot Protocol Library
 *
 * Wraps two backends behind one per-motor API; the protocol id picks one.
 *   - Analog  (pwm)  : values are pulse widths in us
 *   - Digital (dshot): values are raw DShot throttle
 *                      (0=stop, 1-47=special commands, 48-2047=throttle)
 * The units differ, so callers should branch on esc_proto_is_digital().
 */

#ifndef ESC_PROTOCOLS_H
#define ESC_PROTOCOLS_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ESC_PROTO_PWM50      = 0,  /* Standard PWM  50 Hz  (1000-2000 us) */
    ESC_PROTO_PWM100     = 1,  /* Standard PWM 100 Hz  (1000-2000 us) */
    ESC_PROTO_PWM200     = 2,  /* Standard PWM 200 Hz  (1000-2000 us) */
    ESC_PROTO_PWM400     = 3,  /* Standard PWM 400 Hz  (1000-2000 us) */
    ESC_PROTO_ONESHOT125 = 4,  /* OneShot125   2000 Hz  ( 125- 250 us) */
    ESC_PROTO_ONESHOT42  = 5,  /* OneShot42    5000 Hz  (  42-  84 us) */

    /* Digital DShot - values are DShot throttle rather than us, so the
     * min_us/max_us fields are reinterpreted as 48 (min) and 2047 (max); the
     * field names keep the _us suffix for compatibility. value 0 = MOTOR_STOP
     * is the real stop, while min (48) corresponds to the analog min_us (armed
     * idle). Pin limit: bank0 GPIO 1-31, same as pwm. */
    ESC_PROTO_DSHOT150   = 6,  /* verified, recommended */
    ESC_PROTO_DSHOT300   = 7,  /* experimental: jitter, see dshot.h */
    ESC_PROTO_COUNT
} EscProto;

#define MAX_MOTORS  8

/*
 * How long esc_proto_deinit() keeps a "no pulse" (line low) waveform running
 * before teardown. The channel must stop only after the DMA waveform has moved
 * to all-low and every pin has settled LOW, otherwise a clipped pulse at
 * teardown can twitch an idle motor. This only needs to cover a few waveform
 * periods, not the ESC spin-down; the slowest protocol, PWM50, has a 20 ms
 * period.
 */
#define SAFE_END_MILLIS 50

typedef struct EscProtoCtx EscProtoCtx;

/*
 *   gpios[] : array of GPIO numbers (1-31)
 *   count   : 1-MAX_MOTORS
 * The output on return differs per backend: Analog emits min_us (armed idle),
 * while Digital only streams a value-0 (MOTOR_STOP) frame. Digital reaches the
 * real idle throttle only after esc_proto_arm(). Returns NULL on failure.
 */
EscProtoCtx *esc_proto_init(EscProto proto, const int *gpios, int count);

/* NULL-safe. */
void esc_proto_deinit(EscProtoCtx *ctx);

/*
 * pulse_us must lie within [min_us, max_us]. For Digital (DShot) only, the
 * out-of-range value 0 (MOTOR_STOP) is also accepted. Changes are buffered
 * until esc_proto_apply(). Returns 0 / -1 (unknown gpio or out of range).
 */
int esc_proto_set(EscProtoCtx *ctx, int gpio, int pulse_us);
int esc_proto_set_all(EscProtoCtx *ctx, int pulse_us);

/* Push the buffered changes to hardware, restarting the DMA waveform. */
int esc_proto_apply(EscProtoCtx *ctx);

/* Set every motor to min_us and apply at once, completing the arming
 * sequence after the ESCs are powered up. */
int esc_proto_arm(EscProtoCtx *ctx);

/* Apply 0 (no pulse) immediately. Hardware stays up; use deinit to finish. */
int esc_proto_stop(EscProtoCtx *ctx);

int esc_proto_min_us(const EscProtoCtx *ctx);
int esc_proto_max_us(const EscProtoCtx *ctx);
int esc_proto_motor_count(const EscProtoCtx *ctx);
int esc_proto_current_us(const EscProtoCtx *ctx, int motor_idx);
const char *esc_proto_name(EscProto proto);
int esc_proto_is_digital(const EscProtoCtx *ctx);

/* Digital forwards to dshot_dump(); Analog has no pwm equivalent and only
 * prints a notice. NULL-safe. */
void esc_proto_dump(const EscProtoCtx *ctx);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOLS_H */
