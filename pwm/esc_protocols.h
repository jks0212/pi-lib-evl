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
 * Provides a clean per-motor API over two backends:
 *   - Analog  (pwm, DMA→GPIO): Standard PWM (50/100/200/400 Hz), OneShot (125/42).
 *     Values are pulse widths in microseconds.
 *   - Digital (dshot, DMA→GPIO): DShot150 (검증·권장), DShot300 (⚠실험 전용 —
 *     간헐 지터, 정밀제어 부적합. 자세한 근거는 dshot.h 참조).
 *     Values are raw DShot throttle (0=stop, 1-47=특수커맨드, 48-2047=throttle).
 * The same esc_proto_* API drives both; the protocol id selects the backend.
 * esc_proto_is_digital() lets callers adapt UI (µs vs raw value) generically.
 *
 * Typical usage:
 *
 *   int gpios[] = { 12, 13, 18, 19 };
 *   EscProtoCtx *esc = esc_proto_init(ESC_PROTO_ONESHOT125, gpios, 4);
 *   if (!esc) { ... error ... }
 *
 *   esc_proto_arm(esc);              // arm at min throttle (already done by esc_proto_init)
 *
 *   esc_proto_set(esc, 12, 180);     // individual motor
 *   esc_proto_set_all(esc, 200);     // all motors
 *   esc_proto_apply(esc);            // push to hardware
 *
 *   esc_proto_deinit(esc);           // stop motors and release hardware
 *
 * Notes:
 *   - Requires root (accesses /dev/mem and /dev/dma_buffer).
 *   - Only one EscProtoCtx should be active at a time (shared pilib/pwm state).
 *   - esc_proto_init() calls init_pilib() + init_pwm_module() internally.
 *   - esc_proto_deinit() calls exit_pwm_module() + exit_pilib() internally.
 */

#ifndef ESC_PROTOCOLS_H
#define ESC_PROTOCOLS_H

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Protocol identifiers
 * ========================================================================= */
typedef enum {
    ESC_PROTO_PWM50      = 0,  /* Standard PWM  50 Hz  (1000-2000 us) */
    ESC_PROTO_PWM100     = 1,  /* Standard PWM 100 Hz  (1000-2000 us) */
    ESC_PROTO_PWM200     = 2,  /* Standard PWM 200 Hz  (1000-2000 us) */
    ESC_PROTO_PWM400     = 3,  /* Standard PWM 400 Hz  (1000-2000 us) */
    ESC_PROTO_ONESHOT125 = 4,  /* OneShot125   2000 Hz  ( 125- 250 us) */
    ESC_PROTO_ONESHOT42  = 5,  /* OneShot42    5000 Hz  (  42-  84 us) */

    /* -----------------------------------------------------------------
     * 디지털 DShot (DMA→GPIO, dshot 백엔드). 아날로그와 달리 값 단위가 µs
     * 가 아니라 DShot throttle 값이다 — min_us/max_us 필드를 "48 = 최소
     * throttle, 2047 = 최대 throttle" 로 재해석한다(필드명은 호환 위해 _us
     * 유지). value 0 은 MOTOR_STOP(정지), 1-47 은 특수 명령이라 throttle 영역
     * 에서 제외된다. esc_proto_stop() 이 value 0 을 보내는 진짜 "정지"이고,
     * min(48) 은 아날로그의 min_us(무장 idle)에 대응한다.
     * 핀 제약: dshot 은 bank0 GPIO 1-27 만 지원(esc_proto_init 이 그대로 전파).
     * ----------------------------------------------------------------- */
    ESC_PROTO_DSHOT150   = 6,  /* DShot150  (digital, value 48-2047) — 검증·권장 */
    ESC_PROTO_DSHOT300   = 7,  /* DShot300  (digital, value 48-2047) — ⚠ 실험 전용 */
    ESC_PROTO_COUNT
} EscProto;

#define MAX_MOTORS  8

/*
 * SAFE_END_MILLIS — how long esc_proto_deinit() drives a steady "no pulse"
 * (line low) signal, with PWM + DMA still running, before tearing down.
 *
 * This lets the DMA waveform hand off to the all-low waveform so every pin is
 * already settled LOW before the channel is stopped — preventing a stray
 * partial pulse at teardown (which can briefly twitch an otherwise-idle motor).
 * It only needs to cover a few waveform periods, NOT any ESC spin-down time;
 * the slowest protocol (PWM50) has a 20 ms period, so ~100 ms is generous
 * margin across all protocols.
 *
 * 프로토콜        freq	     주기 T	    이론 최소(1×T)	권장 (2×T)
 * PWM50    	50 Hz   	20 ms	    20 ms   	    40 ms
 * PWM100   	100 Hz  	10 ms	    10 ms   	    20 ms
 * PWM200   	200 Hz  	5 ms	    5 ms         	10 ms
 * PWM400   	400 Hz  	2.5 ms  	2.5 ms       	5 ms
 * OneShot125	2000 Hz	    0.5 ms  	0.5 ms      	1 ms
 * OneShot42	5000 Hz	    0.2 ms  	0.2 ms      	0.4 ms
 */
 
#define SAFE_END_MILLIS 50

/* Opaque context — allocated by esc_proto_init(), freed by esc_proto_deinit() */
typedef struct EscProtoCtx EscProtoCtx;

/* =========================================================================
 * Init / teardown
 * ========================================================================= */

/*
 * esc_proto_init — initialise hardware and configure motor outputs.
 *
 *   proto   : signal protocol (EscProto)
 *   gpios[] : array of GPIO pin numbers (1-31)
 *   count   : number of motors (1-MAX_MOTORS)
 *
 * All outputs are armed at min_us upon return.
 * Returns a context pointer on success, NULL on error.
 */
EscProtoCtx *esc_proto_init(EscProto proto, const int *gpios, int count);

/*
 * esc_proto_deinit — stop all motors (zero signal) and release hardware.
 *   Safe to call with NULL.
 */
void esc_proto_deinit(EscProtoCtx *ctx);

/* =========================================================================
 * Motor control
 * ========================================================================= */

/*
 * esc_proto_set — queue a new pulse width for one motor.
 *
 *   gpio     : GPIO number of the target motor
 *   pulse_us : pulse width in us (must be within [min_us, max_us]).
 *              Digital(DShot): 0(MOTOR_STOP) is also accepted as a special
 *              case outside [min_us, max_us] — see the DShot notes above.
 *
 * Changes are buffered until esc_proto_apply() is called.
 * Returns 0 on success, -1 if gpio not registered or value out of range.
 */
int esc_proto_set(EscProtoCtx *ctx, int gpio, int pulse_us);

/*
 * esc_proto_set_all — queue a new pulse width for all motors.
 *   Digital(DShot): 0(MOTOR_STOP) also accepted — see esc_proto_set().
 *   Returns 0 on success, -1 if value out of range.
 */
int esc_proto_set_all(EscProtoCtx *ctx, int pulse_us);

/*
 * esc_proto_apply — push all queued changes to hardware (restarts DMA waveform).
 *   Returns 0 on success, -1 on error.
 */
int esc_proto_apply(EscProtoCtx *ctx);

/*
 * esc_proto_arm — set all motors to min_us and apply immediately.
 *   Use this after powering on ESCs to complete the arming sequence.
 *   Returns 0 on success, -1 on error.
 */
int esc_proto_arm(EscProtoCtx *ctx);

/*
 * esc_proto_stop — set all motors to 0 (no pulse) and apply immediately.
 *   Does NOT release hardware; call esc_proto_deinit() when completely done.
 *   Returns 0 on success, -1 on error.
 */
int esc_proto_stop(EscProtoCtx *ctx);

/* =========================================================================
 * Info / query
 * ========================================================================= */

/* Protocol pulse-width bounds in microseconds */
int esc_proto_min_us(const EscProtoCtx *ctx);
int esc_proto_max_us(const EscProtoCtx *ctx);

/* Number of configured motors */
int esc_proto_motor_count(const EscProtoCtx *ctx);

/* Current queued pulse width for a specific motor index (0-based) */
int esc_proto_current_us(const EscProtoCtx *ctx, int motor_idx);

/* Human-readable protocol description string */
const char *esc_proto_name(EscProto proto);

/* Nonzero if ctx was initialised with a digital (DShot) protocol — lets
 * callers adapt UI/units (µs vs raw DShot value) without a switch on proto. */
int esc_proto_is_digital(const EscProtoCtx *ctx);

/*
 * esc_proto_dump — hardware/register diagnostic dump to stdout.
 *   Digital: forwards to dshot_dump() (PWM/DMA/GPIO register state).
 *   Analog:  pwm exposes no equivalent; prints a short notice instead.
 * Safe to call with NULL (no-op).
 */
void esc_proto_dump(const EscProtoCtx *ctx);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOLS_H */
