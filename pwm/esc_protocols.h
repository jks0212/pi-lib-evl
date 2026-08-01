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
 * 두 백엔드를 하나의 per-motor API 로 감싼다. 프로토콜 id 가 백엔드를 고른다.
 *   - Analog  (pwm)  : 값 단위 = 펄스폭 µs
 *   - Digital (dshot): 값 단위 = raw DShot throttle
 *                      (0=stop, 1-47=특수커맨드, 48-2047=throttle)
 * 단위가 다르므로 호출자 UI 는 esc_proto_is_digital() 로 분기한다.
 *
 * 제약:
 *   - root 필요 (/dev/mem, /dev/dma_buffer 접근).
 *   - EscProtoCtx 는 동시에 하나만 — pilib/pwm 전역 상태를 공유한다.
 *   - esc_proto_init/deinit 이 init_pilib/init_pwm_module 을 내부에서 부른다.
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

    /* 디지털 DShot — 값 단위가 µs 가 아니라 DShot throttle 이라 min_us/max_us
     * 필드를 48(최소)/2047(최대)로 재해석한다(필드명은 호환 위해 _us 유지).
     * value 0 = MOTOR_STOP 이 진짜 정지이고, min(48) 은 아날로그 min_us(무장
     * idle)에 대응한다. 핀 제약: bank0 GPIO 1-27. */
    ESC_PROTO_DSHOT150   = 6,  /* 검증·권장 */
    ESC_PROTO_DSHOT300   = 7,  /* ⚠ 실험 전용 — 간헐 지터, dshot.h 참조 */
    ESC_PROTO_COUNT
} EscProto;

#define MAX_MOTORS  8

/*
 * esc_proto_deinit() 이 teardown 전에 "펄스 없음"(line low) 파형을 유지하는
 * 시간. DMA 파형이 all-low 로 넘어가 모든 핀이 LOW 로 안정된 뒤 채널을 멈춰야,
 * teardown 순간 잘린 펄스가 유휴 모터를 튕기지 않는다. ESC spin-down 이 아니라
 * 파형 몇 주기만 덮으면 되고, 가장 느린 PWM50 이 20ms 주기다.
 */
#define SAFE_END_MILLIS 50

typedef struct EscProtoCtx EscProtoCtx;

/*
 *   gpios[] : GPIO 번호 배열 (1-31)
 *   count   : 1-MAX_MOTORS
 * 반환 시점에 모든 출력이 min_us 로 무장되어 있다. 실패 시 NULL.
 */
EscProtoCtx *esc_proto_init(EscProto proto, const int *gpios, int count);

/* NULL 안전. */
void esc_proto_deinit(EscProtoCtx *ctx);

/*
 * pulse_us 는 [min_us, max_us] 범위여야 한다. Digital(DShot)에 한해 범위 밖
 * 0(MOTOR_STOP)도 허용된다. 변경은 esc_proto_apply() 전까지 버퍼링된다.
 * 반환 0 / -1(미등록 gpio 또는 범위 초과).
 */
int esc_proto_set(EscProtoCtx *ctx, int gpio, int pulse_us);
int esc_proto_set_all(EscProtoCtx *ctx, int pulse_us);

/* 버퍼링된 변경을 하드웨어에 반영 — DMA 파형을 재시작한다. */
int esc_proto_apply(EscProtoCtx *ctx);

/* min_us 로 설정 후 즉시 반영. ESC 전원 인가 뒤 무장 시퀀스 완료용. */
int esc_proto_arm(EscProtoCtx *ctx);

/* 0(펄스 없음)으로 즉시 반영. 하드웨어는 유지되므로 완전 종료는 deinit. */
int esc_proto_stop(EscProtoCtx *ctx);

int esc_proto_min_us(const EscProtoCtx *ctx);
int esc_proto_max_us(const EscProtoCtx *ctx);
int esc_proto_motor_count(const EscProtoCtx *ctx);
int esc_proto_current_us(const EscProtoCtx *ctx, int motor_idx);
const char *esc_proto_name(EscProto proto);
int esc_proto_is_digital(const EscProtoCtx *ctx);

/* Digital 은 dshot_dump() 로 위임하고, Analog 은 pwm 에 대응물이 없어 안내만
 * 출력한다. NULL 안전. */
void esc_proto_dump(const EscProtoCtx *ctx);

#ifdef __cplusplus
}
#endif

#endif /* ESC_PROTOCOLS_H */
