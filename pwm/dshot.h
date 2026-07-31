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

#ifndef DSHOT_H
#define DSHOT_H

#include <stdint.h>
#include <stdbool.h>
#include "pibase.h"

/* =========================================================================
 * dshot — DMA→GPIO 방식 DShot150 (Pi4 안정, 임의 핀 최대 8채널)
 * =========================================================================
 * SMI 가 Pi4 AXI 모드에서 불안정한 것과 달리, DMA→GPIO(pwm 방식)는 Pi4 에서
 * 안정적이다(pwm 검증). PWM 블록을 1MHz 페이서로 쓰고, DMA CB 체인이
 * GPSET0/GPCLR0 에 직접 써서 DShot 파형을 만든다:
 *   이벤트 e = gpio_cb(mask → GPSET0/GPCLR0) + delay_cb(dummy → PWM FIF1,
 *              txfr_len=4×µs → PWM DREQ 로 µs 단위 지연)
 *
 * ⚠ 분해능은 1µs(PWM 1MHz 페이서) → 1µs 그리드로 근사한다. 엣지 지터는
 *   gpio_cb 를 PWM DREQ 에 페이싱해 하드웨어 클럭 그리드에 락하므로 10ns 급
 *   (no-DREQ 면 200ns 실측). 남는 오차는 양자화·페이싱 여유:
 *     DShot150: T=6µs T0H=2 T1H=4 (≈167kbit, 마진±1µs) — ★검증·권장.
 *               엣지 지터 10ns 급, 파형 안정.
 *     DShot300: T=3µs T0H=1 T1H=2 (≈333kbit, 마진±0.5µs) — ⚠실험 전용.
 *
 * ⚠⚠ DShot300 실측 결론 (2026-07-10, Pi4 + EFM8BB2/Bluejay):
 *   아밍·회전은 되지만 **중간중간 약간의 지터가 발생**한다. 원인은 1µs 페이서
 *   해상도 한계 — 300 은 3µs 비트를 1µs 슬롯 3개로 쪼개 delay_cb 가 슬롯당
 *   FIFO **1워드만** 채우므로 페이싱 여유가 없어(150 은 2워드로 2배 여유) 버스
 *   경합 순간 그리드 락이 흔들린다. 근본 해결엔 sub-µs 해상도가 필요하나 이
 *   DMA→GPIO 경로로는 불가(2MHz 페이서는 FIFO 소비 2배 → 언더런 위험, 미검증).
 *   → **드론 등 정밀제어엔 부적합. 비-정밀 용도의 실험용으로만 사용 권장.**
 *      정밀제어가 필요하면 DShot150(이 모듈)을 사용.
 *
 * ⚠ 두 가지 실측 검증 대상(성패를 가름):
 *   (1) ESC 가 167kbit 근사를 DShot150 으로 자동감지하는가.
 *   (2) DMA→GPIO 엣지 지터(버스 도착 분산, 수백 ns 예상)가 이 ESC 의 마진
 *       안인가 — DShot150 은 마진이 커서 여지가 있으나, 지터 예민 ESC 에는
 *       빠듯할 수 있다.
 *
 * ⚠ PWM 블록 + DMA CH5 를 pwm 과 공유 → pwm/esc_protocols(아날로그)와
 *   동시 사용 불가. GPSET0/GPCLR0(bank0)만 → 핀 1-27.
 * ========================================================================= */

#define DSHOT_MAX_MOTORS   8
#define DSHOT_THROTTLE_MIN 48
#define DSHOT_THROTTLE_MAX 2047
/* 프레임 반복(재전송) 주파수는 dshot_init 의 frame_hz 인자로 받는다 —
 * 프로토콜별 기본값은 esc_protocols.c PROTO_TABLE 의 freq_hz 가 단일 출처. */

/* 지원 속도. 1µs 그리드 근사값(µs)은 .c 의 SPECS[] 참조. */
typedef enum {
    DSHOT_SPEED_150 = 0,   /* T=6 T0H=2 T1H=4 (≈167kbit) — ★검증·권장 */
    DSHOT_SPEED_300 = 1,   /* T=3 T0H=1 T1H=2 (≈333kbit) — ⚠실험 전용: 간헐 지터,
                                  *   정밀제어 부적합. 위 ⚠⚠ 주석 참조 */
    DSHOT_SPEED_COUNT
} DshotSpeed;

/*
 * dshot_init — PWM 1MHz 페이서·DMA·GPIO 구성.
 *   gpios[]  : 모터 GPIO(1-27, bank0), count 1-8
 *   speed    : DSHOT_SPEED_150 / _300
 *   frame_hz : 프레임 반복(재전송) 주파수. 주기(1e6/frame_hz)에서 프레임
 *              길이(150=96µs/300=48µs)를 뺀 나머지가 idle 갭이 된다.
 *              ⚠ 제약 2가지:
 *              (1) frame_hz ≥ dshot_send 호출률 — 스플라이스 체인은 send 가
 *                  노드를 생산하고 DMA 가 1개/프레임주기로 소비하므로, 프레임이
 *                  send 보다 느리면 백로그가 트리플 버퍼를 랩해 충돌한다.
 *              (2) idle 갭은 ESC 의 프레임 경계 리셋 마진 — 벤치 검증은
 *                  404µs(2kHz)·154µs(4kHz 예정)에서만 됨. 수십 µs 미만은 미실측.
 * init_pilib() 이후 호출. 반환 0 / -1. 마지막에 value 0 프레임 1회 방출.
 */
int  dshot_init(const int *gpios, int count, DshotSpeed speed, int frame_hz);

/* value 0(MOTOR_STOP) 프레임으로 전환하고 DMA/PWM 정지 후 정리. NULL-안전. */
void dshot_exit(void);

/*
 * dshot_send — 새 프레임 CB 체인을 유휴 버퍼(트리플 버퍼)에 빌드하고, 구동
 * 중인 체인의 idle CB next_cb 만 갈아끼운다(무정지 스플라이스, pwm.c 방식).
 * DMA/PWM 을 멈추지 않아 syscall 0회·수 µs — OOB 루프에서 매 사이클 호출 가능.
 *   values[] : 모터별 DShot 값(0-2047), init 때의 gpios[] 순서.
 * 새 값은 진행 중 프레임이 끝나는 경계부터 반영(최대 ~2 프레임 = 1ms 지연).
 * DMA 가 [프레임 96µs][idle] 를 자율 반복하므로, 값이 안 바뀌면 재호출 불필요
 * (호출자가 값 갱신 시에만 부르면 됨). 반환 0 / -1.
 */
int  dshot_send(const uint16_t *values);

/* PWM/DMA/GPIO 레지스터 실측 덤프 — 신호 진단. */
void dshot_dump(void);

#endif /* DSHOT_H */
