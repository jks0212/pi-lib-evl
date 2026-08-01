# pwm

> DMA→GPIO 방식 ESC 신호 생성 — Analog(PWM/OneShot)와 Digital(DShot)
> 백엔드를 하나의 per-motor API 로 제공.

Pi4 에서 SMI 가 불안정한 것과 달리 DMA→GPIO 방식은 안정적으로 검증됐다.

## 파일

| 파일 | 역할 |
|---|---|
| `pwm.c/h` | 저수준 PWM — PWM 블록을 페이서로 쓰고 DMA CB 체인으로 GPIO를 토글 |
| `dshot.c/h` | DShot150(검증·권장) / DShot300(⚠실험 전용 — 간헐 지터, dshot.h 참조) |
| `esc_protocols.c/h` | 위 두 백엔드를 통일된 per-motor API로 감싼 상위 계층 — **보통 이걸 쓰면 됨** |
| `esc_cal.c` | ESC 스로틀 캘리브레이션 유틸리티 |
| `motor_test.c` | 모터별 인터랙티브 출력 테스트 (Analog + DShot 겸용) |

## 사용법 — esc_protocols (권장)

```c
#include "esc_protocols.h"

int gpios[] = { 12, 13, 18, 19 };
EscProtoCtx *esc = esc_proto_init(ESC_PROTO_ONESHOT125, gpios, 4);
if (!esc) { /* error */ }

esc_proto_arm(esc);              // esc_proto_init 이 이미 min throttle 로 arm 해둠

esc_proto_set(esc, 12, 180);     // 모터 1개
esc_proto_set_all(esc, 200);     // 전체
esc_proto_apply(esc);            // 실제 하드웨어에 반영

esc_proto_deinit(esc);           // 모터 정지 + 하드웨어 해제
```

프로토콜 종류(`EscProto`): `ESC_PROTO_PWM50/100/200/400`, `ESC_PROTO_ONESHOT125/42`
(analog, 값 단위 µs pulse width) / DShot 계열(digital, 값 단위 raw throttle
0=stop, 1-47=특수커맨드, 48-2047=throttle — `esc_proto_is_digital()` 로 UI 분기).

기타 API: `esc_proto_min_us` / `max_us` / `motor_count` / `current_us` /
`name` / `dump`.

저수준 API(`pwm.h`: `init_pwm_module`/`set_pwm_gpio`/`set_pwm_frequency`/
`set_pwm_range`/`set_pwm_value`/`apply_pwm`, `dshot.h`:
`dshot_init`/`dshot_send`/`dshot_exit`/`dshot_dump`)는 esc_protocols 내부
구현이라 직접 쓸 일은 거의 없음.

## 주의

- root 권한 필요 (`/dev/mem`, `/dev/dma_buffer` 접근)
- 동시에 `EscProtoCtx` 하나만 활성화 가능 (pilib/pwm 상태 공유)
- **[`dma-buffer`](../dma-buffer/) 커널 모듈이 먼저 로드돼 있어야 함** — `pibase_init()` 이
  내부적으로 `/dev/dma_buffer` 를 열기 때문
- DMA 채널 5번은 PWM 페이싱 전용 — SPI 등 다른 용도로 재배정 금지

## 빌드

```
make              # esc_cal, motor_test 빌드
sudo ./esc_cal      # ESC 캘리브레이션
sudo ./motor_test   # 모터 출력 테스트
```
