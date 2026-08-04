# pwm

`pwm` 은 DMA→GPIO 방식으로 ESC 신호를 만드는 라이브러리다. PWM 블록을 1MHz
페이서로 쓰고 DMA CB 체인이 GPSET0/GPCLR0 에 직접 써서 파형을 생성한다.
Analog(Standard PWM 50/100/200/400Hz, OneShot125/42)와 Digital(DShot150/300)
두 백엔드를 `esc_proto_*` 하나의 per-motor API 로 감싸며, 프로토콜 id 가
백엔드를 고른다.

구성 파일은 저수준 `pwm.c/h`(파형 생성), `dshot.c/h`(DShot 백엔드),
상위 `esc_protocols.c/h`(권장 진입점), 유틸리티 `esc_cal.c` 와 `motor_test.c` 다.

## Installation

1. 빌드:
 ```bash
 make
 ```

2. DMA 로 파형을 실어 보내므로 [`dma-buffer`](../dma-buffer/) 모듈이 먼저
 로드돼 있어야 한다. `esc_proto_init()` 이 내부적으로
 `init_pilib(PIBASE_INIT_DMABUF)` 를 호출한다:
 ```bash
 sudo insmod ../dma-buffer/dma_buffer.ko
 ```

## How to use

1. 초기화 — 프로토콜과 모터 GPIO 를 지정한다. 반환 시점에 모든 출력이
 `min_us` 로 무장돼 있다:
 ```c
 #include <stdio.h>
 #include "esc_protocols.h"

 int gpios[] = { 12, 13, 18, 19 };
 EscProtoCtx *esc = esc_proto_init(ESC_PROTO_ONESHOT125, gpios, 4);
 if (!esc) {
    perror("esc_proto_init error");
 }
 ```

2. 값 설정 — 변경은 버퍼링되고 `apply()` 에서 한 번에 하드웨어로 나간다:
 ```c
 esc_proto_set(esc, 12, 180);     // 모터 1개
 esc_proto_set_all(esc, 200);     // 전체
 esc_proto_apply(esc);            // 하드웨어 반영 (DMA 파형 재시작)
 ```

3. 정지와 해제 — `stop()` 은 하드웨어를 유지하고, 완전 종료는 `deinit()` 이다:
 ```c
 esc_proto_stop(esc);             // 모터만 정지
 esc_proto_deinit(esc);           // 정지 + 하드웨어 해제
 ```

값 단위는 백엔드마다 다르다. Analog 은 µs 펄스폭이고, Digital 은 raw DShot
throttle(0=stop, 1-47=특수커맨드, 48-2047=throttle)이다. 호출자 UI 는
`esc_proto_is_digital()` 로 분기하면 된다. 조회용으로 `esc_proto_min_us` /
`max_us` / `motor_count` / `current_us` / `name` / `dump` 가 있다.

`pwm.h` 와 `dshot.h` 의 저수준 API 는 `esc_protocols` 내부 구현이라 직접 쓸
일은 거의 없다.

## Tools — esc_cal / motor_test
```
sudo ./esc_cal      # ESC 스로틀 범위 캘리브레이션 (1-8채널 동시)
sudo ./motor_test   # 모터별 인터랙티브 출력 테스트 (Analog + DShot 겸용)
```

`esc_cal` 은 ESC 전원을 끈 상태로 시작해 MAX→MIN 순서로 스로틀 범위를
잡아준다. `motor_test` 는 캘리브레이션 후 응답 확인용이다.

## Notes

- root 권한이 필요하다 (`/dev/mem`, `/dev/dma_buffer` 접근).
- `EscProtoCtx` 는 동시에 하나만 활성화할 수 있다 — pilib/pwm 전역 상태를
  공유하기 때문이다.
- DMA 채널 5 는 PWM 페이싱 전용이다. SPI 등 다른 용도로 재배정하면 파형이
  깨진다.
- DShot 은 bank0 GPIO 1-27 만 지원한다.
- DShot300 은 1µs 페이서 해상도 한계로 간헐적 지터가 있다. 정밀 제어가
  필요하면 DShot150 을 쓸 것.
