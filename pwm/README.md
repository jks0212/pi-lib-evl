# pwm

`pwm` 은 DMA→GPIO 방식으로 GPIO 파형을 만드는 라이브러리다. PWM 블록을 1MHz
페이서로 쓰고 DMA CB 체인이 GPSET0/GPCLR0 에 직접 써서 파형을 생성하므로,
VideoCore mailbox 를 거치지 않아 EVL 패치 커널에서도 안정적으로 동작한다.

두 계층으로 나뉜다. 저수준 `pwm.c/h` 는 GPIO 별로 주파수와 듀티를 지정하는
범용 PWM 이고, 상위 `esc_protocols.c/h` 는 그 위에 ESC 신호 규격(Analog
PWM/OneShot, Digital DShot)을 얹은 per-motor API 다. LED·서보·범용 파형이면
전자를, 모터 ESC 를 구동하려면 후자를 쓴다.

구성 파일은 `pwm.c/h`(파형 생성), `dshot.c/h`(DShot 백엔드),
`esc_protocols.c/h`(ESC 계층), 유틸리티 `esc_cal.c` 와 `motor_test.c` 다.

## Features

- 1 µs 분해능, GPIO 당 최대 1 MHz
- GPIO 마다 다른 주파수를 동시에 구동 가능 (GPIO 1-31, 최대 31채널)
- 듀티 분해능(range)은 1-10000 임의 지정

## Installation

1. 빌드:
 ```bash
 make
 ```

2. DMA 로 파형을 실어 보내므로 [`dma-buffer`](../dma-buffer/) 모듈이 먼저
 로드돼 있어야 한다:
 ```bash
 sudo insmod ../dma-buffer/dma_buffer.ko
 ```

## How to use — pwm

1. 초기화 — DMA 버퍼가 필요하므로 `PIBASE_INIT_DMABUF` 로 pibase 를 올린다:
 ```c
 #include "pibase.h"
 #include "pwm.h"

 init_pilib(PIBASE_INIT_DMABUF);
 init_pwm_module();
 ```

2. 핀 등록과 파형 설정 — 주파수는 Hz, range 는 듀티의 분모다:
 ```c
 int pin1 = 21, pin2 = 20;

 set_pwm_gpio(pin1);              set_pwm_gpio(pin2);
 set_pwm_frequency(pin1, 2);      set_pwm_frequency(pin2, 10);
 set_pwm_range(pin1, 100);        set_pwm_range(pin2, 100);
 ```

3. 듀티 지정과 반영 — 값은 range 에 대한 분자이며(`50/100` = 50%),
 `apply_pwm()` 이 호출돼야 실제 파형이 바뀐다:
 ```c
 set_pwm_value(pin1, 10);         // 10%
 apply_pwm();

 set_pwm_value(pin1, 50);         // 50%
 set_pwm_value(pin2, 50);
 apply_pwm();
 ```

4. 정리 — `exit_pwm_module()` 의 인자는 DMA 리셋 *뒤* 대기 시간이라 그동안
 핀이 얼어붙은 레벨로 유지된다. 안전하게 끄려면 all-low 파형을 먼저 흘려
 핀을 내린 다음 `0` 으로 부른다:
 ```c
 set_pwm_value(pin1, 0);          // 전 채널 듀티 0
 set_pwm_value(pin2, 0);
 apply_pwm();
 usleep(50 * 1000);               // all-low 파형이 핀을 내릴 시간

 exit_pwm_module(0);
 exit_pilib();
 ```

**주파수는 1,000,000 의 약수여야 한다.** 페이서가 1MHz 라 주기를 µs 정수로
쪼갤 수 있어야 하기 때문이다 (1/2/4/5/8/10/…/500000/1000000 Hz). 약수가
아니면 `set_pwm_frequency()` 가 -1 을 반환한다.

## How to use — esc_protocols

ESC 를 구동할 때는 이쪽을 쓴다. `esc_proto_init()` 이 `init_pilib()` 과
`init_pwm_module()` 을 내부에서 호출하므로 위의 초기화는 필요 없다.

1. 초기화 — 프로토콜과 모터 GPIO 를 지정한다. 반환 직후 출력은 Analog 이면
 `min_us`(무장 idle), Digital 이면 `0`(MOTOR_STOP)이다:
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

값 단위는 백엔드마다 다르다. Analog(PWM 50/100/200/400Hz, OneShot125/42)은
µs 펄스폭이고, Digital(DShot150/300)은 raw DShot throttle(0=stop,
1-47=특수커맨드, 48-2047=throttle)이다. 호출자 UI 는
`esc_proto_is_digital()` 로 분기하면 된다. 조회용으로 `esc_proto_min_us` /
`max_us` / `motor_count` / `current_us` / `name` / `dump` 가 있다.

## Tools — esc_cal / motor_test
```
sudo ./esc_cal      # ESC 스로틀 범위 캘리브레이션 (1-8채널 동시)
sudo ./motor_test   # 모터별 인터랙티브 출력 테스트 (Analog + DShot 겸용)
```

`esc_cal` 은 ESC 전원을 끈 상태로 시작해 MAX→MIN 순서로 스로틀 범위를
잡아준다. `motor_test` 는 캘리브레이션 후 응답 확인용이다.

## Notes

- root 권한이 필요하다 (`/dev/mem`, `/dev/dma_buffer` 접근).
- **GPIO 상한이 31 인 이유**: 파형이 `GPSET0`/`GPCLR0` 로만 나가는데 이 두
  레지스터가 bank0(GPIO 0-31)만 덮기 때문이다. Analog·DShot 모두 같은 제약을
  받는다. 참고로 40핀 헤더에는 GPIO 27 까지만 노출되므로 일반 Model B 에서
  실제로 쓸 수 있는 것은 1-27 이고, 28-31 은 Compute Module 처럼 해당 핀이
  나오는 보드에서만 의미가 있다.
- 주파수가 서로 다르면 최대 약 1µs 의 지터가 생길 수 있다. 모든 채널의
  주파수가 같을 때 버퍼 사용량이 가장 적고 지터도 최소가 된다. 다른 값을
  써야 한다면 배수 관계가 가까울수록 유리하다 (1Hz+5Hz 나 500Hz+1kHz 가
  1Hz+1kHz 보다 버퍼를 덜 쓴다).
- DMA 채널 5 는 PWM 페이싱 전용이다. SPI 등 다른 용도로 재배정하면 파형이
  깨진다.
- `pwm` 과 `esc_protocols` 는 같은 PWM 블록과 DMA 채널을 공유하므로 동시에
  쓸 수 없다. `EscProtoCtx` 도 동시에 하나만 활성화할 수 있다.
- DShot300 은 1µs 페이서 해상도 한계로 간헐적 지터가 있다. 정밀 제어가
  필요하면 DShot150 을 쓸 것.
