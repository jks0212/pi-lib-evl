# i2c

> BSC1 레지스터를 직접 제어하는 베어메탈 I2C 마스터 — syscall 없이 동작해
> 실시간 루프에서 직접 호출 가능.

BSC1 베어메탈 I2C 마스터 (GPIO2=SDA1, GPIO3=SCL1, ALT0). 커널 `i2c-dev`(ioctl)
경로를 쓰지 않고 BSC1 레지스터를 직접 mmap 해 폴링 방식으로 제어한다.
저속(~1kHz 폴링) 센서용 — 예: ToF.

## 설계 목표 — OOB-safe

이 모듈은 실시간(OOB) 루프에서 직접 호출되는 걸 전제로 설계됐다:

- `write`/`read`/`read_regs`/`bus_recover` 는 **syscall 0회** — 레지스터 폴링 +
  `clock_gettime(CLOCK_MONOTONIC)` (aarch64 vDSO 순수 메모리 읽기)만 사용
- 모든 폴링 루프에 상한 데드라인 있음 — 슬레이브가 SCL 을 무기한 잡아도
  (클럭 스트레칭/버스 행) 유한 시간 내 에러 반환 보장
- `init`/`exit`/`dump` 만 in-band 전용 (mmap/sysfs/printf 사용)

**이중 타임아웃**:
1. HW — CLKT 레지스터, 슬레이브가 SCL 을 too-long 잡으면 컨트롤러가 자체 중단
   (기본 64 사이클 @400kHz = 160µs, `i2c1_set_stretch_timeout()` 로 조정)
2. SW — 트랜잭션 전체 벽시계 데드라인. CLKT 로 못 잡는 고장(SDA 행, 컨트롤러
   상태 꼬임)까지 덮는 최종 안전망

## API

```c
#include "i2c1.h"

i2c1_init(scl_hz, core_hz);          // core_hz: Pi4 VPU=500MHz

i2c1_write(addr, buf, len);
i2c1_read(addr, buf, len);
i2c1_write_reg(addr, reg, val);
i2c1_read_reg(addr, reg);
i2c1_read_regs(addr, reg, buf, len);

// 타임아웃/NACK 후 버스가 물리적으로 stuck 일 수 있음(슬레이브가 SDA 를 잡은
// 채 멈춤) — SCL 9펄스 + STOP (GPIO 비트뱅, OOB-safe) 으로 해제 시도.
// 재시도 여부는 호출자 몫.
i2c1_bus_recover();

i2c1_set_stretch_timeout(scl_cycles);
i2c1_dump();
i2c1_exit();
```

## 주의

**하드웨어 I2C, 비트뱅 아님**: 메인 전송 경로(`write`/`read`/`read_reg`
/`read_regs`)는 BSC1 하드웨어 컨트롤러 레지스터(FIFO/제어/상태, 클럭
스트레칭 타임아웃까지 HW 지원)를 직접 조작한다. 진짜 GPIO 비트뱅은
`i2c1_bus_recover()` 하나뿐(SCL 강제 펄스 + STOP). DMA 버퍼는 쓰지 않지만,
`pibase_init()` 이 무조건 `/dev/dma_buffer` 를 열므로
[`dma-buffer`](../dma-buffer/) 모듈은 로드돼 있어야 한다.

## 빌드

독립 실행 예제 없음 — 라이브러리 소스만 제공한다. 소비 측이 `i2c1.c` 를
`pibase.c` 와 함께 자체 빌드에 직접 포함시킨다.
