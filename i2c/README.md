# i2c

`i2c1` 은 BSC1 레지스터를 직접 mmap 해 제어하는 베어메탈 I2C 마스터다
(GPIO2=SDA1, GPIO3=SCL1, ALT0). 커널 `i2c-dev`(ioctl) 경로를 쓰지 않고
폴링으로 동작하며, SCL 은 Standard(100kHz)부터 Fast mode Plus(1MHz)까지
지원한다.

전송 경로가 syscall 을 전혀 쓰지 않도록 설계돼 있어 실시간(OOB) 루프에서
직접 호출할 수 있다. `write`/`read`/`read_regs`/`bus_recover` 는 레지스터
폴링과 `clock_gettime(CLOCK_MONOTONIC)`(aarch64 vDSO 순수 메모리 읽기)만
사용하고, `init`/`exit`/`dump` 만 in-band 전용이다.

## How to use

1. 초기화 — pibase 는 레지스터 맵만 있으면 되므로 `PIBASE_INIT_NONE` 으로
 충분하다. `core_hz` 에 0 을 넘기면 VPU 클럭을 자동 감지한다:
 ```c
 #include "pibase.h"
 #include "i2c1.h"

 init_pilib(PIBASE_INIT_NONE);

 int ret = i2c1_init(400000, 0);
 if (ret < 0) {
    perror("i2c1_init error");
 }
 ```

2. 전송 — 주소는 7비트다. 반환값은 `I2C1_OK`(0) 또는 음수 에러코드다:
 ```c
 i2c1_write(addr, buf, len);
 i2c1_read(addr, buf, len);

 i2c1_write_reg(addr, reg, val);
 i2c1_read_reg(addr, reg);
 i2c1_read_regs(addr, reg, buf, len);
 ```

3. 버스 복구 — 타임아웃/NACK 후 슬레이브가 SDA 를 잡은 채 멈출 수 있다.
 SCL 9펄스 + STOP 으로 해제를 시도하며, 재시도 여부는 호출자 몫이다:
 ```c
 if (i2c1_read_reg(addr, reg) < 0) {
    i2c1_bus_recover();
 }
 ```

4. 정리:
 ```c
 i2c1_exit();
 ```

`i2c1_set_stretch_timeout(scl_cycles)` 로 HW 스트레칭 상한을 조정하고,
`i2c1_dump()` 로 레지스터 상태를 확인할 수 있다.

## Notes

- **[`dma-buffer`](../dma-buffer/) 커널 모듈이 필요 없다.** i2c1 은 DMA 버퍼를
  쓰지 않으므로 `init_pilib(PIBASE_INIT_NONE)` 으로 초기화하면 `/dev/dma_buffer`
  를 열지 않는다.
- **전송 API 는 모두 블로킹이다.** 트랜잭션이 끝날 때까지 레지스터를
  busy-poll 하므로 그 시간만큼 호출 스레드를 점유한다. `spi0` 의
  `spi_dma_start`/`spi_dma_collect` 같은 비동기 분리 쌍은 없다. 주기적
  루프에 넣기 전에 아래로 점유율을 가늠할 것.

  레지스터 읽기 N바이트의 버스 시간은 대략 `(N+3) × 9비트 ÷ SCL` 이다
  (START/RS/STOP 로 몇 µs 더 붙는다). 6바이트 읽기 기준:

  | SCL | 버스 시간 | 1kHz 루프 | 4kHz 루프 | 8kHz 루프 |
  |---|---|---|---|---|
  | 100 kHz | 약 0.84 ms | 84% | 초과 | 초과 |
  | 400 kHz | 약 0.21 ms | 21% | 84% | 초과 |
  | 1 MHz | 약 0.08 ms | 8% | 34% | 67% |

  이 값은 **하한**이다. 슬레이브가 클럭 스트레칭을 하면 그만큼 늘어난다.
  CPU 성능과는 무관하다 — 버스 클럭에 묶인 시간이다.

- **SCL 을 올리면 스트레칭 허용치가 함께 줄어든다.** `CLKT` 기본값 64 는
  시간이 아니라 SCL 사이클 단위라, 실제 허용 시간은 100kHz 에서 639µs,
  400kHz 에서 159µs, 1MHz 에서 63µs 다. 느린 슬레이브를 고속으로 물릴 때는
  `i2c1_set_stretch_timeout()` 으로 올려야 할 수 있다.

- **하드웨어 I2C 이고 비트뱅이 아니다.** 메인 전송 경로는 BSC1 컨트롤러
  레지스터(FIFO/제어/상태)를 직접 조작한다. 실제 GPIO 비트뱅은
  `i2c1_bus_recover()` 하나뿐이다.
- 타임아웃이 이중으로 걸려 있다. HW 는 CLKT 레지스터가 슬레이브의 과도한
  클럭 스트레칭을 끊고(기본 64사이클 @400kHz = 160µs), SW 는 트랜잭션 전체에
  벽시계 데드라인을 둬 CLKT 가 못 잡는 고장까지 덮는다. 어느 경우든 유한
  시간 내 에러 반환이 보장된다.
- SCL 은 감지한 core 클럭에서 CDIV 를 역산하므로 보드 모델이 달라도 요청한
  값으로 수렴한다. 다만 core 클럭은 init 때 한 번만 읽으므로, 이후 governor
  가 VPU 를 스케일하면 SCL 이 그만큼 떨어진다. 고정이 필요하면 `config.txt`
  의 `core_freq` 를 박거나 `i2c1_init` 의 `core_hz` 인자로 명시한다.
- BCM283x/2711 BSC 에는 클럭 스트레칭 처리 실리콘 버그가 있다. 스트레칭
  없는 센서를 쓰는 것이 최선이고, 필요하면 SCL 을 낮춰 회피한다.
- 커널 `i2c-bcm2835` 가 BSC1 을 잡고 있으면 init 이 sysfs unbind 로 회수하고
  exit 이 rebind 로 돌려놓는다 (root 필요).
