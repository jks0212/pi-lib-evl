# pi-lib-evl

Raspberry Pi 에서 커널 드라이버를 우회해 하드웨어를 직접 제어함으로써 실시간 제어를 지원하는 I/O 라이브러리 모음입니다. 
특히 EVL 패치된 Raspberry Pi 에서는 oob-safe 를 보장하며 일반 Raspberry Pi 에서도 사용 가능합니다.

| 모듈 | 설명 |
|---|---|
| [`pwm`](pwm/) | DMA→GPIO 방식으로 PWM 펄스 또는 ESC 신호(PWM/OneShot/DShot)를 생성하는 모터 출력 라이브러리 |
| [`spi`](spi/) | 고속 단일 디바이스용 SPI0(DMA)와 다중 디바이스용 SPI1, 두 개의 독립 SPI 드라이버 |
| [`i2c`](i2c/) | 실시간 루프에서 호출 가능한 커널 우회 BSC1 하드웨어 I2C 마스터 |
| [`dma-buffer`](dma-buffer/) | 1MB uncached DMA 버퍼를 `/dev/dma_buffer` 로 노출하는 커널 모듈로 PWM/SPI0 지원 전용 |

## 의존 관계

`SPI0` 와 `PWM` 을 사용하기 위해서 반드시 `dma-buffer` 모듈을 커널에 먼저 올려야합니다. 자세한 내용과 사용 방법은 [`dma-buffer`](dma-buffer/) 를 참조하십시오. `SPI1`, `I2C` 는 의존에 관계없이 사용 가능합니다.

이 구분은 공통 초기화 함수 `init_pilib(flags)` 의 인자로 정해집니다.

| flags | 매핑 대상 | 대상 모듈 |
|---|---|---|
| `PIBASE_INIT_NONE` | GPIO/DMA 레지스터만 | `SPI1`, `I2C` — `/dev/dma_buffer` 를 열지 않습니다 |
| `PIBASE_INIT_DMABUF` | 위 + DMA 버퍼 | `PWM`, `SPI0` |

`PIBASE_INIT_NONE` 으로 초기화한 뒤에 `PIBASE_INIT_DMABUF` 를 다시 요청하면 그 시점에 DMA 버퍼가 추가로 매핑됩니다. DMA 버퍼 없이 `PWM`/`SPI0` 을 초기화하면 조용히 오동작하지 않고 에러 메시지와 함께 실패합니다.
