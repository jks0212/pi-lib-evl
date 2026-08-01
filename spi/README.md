# spi

> 용도가 다른 두 SPI 드라이버 — SPI0 는 DMA 기반 고속 단일 디바이스,
> AUX SPI1 은 GPIO 칩셀렉트로 여러 디바이스를 붙이는 범용 채널.

둘은 하드웨어 블록도, 파일도 완전히 분리돼 있어 서로 영향을 주지 않는다.

## spi0 — 하드웨어 SPI0 (단일 고속 디바이스, DMA)

MPU9250 계열 IMU 전용 고속 단일 디바이스. Polling 방식과 DMA 방식 둘 다 제공.

```c
#include "spi0.h"

init_spi_module(clk_div, dma_ch_tx, dma_ch_rx);

// 폴링 방식 (블로킹, 단순)
spi_poll_xfer(tx, rx, len);

// DMA 방식 (블로킹, 전체 완료까지 대기)
spi_dma_xfer(tx, rx, n);

// DMA 비동기 분리 (시작 후 다른 작업, 나중에 수거)
spi_dma_start(tx, n);
/* ... */
spi_dma_collect(rx, n);

exit_spi_module();
```

`spi_dma_start_ex(tx, n, reset_channels)` 는 DMA 채널 리셋 여부를 제어하는
확장판. `spi_set_clkdiv()` 로 런타임 클럭 분주 변경 가능.

**DMA 버퍼 사용**: `pibase_get_spi_buf()` 로 얻은 영역에 TX/RX CB·데이터를
배치 — [`dma-buffer`](../dma-buffer/) 모듈이 로드돼 있어야 동작한다.

## spi1 — AUX SPI1 (다중 디바이스, GPIO16~21)

⚠ **이름 함정**: Broadcom 레지스터 문서/리눅스 드라이버는 이 채널을 내부적으로
"AUX_SPI0"라 부르지만, 라즈베리파이 GPIO ALT표 기준 이름은 "SPI1"이다. 이
드라이버는 Pi 쪽 이름을 따른다.

칩셀렉트는 하드웨어 CS 대신 **순수 GPIO 소프트웨어 제어**를 쓴다(Linux
메인라인 드라이버도 동일 선택 — 알려진 타이밍/신뢰성 이슈 회피). SCK/MOSI/MISO
3핀만 ALT4(SPI1 하드웨어)로 전환하고, CS 핀들은 plain GPIO 로 유지.

```c
#include "spi1.h"

spi1_init(aux_clk_hz);
int slot = spi1_add_device(&cfg);      // Spi1DevCfg — CS 핀 등 디바이스별 설정

spi1_transfer(slot, tx, rx, len);      // 단발 전송 (CS low→전송→CS high)

// 분할 전송 — begin~end 사이 CS 를 low 로 유지.
// 주소 바이트 뒤 지연을 넣고 같은 CS 구간에서 데이터를 읽는 장치용(예: PMW3901).
spi1_begin(slot);
spi1_transfer_selected(slot, tx, rx, len);
spi1_end(slot);

spi1_exit();
```

현재 사용처: nRF24 (GPIO18=CE0/CSN, GPIO19/20/21=MISO/MOSI/SCLK 를 ALT4 로 전환,
배선 변경 없음). GPIO16(CE2)은 미사용 — 두 번째 디바이스 CS 로 배정 가능.

**하드웨어 SPI, 비트뱅 아님**: 클럭/데이터(SCK/MOSI/MISO)는 AUX SPI1
하드웨어 레지스터(CNTL0/CNTL1/IO)가 직접 시프트한다 — 소프트웨어가 만드는
건 CS(칩셀렉트) 토글뿐이다. `pibase` 는 CS 핀 GPIO 출력과 ALT4 핀먹스
설정에만 쓰이고, DMA 버퍼 영역은 건드리지 않는다. 다만 `pibase_init()`
자체가 무조건 `/dev/dma_buffer` 를 열므로, [`dma-buffer`](../dma-buffer/)
모듈은 여전히 로드돼 있어야 한다.

## 빌드

독립 실행 예제 없음 — 라이브러리 소스만 제공한다. 소비 측 애플리케이션이
`spi0.c`/`spi1.c` 를 `pibase.c` 와 함께 자체 빌드에 직접 포함시킨다.
