# spi

`spi` 에는 용도가 다른 두 드라이버가 들어 있다. `spi0` 은 하드웨어 SPI0 을
DMA 로 구동하는 고속 단일 디바이스용이고, `spi1` 은 AUX SPI1(GPIO16~21)을
쓰는 다중 디바이스용이다. 하드웨어 블록도 파일도 완전히 분리돼 있어 서로
영향을 주지 않는다.

둘 다 클럭/데이터는 하드웨어 페리페럴이 시프트한다. `spi1` 에서 소프트웨어가
직접 만드는 신호는 CS(칩셀렉트)뿐인데, 네이티브 CS 의 3개 제한을 벗어나고
알려진 타이밍 이슈를 피하기 위한 선택이다 (Linux 메인라인 드라이버도 동일).

## Installation

1. 독립 실행 예제가 없다. 소비 측이 `spi0.c` / `spi1.c` 를 `pibase.c` 와 함께
 자체 빌드에 포함시킨다:
 ```bash
 gcc -O2 -Wall -I.. -c spi0.c spi1.c
 ```

2. `spi0` 은 DMA 버퍼에 CB 와 페이로드를 배치하므로
 [`dma-buffer`](../dma-buffer/) 모듈이 필요하다. `spi1` 은 쓰지 않아 없어도
 된다:
 ```bash
 sudo insmod ../dma-buffer/dma_buffer.ko
 ```

## How to use — spi0

1. 초기화 — DMA 버퍼가 필요하므로 `PIBASE_INIT_DMABUF` 로 pibase 를 올린다.
 DMA 채널 5 는 pwm 전용이므로 넘기면 안 된다:
 ```c
 #include "pibase.h"
 #include "spi0.h"

 init_pilib(PIBASE_INIT_DMABUF);
 init_spi_module(clk_div, SPI_DEFAULT_DMA_CH_TX, SPI_DEFAULT_DMA_CH_RX);
 ```

2. 폴링 전송 — 디바이스 초기화처럼 저속 레지스터 접근에 쓴다. `rx` 가 NULL
 이면 수신을 버린다:
 ```c
 spi_poll_xfer(tx, rx, len);
 ```

3. DMA 전송 — 블로킹 방식은 내부에서 `usleep()` 을 쓰므로 OOB 에서 안전하지
 않다:
 ```c
 spi_dma_xfer(tx, rx, n);         // n 은 1 ~ SPI_MAX_XFER
 ```

4. OOB 안전 논블로킹 — `start` 로 걸어두고 나중에 `collect` 로 거둔다.
 `collect` 는 0(완료) / -1(DMA 에러) / -2(진행 중)를 반환한다:
 ```c
 spi_dma_start(tx, n);
 /* ... 다른 작업 ... */
 if (spi_dma_collect(rx, n) == 0) {
    /* rx 유효 */
 }
 ```

5. 정리:
 ```c
 exit_spi_module();
 ```

`spi_set_clkdiv()` 로 전송 사이에 클럭을 바꿀 수 있다. config 레지스터 접근과
대량 데이터 읽기의 클럭 한계가 다른 디바이스에서 유용하다.

## How to use — spi1

1. 초기화 — DMA 버퍼가 필요 없어 `PIBASE_INIT_NONE` 으로 충분하다. AUXENB 를
 켜고 GPIO19/20/21 을 ALT4 로 전환하며, CS 핀은 여기서 건드리지 않는다:
 ```c
 #include "pibase.h"
 #include "spi1.h"

 init_pilib(PIBASE_INIT_NONE);
 spi1_init(aux_clk_hz);
 ```

2. 디바이스 등록 — CS 핀과 모드/속도를 지정하면 slot 번호를 돌려준다.
 `cpol` 은 false 가 mode0, true 가 mode3 다:
 ```c
 int slot = spi1_add_device(&(Spi1DevCfg){
    .cs_gpio = 18, .cpol = false, .speed_hz = 8000000 });
 ```

3. 전송 — CS low → 전송 → CS high 가 한 번에 처리된다:
 ```c
 spi1_transfer(slot, tx, rx, len);
 ```

4. 분할 전송 — 주소 바이트 뒤에 지연을 넣고 같은 CS 구간에서 데이터를 읽어야
 하는 장치용이다. begin/end 사이에는 같은 slot 만 전송할 수 있다:
 ```c
 spi1_begin(slot);
 spi1_transfer_selected(slot, tx, rx, len);
 spi1_end(slot);
 ```

5. 정리:
 ```c
 spi1_exit();
 ```

## Notes

- root 권한이 필요하다 (`/dev/mem` 접근, `spi0` 은 `/dev/dma_buffer` 도).
- **`spi1` 은 [`dma-buffer`](../dma-buffer/) 커널 모듈 없이 동작한다.**
  `init_pilib(PIBASE_INIT_NONE)` 이면 `/dev/dma_buffer` 를 열지 않는다.
- `spi0` 의 DMA 전송은 RX 채널을 TX 보다 먼저 시작한다. 순서를 바꾸면 첫
  바이트를 잃는다.
- **이름 함정**: Broadcom 레지스터 문서와 Linux 드라이버는 `spi1` 이 쓰는
  채널을 내부적으로 "AUX_SPI0" 라고 부른다. 라즈베리파이 GPIO ALT 표에서
  "SPI1" 이라 부르는 바로 그 채널이며, 이 드라이버는 Pi 쪽 이름을 따른다.
  AUX 블록의 세 번째 채널(Broadcom "AUX_SPI1" = Pi "SPI2")은 40핀 헤더에
  나오지 않아 다루지 않는다.
- `spi1` 의 CS 핀은 ALT4 가 아니라 plain GPIO 출력으로 둔다. ALT4 로 바뀌는
  것은 SCK/MOSI/MISO 세 핀뿐이다.
- `spi1` 은 mode0 과 mode3 만 깔끔하게 지원한다.
