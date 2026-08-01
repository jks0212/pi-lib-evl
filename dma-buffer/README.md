# dma-buffer

> 물리 주소가 고정된 1MB uncached 버퍼를 유저스페이스에 mmap 시켜주는 커널
> 모듈 — 하드웨어 DMA 디스크립터 구성의 전제 조건.

`/dev/dma_buffer` 를 제공하는 커널 모듈. 1MB uncached(coherent) DMA 버퍼를
부팅 시 한 번 할당해 캐릭터 디바이스로 노출한다.

원래 별도 리포([`pi-dma-buffer`](https://github.com/jks0212/pi-dma-buffer))
였던 걸 소스 변경 없이 이리로 들여왔다.

## 왜 필요한가

`pibase_init()`(../pibase.c)이 초기화 중 **무조건** 이 디바이스를 열고 mmap
한다. 실제로 버퍼 내용을 읽고 쓰는 건 [`pwm`](../pwm/)(`dshot.c`,
`pibase_get_pwm_buf()`)과 [`spi`](../spi/) 의 `spi0.c`
(`pibase_get_spi_buf()`) 뿐이지만, `spi1`/`i2c1` 만 쓰는 프로그램이라도
`pibase_init()` 자체가 실패하지 않으려면 이 모듈이 먼저 로드돼 있어야 한다.

## 빌드 & 설치

```
make                      # dma_buffer.ko + read_dma_buffer 진단툴
sudo insmod dma_buffer.ko # /dev/dma_buffer 생성
```

커널 헤더(`KDIR = /lib/modules/$(uname -r)/build`)가 설치돼 있어야 한다.

## 부팅 시 자동 로드

`modprobe dma_buffer` 를 다른 서비스보다 먼저 실행하는 systemd 유닛을 둔다.
예시 systemd 유닛(`/etc/systemd/system/dma-buffer.service`):

```ini
[Unit]
Description=Load dma_buffer module and wait for /dev/dma_buffer
DefaultDependencies=no
After=systemd-modules-load.service
Before=your-app.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/modprobe dma_buffer
ExecStart=/bin/sh -c 'for i in $(seq 1 50); do [ -e "/dev/dma_buffer" ] && exit 0; sleep 0.1; done; exit 1'

[Install]
WantedBy=multi-user.target
```

## 진단 — read_dma_buffer

```
./read_dma_buffer                 # 버퍼 앞 256바이트 hexdump
./read_dma_buffer -w 0x1000 64    # 오프셋 0x1000 에 테스트 패턴 쓰고 64바이트 dump
./read_dma_buffer -h              # 사용법
```

물리 주소도 출력한다 — 하드웨어 DMA 디스크립터(CB) 구성 시 필요.

## 커널 API

- 디바이스: `/dev/dma_buffer` (문자 디바이스, `open/mmap/ioctl`)
- 버퍼 크기: `BUFFER_SIZE = PAGE_SIZE * 256` (1MB) — 코드에서 직접 바꿔야 함
- `ioctl(fd, DMA_BUF_IOCTL_GET_PHYS_ADDR, &phys_addr)` — `_IOR(0xF0, 1, uint32_t)`,
  mmap 한 가상 주소에 대응하는 물리 주소를 얻음

## License

Unlicense (퍼블릭 도메인) — [LICENSE](LICENSE) 참조.
