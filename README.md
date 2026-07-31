# pi-lib-evl

EVL(Xenomai 후속) 패치된 Raspberry Pi 용 실시간 하드웨어 라이브러리.
실시간 애플리케이션이 소비하는 저수준 GPIO/PWM/SPI/I2C 접근 계층.

실사용 코드만 정리해 구성했다. `pwm/`, `spi/`, `i2c/` 는 실제로 검증된
파일만 담았고(예제/진단용 잡동사니 제거), `dma-buffer/` 커널 모듈은
별도 리포([`pi-dma-buffer`](https://github.com/jks0212/pi-dma-buffer))에서
이리로 들여왔다.

## 구조

```
pibase.c/h      공통 기반 — GPIO 레지스터 mmap, /dev/dma_buffer open+mmap
pwm/            PWM + DShot + ESC 프로토콜
  esc_cal.c       ESC 스로틀 캘리브레이션 유틸리티
  motor_test.c    모터별 인터랙티브 출력 테스트 (Analog + DShot)
spi/            SPI0(하드웨어, DMA) — IMU / SPI1(하드웨어, CS만 GPIO) — nRF24
i2c/            I2C1 (BSC1 하드웨어, bus_recover 만 GPIO 비트뱅) — ToF 등
dma-buffer/     커널 모듈 (/dev/dma_buffer, 1MB uncached DMA 버퍼)
  read_dma_buffer.c   버퍼 hexdump 진단툴
```

## 의존 관계

`dma-buffer` 는 `pwm`/`spi` 전용이 아니라 **`pibase` 공통 의존성**이다.
`pibase_init()` 이 무조건 `/dev/dma_buffer` 를 열기 때문에, 실제로 DMA 버퍼
내용을 쓰는 건 `pwm/dshot.c`(`pibase_get_pwm_buf`)와 `spi/spi0.c`
(`pibase_get_spi_buf`) 뿐이지만, `spi1`/`i2c1` 만 쓰는 프로그램이라도 커널
모듈 자체는 항상 로드돼 있어야 한다.

```
dma-buffer (커널 모듈, /dev/dma_buffer)
        │
     pibase.c/h  ← pibase_init() 에서 무조건 open+mmap
        │              │
   pwm/dshot.c     spi/spi0.c (IMU, HW DMA)

   spi/spi1.c(nRF24) 는 AUX SPI1 하드웨어 레지스터로 직접 전송하고(CS만
   GPIO), i2c/i2c1.c(ToF) 는 BSC1 하드웨어 레지스터로 직접 전송한다
   (bus_recover 만 GPIO 비트뱅) — 둘 다 DMA 버퍼는 쓰지 않는다. 그래도
   모듈은 로드돼 있어야 함(pibase_init() 이 무조건 염).
```

## 빌드

```
make            # pwm/ + dma-buffer/ 전체 빌드
cd pwm && make  # 서브디렉토리 단독 빌드도 가능
```

`spi/`, `i2c/` 는 독립 실행 예제가 없다 — 라이브러리 소스만 있고, 소비 측 애플리케이션이 `.c` 파일을 직접 참조해서 자체 빌드에 포함시킨다.

`dma-buffer/` 는 커널 모듈이라 커널 헤더(`KDIR`)가 설치돼 있어야 빌드된다.

```
cd dma-buffer && make
sudo insmod dma_buffer.ko
./read_dma_buffer          # 버퍼 hexdump 확인
```

부팅 시 자동 로드가 필요하면 `modprobe dma_buffer` 를 앱 서비스보다 먼저
실행하는 systemd 유닛을 둔다 (예시는 dma-buffer/README.md 참조).

## License

MIT (루트 LICENSE). 단 `dma-buffer/dma_buffer.c` (커널 모듈)만 예외 —
Linux 커널 모듈은 GPL 호환 라이선스를 선언해야 GPL-only 심볼을 쓸 수 있어
`MODULE_LICENSE("GPL")` 을 그대로 유지한다 (SPDX: `GPL OR Unlicense`, 상세는
dma-buffer/README.md 참조). 같은 디렉터리의 `read_dma_buffer.c` (유저스페이스
진단툴)는 커널 제약이 없어 MIT.
