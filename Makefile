# pi-lib-evl top-level — pibase.c/h (공통 기반) 는 여기 두고, 카테고리별로
# pwm/(pwm+dshot+esc_protocols), spi/(spi0+spi1), i2c/(i2c1), dma-buffer/(커널 모듈)
# 서브디렉토리로 분리.
#
# spi/ 와 i2c/ 는 독립 실행 예제가 없다 (라이브러리 소스만 있음, oob-cycle
# 이 직접 참조) — 별도 Makefile 없이 소스만 존재한다.
# pwm/ 은 esc_cal/motor_test 유틸리티를, dma-buffer/ 는 커널 모듈 + 진단툴을
# 각자 빌드한다.
#
# dma-buffer 는 커널 모듈이라 커널 헤더(KDIR)가 설치돼 있어야 빌드된다.
# pibase_init() 이 무조건 /dev/dma_buffer 를 여는 구조라, pwm/spi0 를 쓰려면
# (spi1/i2c 만 쓰더라도) 이 모듈이 먼저 로드돼 있어야 한다.

all:
	$(MAKE) -C pwm
	$(MAKE) -C dma-buffer

clean:
	$(MAKE) -C pwm clean
	$(MAKE) -C dma-buffer clean

.PHONY: all clean
