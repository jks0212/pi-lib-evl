/*
 * MIT License
 *
 * Copyright (c) 2025 ksjo
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef SPI1_H
#define SPI1_H

#include "pibase.h"

/* =========================================================================
 * spi1 — AUX SPI1 (라즈베리파이 GPIO ALT표 기준 "SPI1", GPIO16~21) 멀티
 * 디바이스 드라이버. SPI0(spi0.c, MPU9250 전용 고속 단일 디바이스)는 손대지
 * 않는다 — 완전히 별도 파일/별도 하드웨어 블록.
 *
 * ⚠ 이름 함정: Broadcom 레지스터 문서(및 Linux drivers/spi/spi-bcm2835aux.c)는
 *   이 채널을 내부적으로 "AUX_SPI0"라고 부른다. 라즈베리파이 GPIO ALT펑션
 *   표(`pinctrl funcs 16-21`로 이 장비에서 직접 확인)에서는 "SPI1"이라 부르는
 *   바로 그 채널이다. 이 파일의 매크로/함수명은 Pi 쪽 이름("SPI1")을 따른다.
 *   AUX 블록의 세 번째 채널(Broadcom "AUX_SPI1" = Pi "SPI2")은 40핀 헤더에
 *   안 나오므로 다루지 않는다.
 *
 * 하드웨어 CS(칩셀렉트)를 안 쓰는 이유: CNTL0 의 네이티브 CS 필드/CNTL1의
 * CSHIGH 로 최대 3개 디바이스를 하드웨어가 자동으로 골라줄 수 있지만, 이
 * 경로는 Linux 메인라인 드라이버조차 "GPIO 타입 칩셀렉트만 쓴다"고 명시하고
 * 하드웨어 CS 필드를 아예 건드리지 않는다(spi-bcm2835aux.c 확인) — 알려진
 * 타이밍/신뢰성 이슈 회피용으로 보인다. 이 드라이버도 같은 선택을 한다: CS는
 * 순수 GPIO 로 소프트웨어가 직접 low/high 한다(spi1_transfer 내부) — CS 핀은
 * ALT4 로 바꿀 필요 없이 plain GPIO 출력으로 둔다. SCK/MOSI/MISO 3핀만
 * ALT4(SPI1 하드웨어)로 바뀐다.
 *
 * 핀 배치 (이 장비 `pinctrl funcs 16-21` 실측 확인, ALT4 열):
 *   GPIO16 = SPI1_CE2_N  (현재 미사용 — 두 번째 디바이스 CS 로 배정 가능)
 *   GPIO17 = SPI1_CE1_N  (⚠ MOTOR_PIN1 과 겹침 — 네이티브 CE1 은 못 씀. 어차피
 *                          안 쓰므로 무관: 모든 디바이스는 plain GPIO CS 사용)
 *   GPIO18 = SPI1_CE0_N  (현재 nRF24 CSN — ALT4 로 안 바꾸고 지금처럼 GPIO 유지)
 *   GPIO19 = SPI1_MISO   → ALT4 로 전환 (현재 nRF24 MISO 겸용, 하드웨어 시프트용)
 *   GPIO20 = SPI1_MOSI   → ALT4 로 전환 (현재 nRF24 MOSI 겸용)
 *   GPIO21 = SPI1_SCLK   → ALT4 로 전환 (현재 nRF24 SCK 겸용)
 * 즉 배선 변경 없음 — GPIO19/20/21 세 핀의 GPFSEL 값만 "출력/입력"에서
 * ALT4 로 바뀐다. CSN(18) 은 오늘 코드 그대로 plain GPIO.
 *
 * 사용 흐름
 *   spi1_init(aux_clk_hz);                          // 1회, AUXENB+ALT4(19~21)
 *   int nrf_slot = spi1_add_device(&(Spi1DevCfg){
 *       .cs_gpio = 18, .cpol = false, .speed_hz = 8000000 });   // nRF24 = mode0
 *   int pmw_slot = spi1_add_device(&(Spi1DevCfg){
 *       .cs_gpio = 16, .cpol = true,  .speed_hz = 2000000 });   // PMW3901 = mode3(추정,
 *                                                                //  데이터시트로 재확인)
 *   spi1_transfer(nrf_slot, tx, rx, len);
 *   spi1_transfer(pmw_slot, tx, rx, len);
 *
 * 레지스터 오프셋/비트필드 출처: Linux drivers/spi/spi-bcm2835aux.c (2026-07
 * 확인) + 커뮤니티 참조(bcm2835 lib AUXENB 비트). AUXENB 비트만 "AUX_SPI0
 * enable = bit1(0x02)"으로 라이브러리마다 이름이 또 한 번 꼬여있어 별도
 * 확인함 — 아래 AUX_ENABLES_SPI1 이 바로 그 비트.
 * ========================================================================= */

/* ---- AUX 블록 베이스 + 레지스터 (word 인덱스, offset = index*4) --------- */
#define PHYS_AUX_BASE     (pibase_phys_base_reg + 0x215000UL)

#define AUX_ENABLES       1    // 0x04 — bit0=miniUART bit1=이 채널("SPI1") bit2=SPI2(미사용)
#define AUX_SPI1_CNTL0    32   // 0x80
#define AUX_SPI1_CNTL1    33   // 0x84
#define AUX_SPI1_STAT     34   // 0x88
#define AUX_SPI1_PEEK     35   // 0x8C
#define AUX_SPI1_IO       40   // 0xA0 — write=TX킥, read=RX (고정폭 모드, 저byte)
#define AUX_SPI1_TXHOLD   44   // 0xB0 — 미사용(네이티브 CS 관련 홀드용, 우린 CS 를 GPIO로 직접 제어)

#define AUX_ENABLES_SPI1    0x00000002u  /* 이 채널 활성화 비트 */

/* CNTL0 비트 (출처: linux spi-bcm2835aux.c BCM2835_AUX_SPI_CNTL0_*) */
#define CNTL0_SPEED_MASK    0xFFF00000u  /* bits[31:20]. speed_field = clk_hz/(2*hz) - 1 */
#define CNTL0_SPEED_SHIFT   20
#define CNTL0_CS_NATIVE     0x000E0000u  /* 네이티브 CS 필드 — 이 드라이버는 안 씀(위 설명) */
#define CNTL0_VAR_WIDTH     0x00004000u  /* 안 씀 — 고정 8비트 폭만 사용 */
#define CNTL0_ENABLE        0x00000800u
#define CNTL0_IN_RISING     0x00000400u  /* CPOL=0 일 때 세팅(mode0) */
#define CNTL0_CLEARFIFO     0x00000200u
#define CNTL0_OUT_RISING    0x00000100u  /* CPOL=1 일 때 세팅(mode3) */
#define CNTL0_CPOL          0x00000080u
#define CNTL0_MSBF_OUT      0x00000040u
#define CNTL0_SHIFTLEN_MASK 0x0000003Fu  /* bits[5:0] — 이 드라이버는 항상 8 */

/* CNTL1 비트 */
#define CNTL1_MSBF_IN       0x00000002u

/* STAT 비트 */
#define STAT_RX_EMPTY       0x00000080u
#define STAT_BUSY           0x00000040u

/* =========================================================================
 * Public API
 * ========================================================================= */

#define SPI1_MAX_DEVICES   4   /* CE 는 GPIO 로 직접 제어하므로 3개 제한 없음 — 여유만 확보 */

typedef struct {
    int      cs_gpio;    /* CS 핀(BCM GPIO 번호). plain GPIO 출력 — ALT4 아님. */
    bool     cpol;       /* false = SPI mode0(CPOL0/CPHA0, 예: nRF24)
                           * true  = SPI mode3(CPOL1/CPHA1, 예: PMW3901 — 데이터시트 재확인 요망)
                           * ⚠ 이 하드웨어는 mode0/3 만 깔끔히 지원한다(mode1/2 는 이
                           *   IN_RISING/OUT_RISING+CPOL 조합만으로 못 만듦 — 커널
                           *   드라이버도 CPHA 를 별도로 다루지 않는 이유와 동일). */
    uint32_t speed_hz;    /* 목표 SCLK 주파수(Hz). init 의 aux_clk_hz 기준으로 환산. */
} Spi1DevCfg;

/*
 * spi1_init — AUXENB 로 이 채널(Pi "SPI1") 활성화 + GPIO19/20/21 을 ALT4 로 전환.
 * GPIO16/18 등 CS 핀은 여기서 건드리지 않는다(디바이스별로 spi1_add_device 가 처리).
 * @aux_clk_hz: 이 SPI 채널의 입력 클럭(Hz). 보드별로 다를 수 있어 인자로 받는다
 *              (spi0.c 의 clk_div 와 달리 여기는 목표 Hz 로 직접 지정하는 방식 —
 *              레지스터 speed 필드 환산은 내부에서 처리).
 * 반환: 0 성공, -1 실패(mmap 등).
 */
int spi1_init(uint32_t aux_clk_hz);

/*
 * spi1_add_device — 디바이스 1개 등록. cfg->cs_gpio 를 plain GPIO 출력으로 설정하고
 * (기본 high = 비선택) 내부 디바이스 테이블에 저장한다.
 * 반환: slot 번호(0..SPI1_MAX_DEVICES-1), 실패 시 -1(테이블 가득/미초기화).
 */
int spi1_add_device(const Spi1DevCfg *cfg);

/*
 * spi1_transfer — slot 디바이스와 폴링 방식 SPI 전송(len 바이트, 8비트 고정폭).
 * CS(slot 의 cs_gpio) low → CNTL0/CNTL1(mode+speed) 적용 → 바이트마다 IO 레지스터
 * write 후 STAT_BUSY 폴링 → CS high. rx==NULL 이면 수신 데이터는 버린다.
 * 저속(수백 Hz급) 디바이스 전용 — busy-wait 이므로 OOB 컨텍스트에서 호출 가능
 * (syscall 없음), 단 폴링 시간만큼 그 스레드를 점유한다.
 * 반환: 0 성공, -1 (잘못된 slot).
 */
int spi1_transfer(int slot, const uint8_t *tx, uint8_t *rx, int len);

/*
 * 분할 전송 API — spi1_begin()부터 spi1_end()까지 CS를 low로 유지한다.
 * PMW3901처럼 주소 바이트 뒤에 지연을 넣고 같은 CS 구간에서 데이터를 읽는
 * 장치에 사용한다. begin/end 사이에는 같은 slot만 전송할 수 있다.
 */
int spi1_begin(int slot);
int spi1_transfer_selected(int slot, const uint8_t *tx, uint8_t *rx, int len);
int spi1_end(int slot);

/* spi1_exit — 이 채널 비활성화(AUXENB 비트 클리어) + register map 해제.
 * CS/ALT4 로 바꾼 GPIO 는 원복하지 않는다(다음 spi1_init 이 다시 설정). */
void spi1_exit(void);

#endif /* SPI1_H */
