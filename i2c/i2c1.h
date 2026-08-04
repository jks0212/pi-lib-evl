/*
 * MIT License
 *
 * Copyright (c) 2026 ksjo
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

#ifndef I2C1_H
#define I2C1_H

#include <stdint.h>
#include "pibase.h"

/* =========================================================================
 * i2c1 — BSC1 베어메탈 I2C 마스터 (GPIO2=SDA1 / GPIO3=SCL1, ALT0, 폴링)
 * =========================================================================
 * 커널 i2c-dev(ioctl) 경로 없이 BSC1 레지스터(base+0x804000)를 직접 mmap 해
 * 제어한다. SCL 은 10kHz~1MHz 를 지원한다.
 *
 * ★ 전송 API 는 모두 블로킹(busy-poll)이다 — spi0 의 start/collect 같은 비동기
 *   분리 쌍이 없어 트랜잭션 시간만큼 호출 스레드를 점유한다. 레지스터 읽기
 *   N바이트의 버스 시간은 대략 (N+3)×9비트 ÷ SCL 이다(6바이트 기준 100kHz
 *   ~0.84ms / 400kHz ~0.21ms / 1MHz ~0.08ms). 주기적 루프에 넣기 전에 주기
 *   대비 점유율을 확인할 것. 클럭 스트레칭이 붙으면 그만큼 늘어난다.
 *
 * ★ OOB-safe 규약:
 *   - write/read/read_regs/bus_recover: syscall 0회. 레지스터 폴링 +
 *     clock_gettime(CLOCK_MONOTONIC, aarch64 vDSO 순수 메모리 읽기 —
 *     pibase_busy_wait_ns 와 동일 근거로 OOB-safe) 데드라인만 사용.
 *   - 모든 폴링 루프는 예외 없이 상한 데드라인을 가진다 → 슬레이브가 SCL 을
 *     무기한 잡아도(클럭 스트레칭/버스 행) 유한 시간 내 에러로 반환 보장.
 *   - init/exit/dump 는 in-band 전용 (mmap/sysfs/printf).
 *
 * ★ 이중 타임아웃:
 *   (1) HW — CLKT 레지스터(0x1C): 슬레이브가 SCL 을 TOUT SCL사이클 이상
 *       잡으면 컨트롤러가 스스로 전송을 중단하고 S.CLKT 를 세운다. 리눅스
 *       커널 드라이버는 이를 0(비활성)으로 꺼두지만, 우리는 기본 64 사이클
 *       (@400kHz = 160µs)로 켠다. i2c1_set_stretch_timeout() 으로 조정.
 *   (2) SW — 트랜잭션 전체에 대한 벽시계 데드라인. CLKT 가 어떤 이유로 못
 *       잡는 고장(SDA 행, 컨트롤러 상태 꼬임)까지 덮는 최종 안전망.
 *       예산 = 2×(정상 전송시간 + 바이트별 CLKT 허용치) + 300µs. 정상 동작은
 *       nominal 에 끝나고, 이 상한은 고장 시 최악 반환시간이다(수 ms —
 *       1kHz 루프라면 오류 사이클 하나를 버리는 비용).
 *
 * ★ 타임아웃/NACK 후 버스가 물리적으로 stuck 일 수 있다(슬레이브가 SDA 를
 *   잡은 채 멈춤). i2c1_bus_recover()(SCL 9펄스 + STOP, GPIO 비트뱅,
 *   OOB-safe)로 해제 시도 후 재시도하는 것은 호출자 몫.
 *
 * ★ 클럭: SCL = core(VPU) 클럭 / CDIV. CDIV 는 init 이 감지한 core 클럭에서
 *   역산하므로, 보드 모델이 달라도 결과 SCL 은 요청한 scl_hz 로 수렴한다
 *   (남는 오차는 CDIV 가 짝수여야 하는 양자화뿐이고, 실제 SCL 을 다시 계산해
 *   데드라인 산정에 반영한다).
 *   ⚠ 단 core 클럭은 init 때 한 번만 읽는다. 이후 governor 가 VPU 를
 *   스케일하면(예: 500→250MHz) CDIV 는 레지스터에 고정된 채라 SCL 이 그만큼
 *   떨어진다 — 느려질 뿐 규격 위반은 아니며 SW 데드라인이 2× 마진으로 이미
 *   감안한다. SCL 을 고정하려면 config.txt 에 core_freq 를 박거나 i2c1_init
 *   의 core_hz 인자로 명시할 것.
 *
 * ★ 커널 드라이버 배타: BSC1 에 i2c-bcm2835 가 바인딩되어 있으면 init 이
 *   sysfs unbind 로 자동 회수하고(root 필요), exit 이 rebind 로 돌려놓는다.
 *
 * ⚠ BCM283x/2711 BSC 실리콘 버그 — 클럭 스트레칭 처리 결함(advamation.com
 *   rpi-i2c-bug, 커널도 I2C_AQ_NO_CLK_STRETCH 선언): 슬레이브가 비트 경계가
 *   아닌 시점에 SCL 을 잡으면 컨트롤러가 전송을 그르칠 수 있다(실측: 스트레칭
 *   디바이스 첫 접촉에서 TA 행 → SW 데드라인이 구제). 대응:
 *   - 스트레칭 없는 센서(요즘 대부분) 사용이 최선
 *   - 스트레칭 디바이스는 SCL 을 낮추면(스트레칭이 SCL-low 구간에 흡수)
 *     회피되는 경우가 있다(실측: 400k 실패 → 10k 성공 사례)
 *   - 어느 경우든 본 드라이버는 유한 시간 내 에러 반환을 보장한다
 *
 * ★ 전제: init_pilib() 이후 호출(GPIO 레지스터 맵 공유). DMA 버퍼는 쓰지
 *   않으므로 PIBASE_INIT_NONE 으로 충분하다 — dma-buffer 커널 모듈 불필요.
 *   GPIO2/3 은 Pi
 *   보드에 1.8kΩ 하드웨어 풀업이 실장되어 있어 외부 풀업이 보통 불필요.
 * ========================================================================= */

/* BSC 레지스터 오프셋 (BCM2835/2711 공통) */
#define I2C_C       0x00    /* Control */
#define I2C_S       0x04    /* Status */
#define I2C_DLEN    0x08    /* Data Length */
#define I2C_A       0x0C    /* Slave Address (7-bit) */
#define I2C_FIFO    0x10    /* 16-byte FIFO */
#define I2C_DIV     0x14    /* Clock Divider: SCL = core / CDIV(짝수) */
#define I2C_DEL     0x18    /* Data Delay: FEDL(31:16) / REDL(15:0) */
#define I2C_CLKT    0x1C    /* Clock Stretch Timeout: TOUT(15:0) SCL사이클, 0=off */

/* C 비트 */
#define I2C_C_I2CEN (1u << 15)
#define I2C_C_ST    (1u << 7)   /* 전송 시작(1회성) */
#define I2C_C_CLEAR (1u << 4)   /* FIFO 클리어(1회성) */
#define I2C_C_READ  (1u << 0)

/* S 비트 (CLKT/ERR/DONE 은 write-1-clear) */
#define I2C_S_CLKT  (1u << 9)   /* 클럭 스트레칭 타임아웃 발생 */
#define I2C_S_ERR   (1u << 8)   /* ACK 못 받음(NACK) */
#define I2C_S_RXF   (1u << 7)
#define I2C_S_TXE   (1u << 6)
#define I2C_S_RXD   (1u << 5)   /* FIFO 에 읽을 데이터 있음 */
#define I2C_S_TXD   (1u << 4)   /* FIFO 에 쓸 자리 있음 */
#define I2C_S_RXR   (1u << 3)
#define I2C_S_TXW   (1u << 2)
#define I2C_S_DONE  (1u << 1)
#define I2C_S_TA    (1u << 0)   /* 전송 진행 중 */

/* 반환 코드 (0 성공, 음수 실패) */
enum {
    I2C1_OK       =  0,
    I2C1_EPARAM   = -1,   /* 인자/상태 오류 (미초기화 포함) */
    I2C1_ENACK    = -2,   /* 주소/데이터 NACK — S.ERR */
    I2C1_ECLKT    = -3,   /* HW 클럭 스트레칭 타임아웃 — S.CLKT */
    I2C1_ETIMEOUT = -4,   /* SW 데드라인 초과(버스 행 등) — recover 권장 */
    I2C1_ESHORT   = -5,   /* DONE 인데 바이트 잔여(프로토콜 이상) */
    I2C1_ESTUCK   = -6,   /* bus_recover 후에도 SDA low(하드웨어 점검) */
};

/*
 * i2c1_init — BSC1 구성. [in-band 전용, init_pilib(PIBASE_INIT_NONE) 이후]
 *   scl_hz  : 목표 SCL (10k~1M. 표준 100000 / 400000)
 *   core_hz : BSC 소스(VPU) 클럭. 0 이면 자동:
 *             /sys/kernel/debug/clk/vpu/clk_rate (root) → 실패 시 모델별
 *             기본값(Pi4 500M / Pi3·Zero2W 400M / 구형 250M) + 경고.
 * 커널 i2c-bcm2835 가 BSC1 을 잡고 있으면 sysfs unbind 후 진행(실패 시 에러).
 * 반환 0 / 음수.
 */
int  i2c1_init(int scl_hz, int core_hz);

/* 레지스터 정리 + munmap + (init 이 unbind 했었다면) 커널 드라이버 rebind.
 * [in-band 전용] */
void i2c1_exit(void);

/*
 * i2c1_set_stretch_timeout — HW CLKT 조정. [OOB-safe]
 *   scl_cycles : 1~0xFFFF. 0 은 CLKT 비활성(커널 기본과 동일)이지만 SW
 *                데드라인만 남으므로 비권장. 반환 0 / I2C1_EPARAM.
 */
int  i2c1_set_stretch_timeout(int scl_cycles);

/*
 * 전송 계열 — 전부 [OOB-safe]: syscall 0회, 상한 데드라인 보장.
 *   i2c1_write     : [S][addr W][buf..][P]. len ≥ 1 (0-길이 주소 프로브는
 *                    BSC 하드웨어가 미지원 — 유령 ACK 실측. 프로브는 read 로).
 *   i2c1_read      : [S][addr R][buf..][P].
 *   i2c1_write_reg : write {reg, val} 축약.
 *   i2c1_read_regs : [S][addr W][reg][Sr][addr R][buf..][P] — repeated start.
 *                    (레지스터 주소 쓰기가 컨트롤러 안에서 이미 끝난 뒤 READ
 *                     ST 가 걸리는 드문 레이스에선 Sr 대신 P+S 로 나간다 —
 *                     대부분의 센서는 무관, Sr 필수 디바이스만 유의)
 *   i2c1_read_reg  : 1바이트 축약. 반환 0~255 또는 음수 에러.
 * 반환 0(I2C1_OK) / 음수 에러코드.
 */
int  i2c1_write(uint8_t addr, const uint8_t *buf, int len);
int  i2c1_read(uint8_t addr, uint8_t *buf, int len);
int  i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t val);
int  i2c1_read_reg(uint8_t addr, uint8_t reg);
int  i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int len);

/*
 * i2c1_bus_recover — stuck 버스 해제 시도. [OOB-safe, ~200µs]
 * 핀을 GPIO 로 회수해 SCL 9펄스(슬레이브의 미완 바이트 배출) + STOP 을
 * 비트뱅으로 생성한 뒤 ALT0 복원. SDA 가 풀리면 0, 여전히 low 면
 * I2C1_ESTUCK(배선/슬레이브 전원 점검).
 */
int  i2c1_bus_recover(void);

/* 레지스터/설정/최근 에러상태 덤프 — 진단. [in-band 전용] */
void i2c1_dump(void);

#endif /* I2C1_H */
