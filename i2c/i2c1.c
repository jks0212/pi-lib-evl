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

#include <time.h>
#include "i2c1.h"

#define PHYS_BSC1_OFS   0x804000UL
#define SDA_GPIO        2
#define SCL_GPIO        3
#define GPIO_ALT0       4           /* GPFSEL 인코딩 (pispi 와 동일) */

#define CLKT_DEFAULT    64          /* SCL사이클. @400kHz = 160µs */
#define FIFO_DEPTH      16

/* =========================================================================
 * File-scope state
 * ========================================================================= */
static volatile uint32_t *s_reg      = NULL;
static int      s_scl_hz    = 0;
static int      s_core_hz   = 0;
static int      s_cdiv      = 0;
static int      s_clkt      = CLKT_DEFAULT;
static bool     s_unbound   = false;   /* init 이 커널 드라이버를 unbind 했나 */
static uint32_t s_last_s    = 0;       /* 최근 실패 시점의 S 스냅샷 (진단) */

/* =========================================================================
 * OOB-safe 시간원 — clock_gettime(CLOCK_MONOTONIC) 은 aarch64 vDSO 에서
 * 카운터 레지스터를 읽는 순수 유저스페이스 경로(syscall 없음).
 * pibase_busy_wait_ns 가 같은 근거로 OOB 에서 검증되어 있다.
 * ========================================================================= */
static inline uint64_t s_now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

/* 트랜잭션 SW 데드라인 예산.
 * nominal = (len+2 바이트: addr+여유 포함) × 10비트 / SCL
 * stretch = 바이트마다 CLKT 상한까지 스트레칭된다는 최악 가정
 * 예산 = 2×(nominal+stretch) + 300µs — 2× 는 core 다운클럭(SCL 반토막)과
 * FIFO/재개 오버헤드 마진. 정상 전송은 nominal 에 끝나고 이 값은 고장 시
 * 최악 반환시간(수 ms)일 뿐이다. */
static inline uint64_t s_budget_ns(int len)
{
    uint64_t bytes = (uint64_t)len + 2;
    uint64_t bits  = bytes * 10 + bytes * (uint64_t)s_clkt;
    return 2 * (bits * 1000000000ULL / (uint64_t)s_scl_hz) + 300000ULL;
}

/* =========================================================================
 * 공통 헬퍼
 * ========================================================================= */
/* 에러 경로 정리: 진행 중 전송 중단 + FIFO 클리어 + 래치 상태 클리어 +
 * 엔진 idle 복귀 대기. OOB-safe(유한 폴링).
 *
 * ★ 마지막 대기가 필수인 이유(실측): READ 트랜잭션을 CLEAR 로 중단하면
 * BSC 상태머신이 NACK+STOP 을 와이어로 마저 배출하며 정리된다(커널
 * i2c-bcm2835.c 의 "Note about I2C_C_CLEAR on error" 주석과 동일 현상).
 * 배출이 끝나기(TA=0) 전에 다음 ST 를 걸면 그 트랜잭션이 먹혀 타임아웃된다
 * — 빈 버스 스캔에서 NACK 다음 주소마다 EE 가 나오던 원인. 상한 1ms
 * (@100kHz 수 바이트 시간)의 유한 대기로 오염을 차단한다. */
static void s_fail_cleanup(uint32_t st_snapshot)
{
    s_last_s = st_snapshot;
    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)] = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;

    uint64_t dl = s_now_ns() + 1000000ULL;           /* ★ 상한 1ms */
    while ((s_reg[REG_IDX(I2C_S)] & I2C_S_TA) && s_now_ns() < dl)
        ;
    /* 배출 과정에서 재래치될 수 있는 비트 최종 클리어 */
    s_reg[REG_IDX(I2C_S)] = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
}

/* 전송 준비: FIFO/래치 클리어 + 주소/길이 설정 */
static void s_setup_xfer(uint8_t addr, int len)
{
    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)]    = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
    s_reg[REG_IDX(I2C_A)]    = addr;
    s_reg[REG_IDX(I2C_DLEN)] = (uint32_t)len;
}

/* RX 드레인: FIFO 에 있는 만큼 buf 로 옮긴다 (폴링 없음, 있는 것만) */
static inline int s_drain_rx(uint8_t *buf, int got, int len)
{
    while (got < len && (s_reg[REG_IDX(I2C_S)] & I2C_S_RXD))
        buf[got++] = (uint8_t)(s_reg[REG_IDX(I2C_FIFO)] & 0xFF);
    return got;
}

/* 읽기 본체: READ|ST 이후 DONE 까지 드레인. write 계열과 read_regs 가 공유.
 * 반환: I2C1_OK / 음수. */
static int s_read_body(uint8_t *buf, int len, uint64_t deadline)
{
    int got = 0;
    for (;;) {
        uint32_t st = s_reg[REG_IDX(I2C_S)];
        if (st & (I2C_S_CLKT | I2C_S_ERR)) {
            s_fail_cleanup(st);
            return (st & I2C_S_CLKT) ? I2C1_ECLKT : I2C1_ENACK;
        }
        got = s_drain_rx(buf, got, len);
        if (st & I2C_S_DONE) {
            got = s_drain_rx(buf, got, len);   /* DONE 관측 후 잔여 드레인 */
            break;
        }
        if (s_now_ns() > deadline) {           /* ★ 상한 데드라인 — 무한대기 금지 */
            s_fail_cleanup(st);
            return I2C1_ETIMEOUT;
        }
    }
    s_reg[REG_IDX(I2C_S)] = I2C_S_DONE;
    return (got == len) ? I2C1_OK : I2C1_ESHORT;
}

/* =========================================================================
 * Public — 전송 계열 (OOB-safe)
 * ========================================================================= */
int i2c1_write(uint8_t addr, const uint8_t *buf, int len)
{
    /* len==0(주소-only 프로브) 금지 — BSC 는 0-길이 전송을 지원하지 않아
     * 주소가 와이어에 실리지 않은 채 DONE 이 서는 유령 ACK 가 난다(빈 버스
     * 스캔 실측: 실행마다 다른 주소들이 ACK 로 표시됨). 프로브는 1바이트
     * read 를 사용할 것. */
    if (!s_reg || addr > 0x7F || len < 1 || len > 0xFFFF || !buf)
        return I2C1_EPARAM;

    s_setup_xfer(addr, len);

    int sent = 0;
    while (sent < len && sent < FIFO_DEPTH)            /* 프라임 (최대 16) */
        s_reg[REG_IDX(I2C_FIFO)] = buf[sent++];

    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_ST;

    uint64_t deadline = s_now_ns() + s_budget_ns(len);
    for (;;) {
        uint32_t st = s_reg[REG_IDX(I2C_S)];
        if (st & (I2C_S_CLKT | I2C_S_ERR)) {
            s_fail_cleanup(st);
            return (st & I2C_S_CLKT) ? I2C1_ECLKT : I2C1_ENACK;
        }
        if (st & I2C_S_DONE)
            break;
        while (sent < len && (s_reg[REG_IDX(I2C_S)] & I2C_S_TXD))
            s_reg[REG_IDX(I2C_FIFO)] = buf[sent++];
        if (s_now_ns() > deadline) {                   /* ★ 상한 데드라인 */
            s_fail_cleanup(st);
            return I2C1_ETIMEOUT;
        }
    }
    s_reg[REG_IDX(I2C_S)] = I2C_S_DONE;
    return (sent == len) ? I2C1_OK : I2C1_ESHORT;
}

int i2c1_read(uint8_t addr, uint8_t *buf, int len)
{
    if (!s_reg || addr > 0x7F || !buf || len < 1 || len > 0xFFFF)
        return I2C1_EPARAM;

    s_setup_xfer(addr, len);
    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_ST | I2C_C_READ;

    return s_read_body(buf, len, s_now_ns() + s_budget_ns(len));
}

int i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c1_write(addr, b, 2);
}

int i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int len)
{
    if (!s_reg || addr > 0x7F || !buf || len < 1 || len > 0xFFFF)
        return I2C1_EPARAM;

    uint64_t deadline = s_now_ns() + s_budget_ns(len + 1);

    /* 1) 레지스터 주소 1바이트 쓰기 시작 */
    s_setup_xfer(addr, 1);
    s_reg[REG_IDX(I2C_FIFO)] = reg;
    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_ST;

    /* 2) 쓰기가 개시되고(TA) reg 바이트가 FIFO 를 떠난(TXE) 뒤 READ ST 를
     * 겹쳐 걸면 컨트롤러가 STOP 없이 repeated start 를 만든다(BCM BSC 관용
     * 기법). ★TA 만 보고 전환하면 안 된다 — TA 는 주소 바이트 송신 중에
     * 이미 서므로, reg 바이트가 FIFO 에 남은 채 방향이 바뀌어 그 바이트가
     * 송신되지 않고 RX 로 되읽히는 오염이 생긴다(실측: 첫 RX 바이트=reg 값).
     * TXE 까지 확인하면 reg 는 시프터로 넘어간 뒤라 안전하다.
     * 이미 DONE 이면(쓰기가 그새 끝남) 그대로 진행 — Sr 대신 P+S 가 되지만
     * 기능상 동일하게 읽힌다. NACK/CLKT 는 여기서도 즉시 반환. */
    for (;;) {
        uint32_t st = s_reg[REG_IDX(I2C_S)];
        if (st & (I2C_S_CLKT | I2C_S_ERR)) {
            s_fail_cleanup(st);
            return (st & I2C_S_CLKT) ? I2C1_ECLKT : I2C1_ENACK;
        }
        if ((st & I2C_S_DONE) ||
            ((st & I2C_S_TA) && (st & I2C_S_TXE)))
            break;
        if (s_now_ns() > deadline) {                   /* ★ 상한 데드라인 */
            s_fail_cleanup(st);
            return I2C1_ETIMEOUT;
        }
    }

    /* 3) repeated start 로 읽기 전환. 쓰기 단계의 DONE 잔재는 여기서 클리어
     * (읽기 DONE 은 최소 1바이트 시간(수십 µs) 뒤라 오클리어 없음). */
    s_reg[REG_IDX(I2C_DLEN)] = (uint32_t)len;
    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_ST | I2C_C_READ;
    s_reg[REG_IDX(I2C_S)]    = I2C_S_DONE;

    return s_read_body(buf, len, deadline);
}

int i2c1_read_reg(uint8_t addr, uint8_t reg)
{
    uint8_t v;
    int ret = i2c1_read_regs(addr, reg, &v, 1);
    return (ret < 0) ? ret : (int)v;
}

int i2c1_set_stretch_timeout(int scl_cycles)
{
    if (!s_reg || scl_cycles < 0 || scl_cycles > 0xFFFF)
        return I2C1_EPARAM;
    s_clkt = scl_cycles;
    s_reg[REG_IDX(I2C_CLKT)] = (uint32_t)scl_cycles;
    return I2C1_OK;
}

/* =========================================================================
 * 버스 리커버리 (OOB-safe): 핀을 GPIO 로 회수해 SCL 9펄스 + STOP.
 * 오픈드레인 에뮬레이션 — low 구동 = output(사전 clear), 해방 = input(풀업).
 * ========================================================================= */
static inline int s_sda_level(void)
{
    return (int)((pibase_get_gpio_reg()[REG_IDX(GPLEV0)] >> SDA_GPIO) & 1u);
}

int i2c1_bus_recover(void)
{
    if (!s_reg) return I2C1_EPARAM;

    /* 진행 중 전송 폐기 후 핀 회수 */
    s_fail_cleanup(s_reg[REG_IDX(I2C_S)]);
    pibase_gpio_clear(SDA_GPIO);              /* output 전환 시 low 가 되도록 선클리어 */
    pibase_gpio_clear(SCL_GPIO);
    pibase_gpio_set_mode_input(SDA_GPIO);     /* SDA 해방 */
    pibase_gpio_set_mode_input(SCL_GPIO);     /* SCL 해방 */
    pibase_busy_wait_ns(5000);

    /* SCL 9펄스(~100kHz): 슬레이브가 물고 있는 미완 바이트를 클럭아웃.
     * SDA 가 먼저 풀리면 조기 종료. */
    for (int i = 0; i < 9 && !s_sda_level(); i++) {
        pibase_gpio_set_mode_output(SCL_GPIO);   /* SCL low */
        pibase_busy_wait_ns(5000);
        pibase_gpio_set_mode_input(SCL_GPIO);    /* SCL high(해방) */
        pibase_busy_wait_ns(5000);
    }

    /* STOP: SCL high 상태에서 SDA low→high */
    pibase_gpio_set_mode_output(SDA_GPIO);       /* SDA low */
    pibase_busy_wait_ns(5000);
    pibase_gpio_set_mode_input(SDA_GPIO);        /* SDA high = STOP */
    pibase_busy_wait_ns(5000);

    int freed = s_sda_level();

    /* ALT0 복원 */
    pibase_gpio_set_alt(SDA_GPIO, GPIO_ALT0);
    pibase_gpio_set_alt(SCL_GPIO, GPIO_ALT0);

    return freed ? I2C1_OK : I2C1_ESTUCK;
}

/* =========================================================================
 * Init / Exit (in-band 전용)
 * ========================================================================= */
/* 커널 i2c-bcm2835 가 BSC1 을 잡고 있으면 sysfs 로 unbind.
 * 반환: 0 = 원래 미바인딩, 1 = unbind 수행, -1 = 실패 */
static int s_kernel_driver_unbind(void)
{
    char dev[24], path[96];
    snprintf(dev, sizeof(dev), "%08x.i2c",
             (unsigned)(pibase_phys_base_reg + PHYS_BSC1_OFS));
    snprintf(path, sizeof(path), "/sys/devices/platform/soc/%s/driver", dev);
    if (access(path, F_OK) != 0)
        return 0;                                 /* 드라이버 미바인딩 */

    snprintf(path, sizeof(path), "/sys/devices/platform/soc/%s/driver/unbind", dev);
    int fd = open(path, O_WRONLY);
    if (fd < 0) { perror("i2c1: unbind open"); return -1; }
    ssize_t w = write(fd, dev, strlen(dev));
    close(fd);
    if (w < 0) { perror("i2c1: unbind write"); return -1; }

    snprintf(path, sizeof(path), "/sys/devices/platform/soc/%s/driver", dev);
    if (access(path, F_OK) == 0) {
        fprintf(stderr, "i2c1: kernel driver still bound after unbind\n");
        return -1;
    }
    printf("i2c1: kernel i2c driver unbound from %s\n", dev);
    return 1;
}

static void s_kernel_driver_rebind(void)
{
    char dev[24];
    snprintf(dev, sizeof(dev), "%08x.i2c",
             (unsigned)(pibase_phys_base_reg + PHYS_BSC1_OFS));
    int fd = open("/sys/bus/platform/drivers/i2c-bcm2835/bind", O_WRONLY);
    if (fd < 0) return;                           /* 모듈 언로드 등 — 무시 */
    if (write(fd, dev, strlen(dev)) < 0) { /* best-effort */ }
    close(fd);
}

/* core(VPU) 클럭 자동 감지: debugfs → 실패 시 모델별 기본값 */
static int s_detect_core_hz(void)
{
    int fd = open("/sys/kernel/debug/clk/vpu/clk_rate", O_RDONLY);
    if (fd >= 0) {
        char b[24] = { 0 };
        ssize_t n = read(fd, b, sizeof(b) - 1);
        close(fd);
        if (n > 0) {
            long hz = atol(b);
            if (hz >= 100000000L && hz <= 1000000000L)
                return (int)hz;
        }
    }
    int hz = (pibase_phys_base_reg == BCM2711_BASE_REG) ? 500000000 :
             (pibase_phys_base_reg == BCM2837_BASE_REG) ? 400000000 :
                                                          250000000;
    fprintf(stderr, "i2c1: VPU clk_rate 읽기 실패 — 기본 %dMHz 가정 "
            "(정확한 SCL 필요시 core_hz 인자로 명시)\n", hz / 1000000);
    return hz;
}

int i2c1_init(int scl_hz, int core_hz)
{
    if (s_reg) return 0;
    if (scl_hz < 10000 || scl_hz > 1000000) {
        fprintf(stderr, "i2c1_init: scl_hz %d out of range (10k-1M)\n", scl_hz);
        return I2C1_EPARAM;
    }
    if (!pibase_get_gpio_reg()) {
        fprintf(stderr, "i2c1_init: init_pilib() first\n");
        return I2C1_EPARAM;
    }

    int ub = s_kernel_driver_unbind();
    if (ub < 0) return -1;
    s_unbound = (ub == 1);

    s_reg = pibase_map_segment(
        (uint32_t)(pibase_phys_base_reg + PHYS_BSC1_OFS), PAGE_SIZE);
    if (!s_reg) {
        fprintf(stderr, "i2c1_init: mmap failed\n");
        if (s_unbound) s_kernel_driver_rebind();
        return -1;
    }

    s_core_hz = (core_hz > 0) ? core_hz : s_detect_core_hz();
    s_scl_hz  = scl_hz;

    /* CDIV 는 짝수(홀수는 HW 가 내림) — 명시적으로 내림해 실제값과 일치시킴 */
    s_cdiv = (s_core_hz / scl_hz) & ~1;
    if (s_cdiv < 2)      s_cdiv = 2;
    if (s_cdiv > 0xFFFE) s_cdiv = 0xFFFE;
    s_scl_hz = s_core_hz / s_cdiv;                /* 실제 SCL 로 갱신 */

    pibase_gpio_set_alt(SDA_GPIO, GPIO_ALT0);
    pibase_gpio_set_alt(SCL_GPIO, GPIO_ALT0);

    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)]    = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
    s_reg[REG_IDX(I2C_DIV)]  = (uint32_t)s_cdiv;
    /* 데이터 지연(커널 드라이버와 동일 산식): FEDL/REDL < CDIV/2 보장 */
    {
        uint32_t fedl = (uint32_t)(s_cdiv / 16); if (fedl < 1) fedl = 1;
        uint32_t redl = (uint32_t)(s_cdiv / 4);  if (redl < 1) redl = 1;
        s_reg[REG_IDX(I2C_DEL)] = (fedl << 16) | redl;
    }
    s_clkt = CLKT_DEFAULT;
    s_reg[REG_IDX(I2C_CLKT)] = (uint32_t)s_clkt;  /* ★ HW 스트레칭 상한 ON */

    /* 예방적 버스 리커버리 — 이전 실행(비정상 종료 포함)이 슬레이브를 바이트
     * 중간에 버려뒀으면 첫 트랜잭션이 타임아웃된다(실측). SCL 9펄스+STOP 으로
     * 슬레이브 상태를 정리하고 시작한다(~200µs). */
    i2c1_bus_recover();

    printf("i2c1: init OK (BSC1 @%08x, GPIO%d/%d ALT0)\n"
           "  core=%dMHz cdiv=%d → SCL=%dkHz  CLKT=%d scl-cycles(%dus)\n",
           (unsigned)(pibase_phys_base_reg + PHYS_BSC1_OFS), SDA_GPIO, SCL_GPIO,
           s_core_hz / 1000000, s_cdiv, s_scl_hz / 1000,
           s_clkt, (int)((int64_t)s_clkt * 1000000 / s_scl_hz));
    return 0;
}

void i2c1_exit(void)
{
    if (!s_reg) return;
    s_reg[REG_IDX(I2C_C)] = 0;                    /* I2CEN off */
    munmap((void *)s_reg, PAGE_SIZE);
    s_reg = NULL;
    if (s_unbound) {
        s_kernel_driver_rebind();
        s_unbound = false;
    }
}

void i2c1_dump(void)
{
    if (!s_reg) { printf("i2c1_dump: not initialized\n"); return; }
    uint32_t c = s_reg[REG_IDX(I2C_C)],   st = s_reg[REG_IDX(I2C_S)];
    uint32_t d = s_reg[REG_IDX(I2C_DIV)], k  = s_reg[REG_IDX(I2C_CLKT)];
    printf("---- i2c1 dump ----\n");
    printf("SCL=%dkHz (core=%dMHz cdiv=%u)  CLKT=%u  DEL=0x%08X\n",
           s_scl_hz / 1000, s_core_hz / 1000000, d, k,
           s_reg[REG_IDX(I2C_DEL)]);
    printf("C=0x%08X S=0x%08X: TA=%d DONE=%d TXD=%d RXD=%d ERR=%d CLKT=%d\n",
           c, st, !!(st & I2C_S_TA), !!(st & I2C_S_DONE), !!(st & I2C_S_TXD),
           !!(st & I2C_S_RXD), !!(st & I2C_S_ERR), !!(st & I2C_S_CLKT));
    printf("last_fail_S=0x%08X (ERR=%d CLKT=%d)  SDA=%d\n",
           s_last_s, !!(s_last_s & I2C_S_ERR), !!(s_last_s & I2C_S_CLKT),
           s_sda_level());
    printf("-------------------\n");
}
