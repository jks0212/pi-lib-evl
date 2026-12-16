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
#define GPIO_ALT0       4           /* GPFSEL encoding */

#define CLKT_DEFAULT    64          /* in SCL cycles; 160 us at 400 kHz */
#define FIFO_DEPTH      16

static volatile uint32_t *s_reg      = NULL;
static int      s_scl_hz    = 0;
static int      s_scl_slow_hz = 0;     /* SCL at the lowest core clock: deadline basis */
static int      s_core_hz   = 0;
static int      s_cdiv      = 0;
static int      s_clkt      = CLKT_DEFAULT;
static bool     s_unbound   = false;   /* did init unbind the kernel driver? */
static uint32_t s_last_s    = 0;       /* snapshot of S at the last failure, for diagnosis */

static inline uint64_t s_now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

/* SW deadline budget for a transaction.
 * nominal = (len+2 bytes, covering the address plus slack) * 10 bits / SCL
 * stretch = worst case, assuming every byte stretches to the CLKT limit
 * budget  = 2 * (nominal + stretch) + 300 us, with SCL at the lowest core
 * clock the firmware may set (the bottom of its range when config.txt does
 * not pin it). The 2x covers FIFO/resume overhead and a clock whose range
 * cannot be read. Normal transfers finish at nominal; this bound is only the
 * worst-case return time on failure, a few ms. */
static inline uint64_t s_budget_ns(int len)
{
    uint64_t bytes = (uint64_t)len + 2;
    uint64_t bits  = bytes * 10 + bytes * (uint64_t)s_clkt;
    return 2 * (bits * 1000000000ULL / (uint64_t)s_scl_slow_hz) + 300000ULL;
}

/* Error-path cleanup: abort the transfer in flight, clear the FIFO, clear the
 * latched status, then wait for the engine to return to idle. OOB-safe, with
 * bounded polling.
 *
 * The final wait is required (observed in practice): aborting a READ with
 * CLEAR makes the BSC state machine finish flushing NACK+STOP onto the wire as
 * it tidies up - the same behaviour the kernel's i2c-bcm2835.c describes in
 * its "Note about I2C_C_CLEAR on error" comment. Issuing the next ST before
 * that flush completes (TA=0) swallows the new transaction and it times out,
 * which is why scanning an empty bus produced EE on every address following a
 * NACK. A bounded 1 ms wait (a few byte times at 100 kHz) blocks that
 * contamination. */
static void s_fail_cleanup(uint32_t st_snapshot)
{
    s_last_s = st_snapshot;
    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)] = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;

    uint64_t dl = s_now_ns() + 1000000ULL;           /* 1 ms upper bound */
    while ((s_reg[REG_IDX(I2C_S)] & I2C_S_TA) && s_now_ns() < dl)
        ;
    /* final clear of bits that can re-latch during the flush */
    s_reg[REG_IDX(I2C_S)] = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
}

static void s_setup_xfer(uint8_t addr, int len)
{
    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)]    = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
    s_reg[REG_IDX(I2C_A)]    = addr;
    s_reg[REG_IDX(I2C_DLEN)] = (uint32_t)len;
}

static inline int s_drain_rx(uint8_t *buf, int got, int len)
{
    while (got < len && (s_reg[REG_IDX(I2C_S)] & I2C_S_RXD))
        buf[got++] = (uint8_t)(s_reg[REG_IDX(I2C_FIFO)] & 0xFF);
    return got;
}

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
            got = s_drain_rx(buf, got, len);   /* drain what remains after observing DONE */
            break;
        }
        if (s_now_ns() > deadline) {           /* upper deadline: never wait forever */
            s_fail_cleanup(st);
            return I2C1_ETIMEOUT;
        }
    }
    s_reg[REG_IDX(I2C_S)] = I2C_S_DONE;
    return (got == len) ? I2C1_OK : I2C1_ESHORT;
}

int i2c1_write(uint8_t addr, const uint8_t *buf, int len)
{
    /* len==0 (an address-only probe) is rejected: the BSC does not support
     * zero-length transfers and raises DONE without the address ever reaching
     * the wire, producing a phantom ACK. Scanning an empty bus showed
     * different addresses ACKing on each run. Probe with a 1-byte read. */
    if (!s_reg || addr > 0x7F || len < 1 || len > 0xFFFF || !buf)
        return I2C1_EPARAM;

    s_setup_xfer(addr, len);

    int sent = 0;
    while (sent < len && sent < FIFO_DEPTH)            /* prime the FIFO (up to 16) */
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
        if (s_now_ns() > deadline) {                   /* upper deadline */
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

    s_setup_xfer(addr, 1);
    s_reg[REG_IDX(I2C_FIFO)] = reg;
    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_ST;

    /* 2) Once the write has started (TA) and the register byte has left the
     * FIFO (TXE), overlapping a READ ST makes the controller emit a repeated
     * start with no STOP - the customary trick on the BCM BSC. Do not switch
     * on TA alone: TA is already set while the address byte is going out, so
     * the direction would change with the register byte still in the FIFO,
     * and that byte would be read back as RX instead of being sent (observed:
     * the first RX byte equalled the register value). Waiting for TXE means
     * the register byte has moved into the shifter and it is safe.
     * If DONE is already set (the write finished in the meantime) just carry
     * on - the bus sees P+S rather than Sr, which reads identically. NACK and
     * CLKT still return immediately here. */
    for (;;) {
        uint32_t st = s_reg[REG_IDX(I2C_S)];
        if (st & (I2C_S_CLKT | I2C_S_ERR)) {
            s_fail_cleanup(st);
            return (st & I2C_S_CLKT) ? I2C1_ECLKT : I2C1_ENACK;
        }
        if ((st & I2C_S_DONE) ||
            ((st & I2C_S_TA) && (st & I2C_S_TXE)))
            break;
        if (s_now_ns() > deadline) {                   /* upper deadline */
            s_fail_cleanup(st);
            return I2C1_ETIMEOUT;
        }
    }

    /* 3) Switch to reading with a repeated start. Any DONE left over from the
     * write phase is cleared here; the read's own DONE cannot arrive for at
     * least one byte time (tens of us), so nothing is cleared by mistake. */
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

/* =========================================================================
 * Split transfers (OOB-safe, no waiting): start, then poll on later cycles.
 * ========================================================================= */
enum { AS_IDLE = 0, AS_WRITE, AS_READ, AS_ABORT };
static int      s_as_state = AS_IDLE;
static int      s_as_len;
static uint64_t s_as_deadline;

/* An abort leaves the controller flushing NACK+STOP; a new ST before TA drops
 * would be swallowed (see s_fail_cleanup). Instead of waiting for it, report
 * busy until it is over. The abort itself is bounded by the controller: CLKT
 * ends any stretch, and the flush is a few byte times. */
static bool s_as_ready(void)
{
    if (s_as_state == AS_ABORT) {
        if (s_reg[REG_IDX(I2C_S)] & I2C_S_TA)
            return false;
        s_reg[REG_IDX(I2C_S)] = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
        s_as_state = AS_IDLE;
    }
    return s_as_state == AS_IDLE;
}

static void s_as_abort(uint32_t st)
{
    s_last_s = st;
    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)] = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
    s_as_state = AS_ABORT;
}

int i2c1_async_write(uint8_t addr, const uint8_t *buf, int len)
{
    if (!s_reg || addr > 0x7F || !buf || len < 1 || len > FIFO_DEPTH)
        return I2C1_EPARAM;
    if (!s_as_ready())
        return I2C1_BUSY;
    s_setup_xfer(addr, len);
    for (int i = 0; i < len; i++)
        s_reg[REG_IDX(I2C_FIFO)] = buf[i];
    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_ST;
    s_as_len = len;
    s_as_deadline = s_now_ns() + s_budget_ns(len);
    s_as_state = AS_WRITE;
    return I2C1_OK;
}

int i2c1_async_read(uint8_t addr, int len)
{
    if (!s_reg || addr > 0x7F || len < 1 || len > FIFO_DEPTH)
        return I2C1_EPARAM;
    if (!s_as_ready())
        return I2C1_BUSY;
    s_setup_xfer(addr, len);
    s_reg[REG_IDX(I2C_C)] = I2C_C_I2CEN | I2C_C_ST | I2C_C_READ;
    s_as_len = len;
    s_as_deadline = s_now_ns() + s_budget_ns(len);
    s_as_state = AS_READ;
    return I2C1_OK;
}

int i2c1_async_poll(uint8_t *rx)
{
    if (!s_reg)
        return I2C1_EPARAM;
    if (s_as_state == AS_ABORT)
        return s_as_ready() ? I2C1_EPARAM : I2C1_BUSY;
    if (s_as_state == AS_IDLE || (s_as_state == AS_READ && !rx))
        return I2C1_EPARAM;

    uint32_t st = s_reg[REG_IDX(I2C_S)];
    if (st & (I2C_S_CLKT | I2C_S_ERR)) {
        s_as_abort(st);
        return (st & I2C_S_CLKT) ? I2C1_ECLKT : I2C1_ENACK;
    }
    if (!(st & I2C_S_DONE)) {
        if (s_now_ns() > s_as_deadline) {
            s_as_abort(st);
            return I2C1_ETIMEOUT;
        }
        return I2C1_BUSY;
    }

    int ret = I2C1_OK;
    if (s_as_state == AS_READ) {
        int got = s_drain_rx(rx, 0, s_as_len);
        if (got != s_as_len)
            ret = I2C1_ESHORT;
    }
    s_reg[REG_IDX(I2C_S)] = I2C_S_DONE;
    s_as_state = AS_IDLE;
    return ret;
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
 * Bus recovery (OOB-safe): reclaim the pins as GPIO, then 9 SCL pulses + STOP.
 * Open-drain emulation: driving low = output (pre-cleared), release = input.
 * ========================================================================= */
static inline int s_sda_level(void)
{
    return (int)((pibase_get_gpio_reg()[REG_IDX(GPLEV0)] >> SDA_GPIO) & 1u);
}

int i2c1_bus_recover(void)
{
    if (!s_reg) return I2C1_EPARAM;

    /* discard the transfer in flight, then reclaim the pins */
    s_fail_cleanup(s_reg[REG_IDX(I2C_S)]);
    s_as_state = AS_IDLE;
    pibase_gpio_clear(SDA_GPIO);              /* pre-clear so switching to output drives low */
    pibase_gpio_clear(SCL_GPIO);
    pibase_gpio_set_mode_input(SDA_GPIO);     /* release SDA */
    pibase_gpio_set_mode_input(SCL_GPIO);     /* release SCL */
    pibase_busy_wait_ns(5000);

    /* Nine SCL pulses at about 100 kHz to clock out the unfinished byte the
     * slave is holding. Stops early once SDA is released. */
    for (int i = 0; i < 9 && !s_sda_level(); i++) {
        pibase_gpio_set_mode_output(SCL_GPIO);   /* SCL low */
        pibase_busy_wait_ns(5000);
        pibase_gpio_set_mode_input(SCL_GPIO);    /* SCL high (released) */
        pibase_busy_wait_ns(5000);
    }

    /* STOP: SDA low->high while SCL is high */
    pibase_gpio_set_mode_output(SDA_GPIO);       /* SDA low */
    pibase_busy_wait_ns(5000);
    pibase_gpio_set_mode_input(SDA_GPIO);        /* SDA high = STOP */
    pibase_busy_wait_ns(5000);

    int freed = s_sda_level();

    /* restore ALT0 */
    pibase_gpio_set_alt(SDA_GPIO, GPIO_ALT0);
    pibase_gpio_set_alt(SCL_GPIO, GPIO_ALT0);

    return freed ? I2C1_OK : I2C1_ESTUCK;
}

/* Unbind through sysfs if the kernel i2c-bcm2835 driver holds BSC1.
 * Returns 0 if it was not bound, 1 if it was unbound, -1 on failure. */
static int s_kernel_driver_unbind(void)
{
    char dev[24], path[96];
    snprintf(dev, sizeof(dev), "%08x.i2c",
             (unsigned)(pibase_phys_base_reg + PHYS_BSC1_OFS));
    snprintf(path, sizeof(path), "/sys/devices/platform/soc/%s/driver", dev);
    if (access(path, F_OK) != 0)
        return 0;                                 /* driver was not bound */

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
    if (fd < 0) return;                           /* module unloaded and such; ignore */
    if (write(fd, dev, strlen(dev)) < 0) { /* best-effort */ }
    close(fd);
}

int i2c1_init(int scl_hz, int core_hz)
{
    if (s_reg) return 0;
    if (scl_hz < 10000 || scl_hz > 1000000) {
        fprintf(stderr, "i2c1_init: scl_hz %d out of range (10k-1M)\n", scl_hz);
        return I2C1_EPARAM;
    }
    if (!pibase_get_gpio_reg()) {
        fprintf(stderr, "i2c1_init: init_pilib(PIBASE_INIT_NONE) first\n");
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

    PibaseCoreClock cc = { 0 };
    if (core_hz > 0) {
        s_core_hz = core_hz;
    } else {
        s_core_hz = pibase_core_clock_hz();
        pibase_core_clock(&cc);
    }

    /* CDIV must be even (the HW rounds odd values down). Round up to the next
     * even divider so SCL stays at or below scl_hz, as spi0 does. */
    int64_t cdiv = ((int64_t)s_core_hz + scl_hz - 1) / scl_hz;
    if (cdiv & 1)      cdiv++;
    if (cdiv < 2)      cdiv = 2;
    if (cdiv > 0xFFFE) cdiv = 0xFFFE;
    s_cdiv   = (int)cdiv;
    s_scl_hz = s_core_hz / s_cdiv;                /* the actual SCL */
    s_scl_slow_hz = ((cc.min_hz > 0 && cc.min_hz < s_core_hz) ? cc.min_hz
                                                              : s_core_hz) / s_cdiv;

    pibase_gpio_set_alt(SDA_GPIO, GPIO_ALT0);
    pibase_gpio_set_alt(SCL_GPIO, GPIO_ALT0);

    s_reg[REG_IDX(I2C_C)]    = I2C_C_I2CEN | I2C_C_CLEAR;
    s_reg[REG_IDX(I2C_S)]    = I2C_S_CLKT | I2C_S_ERR | I2C_S_DONE;
    s_reg[REG_IDX(I2C_DIV)]  = (uint32_t)s_cdiv;
    /* Data delay, same formula as the kernel driver: keeps FEDL/REDL < CDIV/2 */
    {
        uint32_t fedl = (uint32_t)(s_cdiv / 16); if (fedl < 1) fedl = 1;
        uint32_t redl = (uint32_t)(s_cdiv / 4);  if (redl < 1) redl = 1;
        s_reg[REG_IDX(I2C_DEL)] = (fedl << 16) | redl;
    }
    s_clkt = CLKT_DEFAULT;
    s_reg[REG_IDX(I2C_CLKT)] = (uint32_t)s_clkt;  /* enable the HW stretch limit */

    /* Pre-emptive bus recovery: if a previous run (including an abnormal exit)
     * left a slave mid-byte, the first transaction times out - observed in
     * practice. Start by tidying the slave state with 9 SCL pulses plus a
     * STOP, which costs about 200 us. */
    i2c1_bus_recover();

    printf("i2c1: init OK (BSC1 @%08x, GPIO%d/%d ALT0)\n"
           "  core=%dMHz cdiv=%d → SCL=%dkHz  CLKT=%d scl-cycles(%dus)\n",
           (unsigned)(pibase_phys_base_reg + PHYS_BSC1_OFS), SDA_GPIO, SCL_GPIO,
           s_core_hz / 1000000, s_cdiv, s_scl_hz / 1000,
           s_clkt, (int)((int64_t)s_clkt * 1000000 / s_scl_hz));
    if (cc.now_hz && cc.now_hz != s_core_hz)
        printf("  core clock not pinned and at %d MHz now: SCL=%dkHz until it moves\n",
               cc.now_hz / 1000000, cc.now_hz / s_cdiv / 1000);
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
