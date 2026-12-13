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

#include "pibase.h"
#include <time.h>

void pibase_busy_wait_ns(long ns)
{
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do {
        clock_gettime(CLOCK_MONOTONIC, &t1);
    } while ((t1.tv_sec - t0.tv_sec) * 1000000000L
             + (t1.tv_nsec - t0.tv_nsec) < ns);
}

uint32_t pibase_phys_base_reg;
int      pibase_clock_khz;

static bool             s_initialized = false;

static void            *s_dma_buf   = NULL;
static uint32_t         s_bus_addr  = 0;   /* bus address of s_dma_buf[0] */

static volatile uint32_t *s_dma_reg  = NULL;
static volatile uint32_t *s_gpio_reg = NULL;

PiVersion pibase_detect_version(void)
{
    FILE *fp = fopen(PROC_DEVICE_TREE_PATH, "r");
    if (!fp) fp = fopen(SYS_DEVICE_TREE_PATH, "r");
    if (!fp) return RP_NONE;

    char model[128] = {0};
    fread(model, 1, sizeof(model) - 1, fp);
    fclose(fp);

    if (strstr(model, MODEL_PI_4))        return RP_PI_4;
    if (strstr(model, MODEL_PI_3))        return RP_PI_3;
    if (strstr(model, MODEL_PI_2))        return RP_PI_2;
    if (strstr(model, MODEL_PI_ZERO_2_W)) return RP_PI_ZERO_2_W;
    if (strstr(model, MODEL_PI_ZERO))     return RP_PI_ZERO;
    if (strstr(model, MODEL_PI_1))        return RP_PI_1;
    return RP_UNKNOWN;
}

static void s_set_base_addresses(void)
{
    static const struct {
        PiVersion ver;
        uint32_t  base;
        int       clk_khz;
    } map[] = {
        { RP_PI_4,        BCM2711_BASE_REG, 375000 },
        { RP_PI_3,        BCM2837_BASE_REG, 250000 },
        { RP_PI_2,        BCM2837_BASE_REG, 250000 },
        { RP_PI_ZERO_2_W, BCM2837_BASE_REG, 250000 },
        { RP_PI_ZERO,     BCM2835_BASE_REG, 250000 },
        { RP_PI_1,        BCM2835_BASE_REG, 250000 },
    };

    PiVersion v = pibase_detect_version();
    for (size_t i = 0; i < sizeof(map) / sizeof(map[0]); ++i) {
        if (map[i].ver == v) {
            pibase_phys_base_reg = map[i].base;
            pibase_clock_khz     = map[i].clk_khz;
            return;
        }
    }
    fprintf(stderr, "pibase: unsupported Pi version %d\n", v);
}

/* Read a device-tree property as big-endian 32-bit cells. Returns the number
 * of cells read, or -1. */
static int s_read_dt_cells(const char *path, uint32_t *cells, int max_cells)
{
    uint8_t raw[256];
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;
    size_t n = fread(raw, 1, sizeof(raw), fp);
    fclose(fp);
    if (n == 0 || n % 4 != 0 || (int)(n / 4) > max_cells) return -1;
    for (size_t i = 0; i < n / 4; i++)
        cells[i] = ((uint32_t)raw[4 * i] << 24) | ((uint32_t)raw[4 * i + 1] << 16) |
                   ((uint32_t)raw[4 * i + 2] << 8) | raw[4 * i + 3];
    return (int)(n / 4);
}

static uint64_t s_cells_value(const uint32_t *cells, int count)
{
    uint64_t v = 0;
    for (int i = 0; i < count; i++)
        v = (v << 32) | cells[i];
    return v;
}

/* Translate a physical RAM range to the bus address the DMA engine must use,
 * through the /soc node's dma-ranges. The alias differs per SoC and kernel:
 * BCM2711 uses 0xC0000000 (no VC L2), while the Raspberry Pi kernel maps
 * BCM2835 RAM at 0x80000000 so DMA goes through the VC L2 the ARM also writes
 * through. A hard-coded 0xC0000000 bypasses that L2 on BCM2835 and the DMA
 * reads stale memory. */
static int s_phys_to_bus(uint64_t phys, uint64_t len, uint32_t *bus)
{
    uint32_t cells[64];
    if (s_read_dt_cells(DT_ROOT_ADDR_CELLS, cells, 1) != 1) return -1;
    int pc = (int)cells[0];
    if (s_read_dt_cells(DT_SOC_ADDR_CELLS, cells, 1) != 1) return -1;
    int cc = (int)cells[0];
    if (s_read_dt_cells(DT_SOC_SIZE_CELLS, cells, 1) != 1) return -1;
    int sc = (int)cells[0];
    if (pc < 1 || pc > 2 || cc < 1 || cc > 2 || sc < 1 || sc > 2) return -1;

    int n = s_read_dt_cells(DT_SOC_DMA_RANGES, cells, 64);
    int entry = cc + pc + sc;
    if (n < entry || n % entry != 0) return -1;

    for (int e = 0; e < n; e += entry) {
        uint64_t child  = s_cells_value(&cells[e], cc);
        uint64_t parent = s_cells_value(&cells[e + cc], pc);
        uint64_t size   = s_cells_value(&cells[e + cc + pc], sc);
        if (phys >= parent && phys + len <= parent + size) {
            uint64_t b = child + (phys - parent);
            if (b + len > 0x100000000ULL) return -1;
            *bus = (uint32_t)b;
            return 0;
        }
    }
    return -1;
}

static int s_init_dmabuf(void)
{
    int fd = open(DEVICE_PATH_NAME, O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("pibase: open(/dev/dma_buffer)");
        return -1;
    }

    s_dma_buf = mmap(NULL, DMA_BUF_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (s_dma_buf == MAP_FAILED) {
        perror("pibase: mmap(dma_buffer)");
        s_dma_buf = NULL;
        close(fd);
        return -1;
    }

    /* The driver copies a dma_addr_t, which is 8 bytes on arm64 and 4 bytes on
     * 32-bit ARM. Receive it in 64 bits so neither overruns the destination;
     * the zero upper half is correct for the 4-byte case (little-endian). */
    uint64_t phys = 0;
    if (ioctl(fd, DMA_BUF_IOCTL_GET_PHYS_ADDR, &phys) < 0) {
        perror("pibase: ioctl(GET_PHYS_ADDR)");
        munmap(s_dma_buf, DMA_BUF_SIZE);
        s_dma_buf = NULL;
        close(fd);
        return -1;
    }
    close(fd);

    if (s_phys_to_bus(phys, DMA_BUF_SIZE, &s_bus_addr) < 0) {
        fprintf(stderr, "pibase: no DMA bus address for phys 0x%llx "
                "(device tree %s)\n", (unsigned long long)phys, DT_SOC_DMA_RANGES);
        munmap(s_dma_buf, DMA_BUF_SIZE);
        s_dma_buf = NULL;
        return -1;
    }

    memset(s_dma_buf, 0, DMA_BUF_OWN_SIZE);
    return 0;
}

static void s_exit_dmabuf(void)
{
    if (s_dma_buf) {
        munmap(s_dma_buf, DMA_BUF_SIZE);
        s_dma_buf  = NULL;
    }
    s_bus_addr = 0;
}

static int s_map_registers(void)
{
#define MAP_OR_FAIL(ptr, addr) \
    do { \
        (ptr) = pibase_map_segment((uint32_t)(addr), PAGE_SIZE); \
        if (!(ptr)) { \
            fprintf(stderr, "pibase: mmap failed at 0x%08lX\n", \
                    (unsigned long)(addr)); \
            return -1; \
        } \
    } while (0)

    MAP_OR_FAIL(s_dma_reg,  PHYS_DMA_BASE);
    MAP_OR_FAIL(s_gpio_reg, PHYS_GPIO_BASE);

    return 0;
#undef MAP_OR_FAIL
}

static void s_unmap_registers(void)
{
    if (s_dma_reg)  { munmap((void *)s_dma_reg,  PAGE_SIZE); s_dma_reg  = NULL; }
    if (s_gpio_reg) { munmap((void *)s_gpio_reg, PAGE_SIZE); s_gpio_reg = NULL; }
}

bool pibase_has_dmabuf(void) { return s_dma_buf != NULL; }

uint32_t pibase_convert_to_bus_addr(void *ptr)
{
    if (!s_dma_buf) return 0;
    uintptr_t offset = (uintptr_t)ptr - (uintptr_t)s_dma_buf;
    return s_bus_addr + (uint32_t)offset;
}

void *pibase_get_spi_buf(void)  { return s_dma_buf ? (char *)s_dma_buf + SPI_BUF_OFFSET : NULL; }
void *pibase_get_pwm_buf(void)  { return s_dma_buf ? (char *)s_dma_buf + PWM_BUF_OFFSET : NULL; }

volatile uint32_t *pibase_get_dma_reg(void)  { return s_dma_reg;  }
volatile uint32_t *pibase_get_gpio_reg(void) { return s_gpio_reg; }

static volatile uint32_t *s_dma_chan(int ch)
{
    return (volatile uint32_t *)((uint8_t *)s_dma_reg + (ch * DMA_CHAN_STRIDE));
}

/* A rate attribute of a debugfs clock in Hz; 0 when it is missing, cannot be
 * read or is not a real rate (an unbounded clk_max_rate reads as ULONG_MAX). */
static long s_clk_attr_hz(const char *clk, const char *attr)
{
    char path[96];
    snprintf(path, sizeof(path), "/sys/kernel/debug/clk/%s/%s", clk, attr);
    int fd = open(path, O_RDONLY);
    if (fd < 0) return 0;
    char b[32] = { 0 };
    ssize_t n = read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0) return 0;
    unsigned long long hz = strtoull(b, NULL, 10);
    return (hz >= 1000000ULL && hz <= 2000000000ULL) ? (long)hz : 0;
}

void pibase_core_clock(PibaseCoreClock *c)
{
    memset(c, 0, sizeof(*c));
    c->now_hz = (int)s_clk_attr_hz("fw-clk-core", "clk_rate");
    if (c->now_hz) {
        c->min_hz   = (int)s_clk_attr_hz("fw-clk-core", "clk_min_rate");
        c->max_hz   = (int)s_clk_attr_hz("fw-clk-core", "clk_max_rate");
        c->pinned   = c->min_hz && c->min_hz == c->max_hz;
        c->basis_hz = (c->max_hz > c->now_hz) ? c->max_hz : c->now_hz;
        c->source   = "firmware";
        return;
    }
    c->basis_hz = (int)s_clk_attr_hz("vpu", "clk_rate");
    if (c->basis_hz) {
        c->source = "kernel";
        return;
    }
    c->basis_hz = (pibase_phys_base_reg == BCM2711_BASE_REG) ? 500000000 :
                  (pibase_phys_base_reg == BCM2837_BASE_REG) ? 400000000 :
                                                               250000000;
    c->source = "default";
}

int pibase_core_clock_hz(void)
{
    static bool s_warned = false;
    PibaseCoreClock c;
    pibase_core_clock(&c);
    if (s_warned)
        return c.basis_hz;
    s_warned = true;

    if (!strcmp(c.source, "firmware") && !c.pinned) {
        if (c.min_hz)
            fprintf(stderr,
                    "pibase: core clock not pinned (firmware %d-%d MHz, now %d MHz). "
                    "Dividers assume %d MHz, so SPI and I2C run at or below their "
                    "targets, at %d%% of them while the clock is at %d MHz. Pin it in "
                    "config.txt: core_freq_min equal to core_freq, or force_turbo=1\n",
                    c.min_hz / 1000000, c.max_hz / 1000000, c.now_hz / 1000000,
                    c.basis_hz / 1000000,
                    (int)(100LL * c.min_hz / c.basis_hz), c.min_hz / 1000000);
        else
            fprintf(stderr,
                    "pibase: core clock range unknown (firmware now %d MHz); "
                    "dividers assume %d MHz and may be off if the firmware moves it\n",
                    c.now_hz / 1000000, c.basis_hz / 1000000);
    } else if (!strcmp(c.source, "kernel")) {
        fprintf(stderr,
                "pibase: firmware core clock unreadable; using the kernel's vpu "
                "value %d MHz, which is computed once at boot and misses later "
                "firmware changes\n", c.basis_hz / 1000000);
    } else if (!strcmp(c.source, "default")) {
        fprintf(stderr, "pibase: cannot read the core clock, assuming %d MHz\n",
                c.basis_hz / 1000000);
    }
    return c.basis_hz;
}

bool pibase_dma_ch_usable(int ch)
{
    uint32_t mask;
    if (s_read_dt_cells(DT_DMA_CHANNEL_MASK, &mask, 1) != 1 &&
        s_read_dt_cells(DT_DMA_CHANNEL_MASK_OLD, &mask, 1) != 1)
        return true;
    return ch >= 0 && ch < 32 && (mask & (1u << ch)) != 0;
}

void pibase_dma_enable_ch(int ch)
{
    s_dma_reg[REG_IDX(DMA_ENABLE)] |= (1u << ch);
    usleep(10);
}

void pibase_dma_reset_ch(int ch)
{
    volatile uint32_t *c = s_dma_chan(ch);
    c[REG_IDX(DMA_CS)] = DMA_CS_RESET;
    pibase_busy_wait_ns(10000);
    c[REG_IDX(DMA_CS)] = 0;
}

void pibase_dma_start_ch(int ch, uint32_t cb_bus_addr)
{
    volatile uint32_t *c = s_dma_chan(ch);
    pibase_dma_wmb();
    c[REG_IDX(DMA_CB_AD)] = cb_bus_addr;
    c[REG_IDX(DMA_CS)]    = DMA_CS_ACTIVE | DMA_CS_END;
}

int pibase_dma_wait_ch(int ch, int timeout_us)
{
    volatile uint32_t *c = s_dma_chan(ch);
    while ((c[REG_IDX(DMA_CS)] & DMA_CS_ACTIVE) && timeout_us > 0) {
        usleep(1);
        timeout_us--;
    }
    pibase_dma_rmb();
    if (c[REG_IDX(DMA_CS)] & DMA_CS_ERROR) {
        fprintf(stderr, "pibase: DMA ch%d error  CS=0x%08X  DEBUG=0x%08X\n",
                ch,
                (unsigned)c[REG_IDX(DMA_CS)],
                (unsigned)c[REG_IDX(DMA_DEBUG)]);
        return -1;
    }
    return (timeout_us > 0) ? 0 : -2;
}

/* Pure register reads — no syscall, safe in OOB context */
int pibase_dma_active_ch(int ch)
{
    uint32_t cs = s_dma_chan(ch)[REG_IDX(DMA_CS)];
    pibase_dma_rmb();
    return (cs & DMA_CS_ACTIVE) ? 1 : 0;
}

int pibase_dma_error_ch(int ch)
{
    uint32_t cs = s_dma_chan(ch)[REG_IDX(DMA_CS)];
    pibase_dma_rmb();
    return (cs & DMA_CS_ERROR) ? 1 : 0;
}

void pibase_gpio_set_mode_input(int gpio)
{
    int fsel  = gpio / 10;
    int shift = (gpio % 10) * 3;
    s_gpio_reg[fsel] &= ~(7u << shift);
}

void pibase_gpio_set_mode_output(int gpio)
{
    int fsel  = gpio / 10;
    int shift = (gpio % 10) * 3;
    s_gpio_reg[fsel]  = (s_gpio_reg[fsel] & ~(7u << shift)) | (1u << shift);
}

void pibase_gpio_set_alt(int gpio, uint32_t alt)
{
    int fsel  = gpio / 10;
    int shift = (gpio % 10) * 3;
    uint32_t v = s_gpio_reg[fsel];
    v &= ~(0x7u << shift);
    v |=  ( alt  << shift);
    s_gpio_reg[fsel] = v;
}

void pibase_gpio_set(int gpio)
{
    s_gpio_reg[REG_IDX(GPSET0)] = 1u << gpio;
}

void pibase_gpio_clear(int gpio)
{
    s_gpio_reg[REG_IDX(GPCLR0)] = 1u << gpio;
}

void pibase_gpio_clear_mask(uint32_t mask)
{
    s_gpio_reg[REG_IDX(GPCLR0)] = mask;
}

int init_pilib(uint32_t flags)
{
    if (!s_initialized) {
        s_set_base_addresses();
        if (s_map_registers() < 0) return -1;
        s_initialized = true;
    }

    /* A process may start with registers only and need the DMA buffer later
     * (e.g. it brought up i2c1 first and now adds pwm). Map it on demand. */
    if ((flags & PIBASE_INIT_DMABUF) && !s_dma_buf) {
        if (s_init_dmabuf() < 0) return -1;
    }
    return 0;
}

void exit_pilib(void)
{
    if (!s_initialized) return;
    s_unmap_registers();
    s_exit_dmabuf();
    s_initialized = false;
}
