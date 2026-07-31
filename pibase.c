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

/* =========================================================================
 * pibase_busy_wait_ns — syscall 없는 busy-wait (>= ns 보장)
 *
 * clock_gettime(CLOCK_MONOTONIC) 은 aarch64 에서 vDSO 로 처리되어 커널 진입이
 * 없으므로, EVL OOB 스레드에서 호출해도 in-band 로 강등(relax)되지 않는다.
 * usleep/nanosleep 은 in-band syscall 이라 OOB 스레드를 매번 relax 시키므로
 * (주기적 ms 단위 지연/타이머 오버런 유발) 짧은 하드웨어 세틀 대기에는 이 함수를
 * 쓴다. CPU 주파수와 무관하게 항상 실제 경과시간 >= ns 를 보장한다.
 * ========================================================================= */
void pibase_busy_wait_ns(long ns)
{
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    do {
        clock_gettime(CLOCK_MONOTONIC, &t1);
    } while ((t1.tv_sec - t0.tv_sec) * 1000000000L
             + (t1.tv_nsec - t0.tv_nsec) < ns);
}

/* =========================================================================
 * Shared Runtime State (extern in pibase.h)
 * ========================================================================= */
uint32_t pibase_phys_base_reg;
int      pibase_clock_khz;

/* =========================================================================
 * File-scope State
 * ========================================================================= */
static bool             s_initialized = false;

/* DMA buffer */
static void            *s_dma_buf   = NULL;
static uint32_t         s_phys_addr = 0;

/* Peripheral register maps shared by all modules */
static volatile uint32_t *s_dma_reg  = NULL;
static volatile uint32_t *s_gpio_reg = NULL;

/* =========================================================================
 * Pi Version Detection
 * ========================================================================= */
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

/* =========================================================================
 * DMA Buffer
 * ========================================================================= */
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
        close(fd);
        return -1;
    }

    if (ioctl(fd, DMA_BUF_IOCTL_GET_PHYS_ADDR, &s_phys_addr) < 0) {
        perror("pibase: ioctl(GET_PHYS_ADDR)");
        close(fd);
        return -1;
    }

    close(fd);
    memset(s_dma_buf, 0, DMA_BUF_SIZE);
    return 0;
}

static void s_exit_dmabuf(void)
{
    if (s_dma_buf) {
        munmap(s_dma_buf, DMA_BUF_SIZE);
        s_dma_buf  = NULL;
    }
    s_phys_addr = 0;
}

/* =========================================================================
 * Peripheral Register Mapping (DMA + GPIO only — shared by all modules)
 * ========================================================================= */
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

/* =========================================================================
 * Public Accessors
 * ========================================================================= */
uint32_t pibase_convert_to_bus_addr(void *ptr)
{
    uintptr_t offset = (uintptr_t)ptr - (uintptr_t)s_dma_buf;
    return (uint32_t)((s_phys_addr + offset) | 0xC0000000u);
}

void *pibase_get_spi_buf(void)  { return (char *)s_dma_buf + SPI_BUF_OFFSET; }
void *pibase_get_pwm_buf(void)  { return (char *)s_dma_buf + PWM_BUF_OFFSET; }

volatile uint32_t *pibase_get_dma_reg(void)  { return s_dma_reg;  }
volatile uint32_t *pibase_get_gpio_reg(void) { return s_gpio_reg; }

/* =========================================================================
 * DMA Channel Helpers
 * ========================================================================= */
static volatile uint32_t *s_dma_chan(int ch)
{
    return (volatile uint32_t *)((uint8_t *)s_dma_reg + (ch * DMA_CHAN_STRIDE));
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
    pibase_busy_wait_ns(10000);   /* ~10us 세틀. usleep 과 달리 OOB-safe(no relax) */
    c[REG_IDX(DMA_CS)] = 0;
}

void pibase_dma_start_ch(int ch, uint32_t cb_bus_addr)
{
    volatile uint32_t *c = s_dma_chan(ch);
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
    return (s_dma_chan(ch)[REG_IDX(DMA_CS)] & DMA_CS_ACTIVE) ? 1 : 0;
}

int pibase_dma_error_ch(int ch)
{
    return (s_dma_chan(ch)[REG_IDX(DMA_CS)] & DMA_CS_ERROR) ? 1 : 0;
}

/* =========================================================================
 * GPIO Helpers
 * ========================================================================= */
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

/* =========================================================================
 * init_pilib / exit_pilib
 * ========================================================================= */
int init_pilib(void)
{
    if (s_initialized) return 0;

    s_set_base_addresses();

    if (s_map_registers() < 0)  return -1;
    if (s_init_dmabuf()   < 0) { s_unmap_registers(); return -1; }

    s_initialized = true;
    return 0;
}

void exit_pilib(void)
{
    if (!s_initialized) return;
    s_unmap_registers();
    s_exit_dmabuf();
    s_initialized = false;
}
