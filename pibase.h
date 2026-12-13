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

#ifndef PIBASE_H
#define PIBASE_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/ioctl.h>

#define BUS_BASE_REG        0x7E000000UL

#define BCM2835_BASE_REG    0x20000000UL  // Pi 1, Pi Zero
#define BCM2837_BASE_REG    0x3F000000UL  // Pi 2, Pi 3, Pi Zero 2 W
#define BCM2711_BASE_REG    0xFE000000UL  // Pi 4

#define PHYS_DMA_BASE       (pibase_phys_base_reg + 0x007000UL)
#define PHYS_CLOCK_BASE     (pibase_phys_base_reg + 0x101000UL)
#define PHYS_GPIO_BASE      (pibase_phys_base_reg + 0x200000UL)
#define PHYS_SPI0_BASE      (pibase_phys_base_reg + 0x204000UL)
#define PHYS_PWM_BASE       (pibase_phys_base_reg + 0x20C000UL)

/* Bus addresses written into DMA control blocks */
#define BUS_GPIO_BASE       (BUS_BASE_REG + 0x200000UL)
#define BUS_SPI0_BASE       (BUS_BASE_REG + 0x204000UL)
#define BUS_SPI0_FIFO       (BUS_SPI0_BASE + 0x04UL)
#define BUS_PWM_BASE        (BUS_BASE_REG + 0x20C000UL)

#define PAGE_SIZE   0x1000
#define MILLION     1000000
#define REG_IDX(x)  ((x) / 4)

#define PROC_DEVICE_TREE_PATH   "/proc/device-tree/model"
#define SYS_DEVICE_TREE_PATH    "/sys/firmware/devicetree/base/model"

/* Device-tree properties used to derive DMA bus addresses and channel ownership */
#define DT_ROOT_ADDR_CELLS      "/proc/device-tree/#address-cells"
#define DT_SOC_ADDR_CELLS       "/proc/device-tree/soc/#address-cells"
#define DT_SOC_SIZE_CELLS       "/proc/device-tree/soc/#size-cells"
#define DT_SOC_DMA_RANGES       "/proc/device-tree/soc/dma-ranges"
#define DT_DMA_CHANNEL_MASK     "/proc/device-tree/soc/dma-controller@7e007000/brcm,dma-channel-mask"
#define DT_DMA_CHANNEL_MASK_OLD "/proc/device-tree/soc/dma@7e007000/brcm,dma-channel-mask"

#define MODEL_PI_4          "Raspberry Pi 4"
#define MODEL_PI_3          "Raspberry Pi 3"
#define MODEL_PI_2          "Raspberry Pi 2"
#define MODEL_PI_ZERO_2_W   "Raspberry Pi Zero 2 W"
#define MODEL_PI_ZERO       "Raspberry Pi Zero"
#define MODEL_PI_1          "Raspberry Pi"

/* =========================================================================
 * DMA Buffer Device
 * =========================================================================
 * The /dev/dma_buffer kernel module allocates PAGE_SIZE * 256 = 1 MB of
 * physically contiguous, coherent DMA memory.
 *
 * Layout within that 1 MB buffer:
 *
 *   [0x000000, 0x001000)  SPI region   (first PAGE_SIZE = 4 KB)
 *   [0x001000, 0x0F0000)  PWM region   (956 KB)
 *   [0x0F0000, 0x100000)  reserved tail (64 KB): bidirectional DShot of the
 *                         pi-dshot library (its DSHOT_DMA_BUF_BYTES). pi-lib
 *                         never writes here, init_pilib() included, so the
 *                         two may initialise in either order.
 *
 * Worst-case PWM usage with CB_MAX = 6000: ~703 KB < 956 KB  ✓
 * SPI usage:                                        ~580 B  < 4 KB   ✓
 * ========================================================================= */
#define DEVICE_PATH_NAME            "/dev/dma_buffer"
#define DMA_BUF_IOCTL_GET_PHYS_ADDR _IOR(0xF0, 1, uint32_t)
#define DMA_BUF_SIZE                (PAGE_SIZE * 256)   // 1 MB — matches driver

#define SPI_BUF_OFFSET  0
#define PWM_BUF_OFFSET  PAGE_SIZE
#define DMA_BUF_RESERVED_TAIL  0x10000                         /* pi-dshot, see above */
#define DMA_BUF_OWN_SIZE       (DMA_BUF_SIZE - DMA_BUF_RESERVED_TAIL)

/* byte offset from DMA channel base */
#define DMA_CS          0x00
#define DMA_CB_AD       0x04
#define DMA_TI          0x08
#define DMA_SRCE_AD     0x0C
#define DMA_DEST_AD     0x10
#define DMA_TXFR_LEN    0x14
#define DMA_STRIDE      0x18
#define DMA_NEXT_CB     0x1C
#define DMA_DEBUG       0x20
#define DMA_ENABLE      0xFF0

#define DMA_CHAN_STRIDE  0x100

/* DMA CS register bits */
#define DMA_CS_RESET    (1u << 31)
#define DMA_CS_END      (1u << 1)
#define DMA_CS_ACTIVE   (1u << 0)
#define DMA_CS_ERROR    (1u << 8)

/* byte offset from GPIO base */
#define GPFSEL0     0x00
#define GPFSEL1     0x04
#define GPFSEL2     0x08
#define GPFSEL3     0x0C
#define GPFSEL4     0x10
#define GPFSEL5     0x14
#define GPSET0      0x1C
#define GPSET1      0x20
#define GPCLR0      0x28
#define GPCLR1      0x2C
#define GPLEV0      0x34
#define GPLEV1      0x38

typedef enum {
    RP_NONE = 0,
    RP_UNKNOWN,
    RP_PI_1,
    RP_PI_2,
    RP_PI_3,
    RP_PI_4,
    RP_PI_ZERO,
    RP_PI_ZERO_2_W
} PiVersion;

/* DMA Control Block — must be 32-byte aligned per BCM datasheet */
typedef struct {
    uint32_t ti;
    uint32_t srce_ad;
    uint32_t dest_ad;
    uint32_t txfr_len;
    uint32_t stride;
    uint32_t next_cb;
    uint32_t debug;
    uint32_t unused;
} DMA_CB __attribute__((aligned(32)));

/* The PHYS_* macros resolve against this at runtime; defined in pibase.c. */
extern uint32_t pibase_phys_base_reg;
extern int      pibase_clock_khz;

/* init_pilib() flags — bring up only what is needed.
 *   PIBASE_INIT_NONE   : GPIO/DMA register maps only. /dev/dma_buffer is never
 *                        opened, so this works without the dma-buffer kernel
 *                        module (used by i2c1 and spi1).
 *   PIBASE_INIT_DMABUF : additionally maps /dev/dma_buffer. Required by
 *                        pwm/dshot and spi0, which push waveforms and payloads
 *                        through DMA.
 * Requesting DMABUF after a NONE init maps the buffer at that point. */
#define PIBASE_INIT_NONE    0u
#define PIBASE_INIT_DMABUF  (1u << 0)

/* Must be called before init_pwm_module()/init_spi_module(). 0 / -1. */
int  init_pilib(uint32_t flags);

/* Whether the DMA buffer is mapped; false when initialised without DMABUF. */
bool pibase_has_dmabuf(void);

/* Call after every module has been shut down. */
void exit_pilib(void);

/* The three below are only meaningful after a PIBASE_INIT_DMABUF init;
 * otherwise they return 0 / NULL respectively.
 * The bus address comes from the device tree's /soc dma-ranges, so it carries
 * the alias the running kernel uses for DMA on this SoC. */
uint32_t pibase_convert_to_bus_addr(void *ptr);
void *pibase_get_spi_buf(void);
void *pibase_get_pwm_buf(void);
volatile uint32_t *pibase_get_dma_reg(void);
volatile uint32_t *pibase_get_gpio_reg(void);

/* Busy-wait at least `ns` without sleeping, so an EVL OOB thread can call it
 * without being demoted in-band. clock_gettime is a vDSO read on aarch64 and
 * ARMv7; ARMv6 has no vDSO and the call becomes a syscall, which the EVL core
 * serves out-of-band. Use this instead of usleep() on OOB-reachable paths. */
void pibase_busy_wait_ns(long ns);

/* Core (VPU) clock in Hz: the clock SPI0, the BSC (I2C) blocks and the AUX
 * SPI divide. Call after init_pilib().
 *
 * The firmware sets this clock, and it moves unless config.txt pins it. With
 * no cpufreq driver asking for turbo, a Zero 2 W runs 400 MHz for the first
 * 60 s after boot (initial_turbo) and core_freq_min (250 MHz) after that; a
 * Pi 4 sits anywhere in 200-500 MHz. The kernel clock tree ("vpu",
 * "aux_spi1") is computed once at boot and does not follow these changes, so
 * it is not used while the firmware's value can be read: this reads
 * /sys/kernel/debug/clk/fw-clk-core, which asks the firmware on every read
 * (root, debugfs mounted).
 *
 * Returns the clock to derive dividers from. When the firmware's range is a
 * single value (pinned: core_freq_min equal to core_freq, or force_turbo=1)
 * that is the clock, and dividers hit their targets. When it is a range the
 * clock can change under a running program, so this returns the top of the
 * range - a divider then never runs a device above its target, and runs it at
 * (clock now / top) of the target - and warns once on stderr. When the
 * firmware's value cannot be read it falls back to the kernel's "vpu" value
 * and then a per-model default (Pi4 500M / Pi3 and Zero2W 400M / older 250M),
 * with a warning. */
int pibase_core_clock_hz(void);

/* What pibase_core_clock_hz() decided from, for callers that report the bus
 * rate a divider gives now (now_hz / divider). The firmware fields are 0 when
 * they cannot be read. */
typedef struct {
    int         basis_hz;  /* = pibase_core_clock_hz() */
    int         now_hz;    /* firmware's current rate */
    int         min_hz;    /* firmware's range */
    int         max_hz;
    bool        pinned;    /* min_hz == max_hz: the clock cannot move */
    const char *source;    /* "firmware", "kernel" or "default" */
} PibaseCoreClock;
void pibase_core_clock(PibaseCoreClock *c);

/* Whether DMA channel `ch` may be driven from here. The firmware leaves the
 * channels in the device tree's brcm,dma-channel-mask to the OS and keeps the
 * rest (on BCM2835/2837 that includes 6 and 7). True when the mask cannot be
 * read, e.g. on a non-Raspberry Pi device tree. */
bool pibase_dma_ch_usable(int ch);

/* /dev/dma_buffer is Normal non-cacheable memory to the CPU and the DMA
 * registers are Device memory, and the CPU keeps no order between the two.
 * With nothing before a start, a channel ran a control block as it was before
 * the CPU's last store to it: in 0.08-0.19 % of starts on a Zero 2 W, and in up
 * to 97 % on a Pi 4 under memory load with 64 stores before. With nothing after
 * a channel was seen to have ended, a Pi 4 under load read a word the DMA had
 * just stored as it was before, in 0.9 % of reads (2026-12-08). These are the
 * barriers of Linux's writel() and readl(). pibase_dma_start_ch() and the
 * status reads below have them; call pibase_dma_wmb() yourself before writing
 * a channel's CB_AD or CS directly, and before linking a new chain into one
 * the DMA is running. */
static inline void pibase_dma_wmb(void)
{
#if defined(__aarch64__)
    __asm__ volatile("dmb oshst" ::: "memory");
#elif defined(__ARM_ARCH) && __ARM_ARCH >= 7
    __asm__ volatile("dsb st" ::: "memory");
#elif defined(__arm__)
    __asm__ volatile("mcr p15, 0, %0, c7, c10, 4" :: "r"(0) : "memory");
#else
    __sync_synchronize();
#endif
}

static inline void pibase_dma_rmb(void)
{
#if defined(__aarch64__)
    __asm__ volatile("dmb oshld" ::: "memory");
#elif defined(__ARM_ARCH) && __ARM_ARCH >= 7
    __asm__ volatile("dsb sy" ::: "memory");
#elif defined(__arm__)
    __asm__ volatile("mcr p15, 0, %0, c7, c10, 4" :: "r"(0) : "memory");
#else
    __sync_synchronize();
#endif
}

void pibase_dma_enable_ch(int ch);
void pibase_dma_reset_ch(int ch);

/* Starts with pibase_dma_wmb(): the control blocks and data stored before the
 * call are what the channel runs. */
void pibase_dma_start_ch(int ch, uint32_t cb_bus_addr);

/* Uses usleep() — NOT safe in OOB context. 0 / -1 (error) / -2 (timeout).
 * This and the two reads below end with pibase_dma_rmb(): once they report a
 * channel ended, reads of what it stored return the new data. */
int  pibase_dma_wait_ch(int ch, int timeout_us);

/* Pure register reads — OOB-safe. */
int  pibase_dma_active_ch(int ch);
int  pibase_dma_error_ch(int ch);

void pibase_gpio_set_mode_input(int gpio);
void pibase_gpio_set_mode_output(int gpio);
void pibase_gpio_set_alt(int gpio, uint32_t alt);
void pibase_gpio_set(int gpio);
void pibase_gpio_clear(int gpio);
void pibase_gpio_clear_mask(uint32_t mask);

PiVersion pibase_detect_version(void);

#ifdef __cplusplus
extern "C" {
#endif

static inline void *pibase_map_segment(uint32_t addr, size_t size)
{
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("/dev/mem open error"); return NULL; }
    void *ptr = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr);
    close(fd);
    return (ptr == MAP_FAILED ? NULL : ptr);
}

#ifdef __cplusplus
}
#endif

#endif /* PIBASE_H */
