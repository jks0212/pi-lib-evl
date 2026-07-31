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

/* =========================================================================
 * Raspberry Pi Physical Base Addresses
 * ========================================================================= */
#define BUS_BASE_REG        0x7E000000UL

#define BCM2835_BASE_REG    0x20000000UL  // Pi 1, Pi Zero
#define BCM2837_BASE_REG    0x3F000000UL  // Pi 2, Pi 3, Pi Zero 2 W
#define BCM2711_BASE_REG    0xFE000000UL  // Pi 4

/* Peripheral physical addresses — resolved at runtime via pibase_phys_base_reg */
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

/* =========================================================================
 * Common Constants
 * ========================================================================= */
#define PAGE_SIZE   0x1000
#define MILLION     1000000
#define REG_IDX(x)  ((x) / 4)

/* =========================================================================
 * Device Tree Paths
 * ========================================================================= */
#define PROC_DEVICE_TREE_PATH   "/proc/device-tree/model"
#define SYS_DEVICE_TREE_PATH    "/sys/firmware/devicetree/base/model"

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
 *   [0x001000, 0x100000)  PWM region   (remaining 1020 KB)
 *
 * Worst-case PWM usage with CB_MAX = 6000: ~703 KB < 1020 KB  ✓
 * SPI usage:                                        ~580 B  < 4 KB   ✓
 * ========================================================================= */
#define DEVICE_PATH_NAME            "/dev/dma_buffer"
#define DMA_BUF_IOCTL_GET_PHYS_ADDR _IOR(0xF0, 1, uint32_t)
#define DMA_BUF_SIZE                (PAGE_SIZE * 256)   // 1 MB — matches driver

#define SPI_BUF_OFFSET  0           // SPI region starts at byte 0
#define PWM_BUF_OFFSET  PAGE_SIZE   // PWM region starts at byte 4096

/* =========================================================================
 * DMA Register Offsets (byte offset from DMA channel base)
 * ========================================================================= */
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

#define DMA_CHAN_STRIDE  0x100      // byte offset between DMA channel registers

/* DMA CS register bits */
#define DMA_CS_RESET    (1u << 31)
#define DMA_CS_END      (1u << 1)
#define DMA_CS_ACTIVE   (1u << 0)
#define DMA_CS_ERROR    (1u << 8)

/* =========================================================================
 * GPIO Register Offsets (byte offset from GPIO base)
 * ========================================================================= */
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

/* =========================================================================
 * Types
 * ========================================================================= */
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

/* =========================================================================
 * Shared Runtime State (extern — defined in pibase.c)
 *
 * Sub-modules (pwm, spi) read pibase_phys_base_reg to resolve
 * the PHYS_* address macros at runtime.
 * ========================================================================= */
extern uint32_t pibase_phys_base_reg;
extern int      pibase_clock_khz;

/* =========================================================================
 * pibase Public API
 * ========================================================================= */

/*
 * init_pilib — one-time common initialisation.
 *   Maps /dev/mem peripherals shared by all modules (DMA, GPIO).
 *   Allocates the DMA buffer via /dev/dma_buffer.
 *   Must be called before init_pwm_module() or init_spi_module().
 *
 * Returns 0 on success, -1 on error.
 */
int  init_pilib(void);

/* Release all resources acquired by init_pilib(). Call after all modules. */
void exit_pilib(void);

/* Convert a virtual pointer inside the DMA buffer to its 32-bit bus address. */
uint32_t pibase_convert_to_bus_addr(void *ptr);

/* Return base pointer of the SPI region within the DMA buffer. */
void *pibase_get_spi_buf(void);

/* Return base pointer of the PWM region within the DMA buffer. */
void *pibase_get_pwm_buf(void);

/* Return pointer to the mapped DMA register block. */
volatile uint32_t *pibase_get_dma_reg(void);

/* Return pointer to the mapped GPIO register block. */
volatile uint32_t *pibase_get_gpio_reg(void);

/*
 * DMA channel helpers used by pwm and spi.
 *   pibase_dma_enable_ch  — set the global DMA_ENABLE bit for the channel.
 *   pibase_dma_reset_ch   — assert reset, wait, clear.
 *   pibase_dma_start_ch   — load CB address and set ACTIVE.
 *   pibase_dma_wait_ch    — spin until done; returns 0, -1 (error), -2 (timeout).
 *                           Uses usleep() — NOT safe in OOB context.
 *   pibase_dma_active_ch  — returns 1 if channel is still running, 0 if done.
 *                           Pure register read — safe in OOB context.
 *   pibase_dma_error_ch   — returns 1 if channel has an error flag set.
 *                           Pure register read — safe in OOB context.
 */
/* Busy-wait at least `ns` nanoseconds without any syscall (clock_gettime is a
 * vDSO read on aarch64), so it is safe to call from an EVL OOB thread without
 * triggering an in-band switch. Use instead of usleep() in OOB-reachable paths. */
void pibase_busy_wait_ns(long ns);

void pibase_dma_enable_ch(int ch);
void pibase_dma_reset_ch(int ch);
void pibase_dma_start_ch(int ch, uint32_t cb_bus_addr);
int  pibase_dma_wait_ch(int ch, int timeout_us);
int  pibase_dma_active_ch(int ch);
int  pibase_dma_error_ch(int ch);

/*
 * GPIO helpers
 *   pibase_gpio_set_mode_input  — set GPFSEL to input (000).
 *   pibase_gpio_set_mode_output — set GPFSEL to output (001).
 *   pibase_gpio_set_alt         — set GPFSEL to ALT function.
 *   pibase_gpio_set             — write GPSET0.
 *   pibase_gpio_clear           — write GPCLR0.
 *   pibase_gpio_clear_mask      — write a bitmask to GPCLR0.
 */
void pibase_gpio_set_mode_input(int gpio);
void pibase_gpio_set_mode_output(int gpio);
void pibase_gpio_set_alt(int gpio, uint32_t alt);
void pibase_gpio_set(int gpio);
void pibase_gpio_clear(int gpio);
void pibase_gpio_clear_mask(uint32_t mask);

/* Pi version queries */
PiVersion pibase_detect_version(void);

/* =========================================================================
 * Inline helper: map a physical address range into user space
 * ========================================================================= */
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
