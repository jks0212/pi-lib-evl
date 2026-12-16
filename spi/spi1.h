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

#ifndef SPI1_H
#define SPI1_H

#include "pibase.h"

/* =========================================================================
 * spi1 — multi-device driver for AUX SPI1 (the channel the Raspberry Pi GPIO
 * ALT table calls "SPI1", GPIO16-21). Separate file and separate hardware
 * block from SPI0 (spi0.c).
 *
 * ! Naming trap: the Broadcom register documentation (and Linux
 *   drivers/spi/spi-bcm2835aux.c) calls this channel "AUX_SPI0" internally.
 *   It is the very channel the Raspberry Pi GPIO ALT function table names
 *   "SPI1". The macros and functions here follow the Pi name. The third AUX
 *   channel (Broadcom "AUX_SPI1" = Pi "SPI2") is not exposed on the 40-pin
 *   header and is not handled.
 *
 * Why hardware CS is not used: the native CS field in CNTL0 and CSHIGH in
 * CNTL1 can select up to three devices automatically, but even the Linux
 * mainline driver states it uses GPIO-type chip selects only and leaves the
 * hardware CS fields alone, apparently to avoid known timing and reliability
 * issues. This driver makes the same choice: CS is driven low/high directly as
 * plain GPIO (inside spi1_transfer), and only SCK/MOSI/MISO switch to ALT4.
 *
 * Pin assignment (ALT4):
 *   GPIO16 = SPI1_CE2_N   GPIO17 = SPI1_CE1_N   GPIO18 = SPI1_CE0_N
 *     -> native CE is unused; pins serving as CS stay plain GPIO outputs.
 *   GPIO19 = SPI1_MISO  -> ALT4
 *   GPIO20 = SPI1_MOSI  -> ALT4
 *   GPIO21 = SPI1_SCLK  -> ALT4
 *
 * No DMA buffer is used, so init_pilib(PIBASE_INIT_NONE) is enough - this
 * works without the dma-buffer kernel module.
 *
 * Usage
 *   spi1_init(0);                                // once, AUXENB + ALT4(19-21), core clock
 *   int slot = spi1_add_device(&(Spi1DevCfg){
 *       .cs_gpio = 18, .cpol = false, .speed_hz = 8000000 });
 *   spi1_transfer(slot, tx, rx, len);
 *
 * Register offsets and bitfields follow Linux drivers/spi/spi-bcm2835aux.c.
 * ========================================================================= */

/* ---- AUX block base + registers (word index, offset = index*4) --------- */
#define PHYS_AUX_BASE     (pibase_phys_base_reg + 0x215000UL)

#define AUX_ENABLES       1    // 0x04 - bit0=miniUART bit1=this channel("SPI1") bit2=SPI2(unused)
#define AUX_SPI1_CNTL0    32   // 0x80
#define AUX_SPI1_CNTL1    33   // 0x84
#define AUX_SPI1_STAT     34   // 0x88
#define AUX_SPI1_PEEK     35   // 0x8C
#define AUX_SPI1_IO       40   // 0xA0 - write kicks TX, read returns RX (fixed width, low byte)
#define AUX_SPI1_TXHOLD   44   // 0xB0 - unused; it holds for native CS, and we drive CS via GPIO

#define AUX_ENABLES_SPI1    0x00000002u  /* enable bit for this channel */

/* CNTL0 bits (from linux spi-bcm2835aux.c BCM2835_AUX_SPI_CNTL0_*) */
#define CNTL0_SPEED_MASK    0xFFF00000u  /* bits[31:20]. SCLK = clk_hz / (2 * (speed_field + 1)) */
#define CNTL0_SPEED_SHIFT   20
#define CNTL0_CS_NATIVE     0x000E0000u  /* native CS field - unused here, see above */
#define CNTL0_VAR_WIDTH     0x00004000u  /* unused - fixed 8-bit width only */
#define CNTL0_ENABLE        0x00000800u
#define CNTL0_IN_RISING     0x00000400u  /* set when CPOL=0 (mode0) */
#define CNTL0_CLEARFIFO     0x00000200u
#define CNTL0_OUT_RISING    0x00000100u  /* set when CPOL=1 (mode3) */
#define CNTL0_CPOL          0x00000080u
#define CNTL0_MSBF_OUT      0x00000040u
#define CNTL0_SHIFTLEN_MASK 0x0000003Fu  /* bits[5:0] - always 8 here */

/* CNTL1 bits */
#define CNTL1_MSBF_IN       0x00000002u

/* STAT bits */
#define STAT_RX_EMPTY       0x00000080u
#define STAT_BUSY           0x00000040u

#define SPI1_MAX_DEVICES   4   /* CE is driven as GPIO, so the 3-device limit does not apply */

typedef struct {
    int      cs_gpio;    /* CS pin (BCM GPIO number). Plain GPIO output, not ALT4. */
    bool     cpol;       /* false = SPI mode0(CPOL0/CPHA0)
                           * true  = SPI mode3(CPOL1/CPHA1)
                           * ! This hardware only supports mode0/3 cleanly;
                           *   mode1/2 cannot be formed from the
                           *   IN_RISING/OUT_RISING+CPOL combination alone,
                           *   which is why the kernel driver does not handle
                           *   CPHA separately either. */
    uint32_t speed_hz;    /* SCLK ceiling in Hz, converted against init's aux_clk_hz */
} Spi1DevCfg;

/*
 * spi1_init — enable this channel (Pi "SPI1") through AUXENB and switch
 * GPIO19/20/21 to ALT4. CS pins such as GPIO16/18 are left alone here;
 * spi1_add_device handles them per device.
 * @aux_clk_hz: input clock of this SPI channel in Hz, which is the core
 *              clock. 0 takes pibase_core_clock_hz() (the firmware's value,
 *              or the top of its range when config.txt does not pin it).
 *              Unlike clk_div in spi0.c, the target frequency is given per
 *              device and the speed field is derived from it, rounded so SCLK
 *              stays at or below the target.
 * Returns 0 on success, -1 on failure (mmap and so on).
 */
int spi1_init(uint32_t aux_clk_hz);

/*
 * spi1_add_device — register one device. Configures cfg->cs_gpio as a plain
 * GPIO output (high by default = deselected) and stores it in the internal
 * device table.
 * Returns the slot (0..SPI1_MAX_DEVICES-1), or -1 if the table is full or the
 * driver is not initialised.
 */
int spi1_add_device(const Spi1DevCfg *cfg);

/*
 * spi1_transfer — polled SPI transfer with the slot's device (len bytes,
 * fixed 8-bit width). Drives CS (the slot's cs_gpio) low, applies CNTL0/CNTL1
 * (mode + speed), writes the IO register in chunks of up to 3 bytes,
 * then raises CS. A NULL rx discards the received data.
 * Because it busy-waits it can be called from OOB context (no syscalls), but
 * it occupies that thread for the whole wait.
 * Each chunk of up to 3 bytes is waited out on the CPU clock for its shift
 * time before STAT_BUSY is read, so a normal chunk costs one or two register
 * reads on the peripheral bus. If the channel is still busy 4x the shift time
 * plus 20 us after the IO write, the FIFOs are cleared, the next begin
 * reprograms CNTL0/1, and SPI1_ETIMEDOUT is returned; rx is not written for
 * that chunk or after it.
 * Returns 0 on success, -1 on an invalid slot, SPI1_ETIMEDOUT on a hung
 * channel.
 */
#define SPI1_ETIMEDOUT  (-2)
int spi1_transfer(int slot, const uint8_t *tx, uint8_t *rx, int len);

/* spi1_timeouts — number of chunks that timed out since spi1_init. */
uint32_t spi1_timeouts(void);

/*
 * Split-transfer API: CS stays low from spi1_begin() through spi1_end().
 * Use it for devices that need a delay after the address byte and then read
 * data within the same CS window. Only the same slot may transfer between
 * begin and end.
 */
int spi1_begin(int slot);
int spi1_transfer_selected(int slot, const uint8_t *tx, uint8_t *rx, int len);
int spi1_end(int slot);

/* spi1_exit — disable this channel (clear the AUXENB bit) and release the
 * register map. GPIOs switched to CS/ALT4 are left as they are; the next
 * spi1_init configures them again. */
void spi1_exit(void);

#endif /* SPI1_H */
