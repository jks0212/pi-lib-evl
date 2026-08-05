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
 * i2c1 — bare-metal BSC1 I2C master (GPIO2=SDA1 / GPIO3=SCL1, ALT0, polled)
 * =========================================================================
 * Drives the BSC1 registers (base+0x804000) through a direct mmap instead of
 * the kernel i2c-dev (ioctl) path. SCL from 10 kHz to 1 MHz is supported.
 *
 * * Every transfer API blocks (busy-poll). There is no asynchronous split pair
 *   like spi0's start/collect, so a transaction occupies the calling thread
 *   for its whole duration. The bus time of an N-byte register read is roughly
 *   (N+3) * 9 bits / SCL — for 6 bytes that is about 0.84 ms at 100 kHz,
 *   0.21 ms at 400 kHz and 0.08 ms at 1 MHz. Check that share against your
 *   loop period before calling this periodically. Clock stretching adds to it.
 *
 * * OOB-safe contract:
 *   - write/read/read_regs/bus_recover perform no syscalls. They use register
 *     polling plus clock_gettime(CLOCK_MONOTONIC) deadlines, which is a pure
 *     memory read through the aarch64 vDSO and OOB-safe for the same reason
 *     pibase_busy_wait_ns is.
 *   - Every polling loop without exception has an upper deadline, so even a
 *     slave holding SCL indefinitely (clock stretching or a hung bus) is
 *     guaranteed to return an error in finite time.
 *   - init/exit/dump are in-band only (mmap/sysfs/printf).
 *
 * * Two layers of timeout:
 *   (1) HW — the CLKT register (0x1C): if a slave holds SCL for more than TOUT
 *       SCL cycles the controller aborts the transfer itself and raises
 *       S.CLKT. The Linux kernel driver leaves this at 0 (disabled); we enable
 *       it with a default of 64 cycles (160 us at 400 kHz), adjustable through
 *       i2c1_set_stretch_timeout().
 *   (2) SW — a wall-clock deadline for the whole transaction, the final safety
 *       net covering failures CLKT cannot catch (a stuck SDA, a confused
 *       controller state). The budget is 2 * (nominal transfer time + per-byte
 *       CLKT allowance) + 300 us. Normal operation finishes at nominal; this
 *       bound is the worst-case return time on failure (a few ms, which for a
 *       1 kHz loop costs one discarded cycle).
 *
 * * After a timeout or NACK the bus can be physically stuck, with the slave
 *   holding SDA. i2c1_bus_recover() (9 SCL pulses + STOP, GPIO bit-bang,
 *   OOB-safe) attempts to release it; retrying is up to the caller.
 *
 * * Clock: SCL = core (VPU) clock / CDIV. CDIV is derived from the core clock
 *   detected at init, so the resulting SCL converges on the requested scl_hz
 *   regardless of board model. The only residual error is the quantisation
 *   from CDIV having to be even, and the actual SCL is recomputed and fed into
 *   the deadline calculation.
 *   ! The core clock is read only once, at init. If the governor later scales
 *   the VPU (500 -> 250 MHz, say) CDIV stays fixed in the register and SCL
 *   drops accordingly. That is slower but not out of spec, and the SW deadline
 *   already allows for it with a 2x margin. To pin SCL, set core_freq in
 *   config.txt or pass core_hz explicitly to i2c1_init.
 *
 * * Kernel driver exclusion: if i2c-bcm2835 is bound to BSC1, init reclaims it
 *   through a sysfs unbind (root required) and exit rebinds it.
 *
 * ! BCM283x/2711 BSC silicon bug — defective clock-stretching handling
 *   (advamation.com rpi-i2c-bug; the kernel also declares
 *   I2C_AQ_NO_CLK_STRETCH). A slave holding SCL somewhere other than a bit
 *   boundary can make the controller botch the transfer (observed: a hung TA
 *   on first contact with a stretching device, rescued by the SW deadline).
 *   Mitigations:
 *   - best is to use sensors that do not stretch, which is most of them today
 *   - for stretching devices, lowering SCL sometimes avoids it because the
 *     stretch is absorbed into the SCL-low phase (observed: failing at 400k,
 *     working at 10k)
 *   - either way this driver guarantees an error return in finite time
 *
 * * Prerequisite: call after init_pilib() (the GPIO register map is shared).
 *   No DMA buffer is used, so PIBASE_INIT_NONE is enough and the dma-buffer
 *   kernel module is not needed. GPIO2/3 carry 1.8 kOhm hardware pull-ups on
 *   the Pi board, so external pull-ups are usually unnecessary.
 * ========================================================================= */

/* BSC register offsets (same on BCM2835/2711) */
#define I2C_C       0x00    /* Control */
#define I2C_S       0x04    /* Status */
#define I2C_DLEN    0x08    /* Data Length */
#define I2C_A       0x0C    /* Slave Address (7-bit) */
#define I2C_FIFO    0x10    /* 16-byte FIFO */
#define I2C_DIV     0x14    /* Clock Divider: SCL = core / CDIV (even) */
#define I2C_DEL     0x18    /* Data Delay: FEDL(31:16) / REDL(15:0) */
#define I2C_CLKT    0x1C    /* Clock Stretch Timeout: TOUT(15:0) in SCL cycles, 0=off */

/* C bits */
#define I2C_C_I2CEN (1u << 15)
#define I2C_C_ST    (1u << 7)   /* start transfer (one-shot) */
#define I2C_C_CLEAR (1u << 4)   /* clear FIFO (one-shot) */
#define I2C_C_READ  (1u << 0)

/* S bits (CLKT/ERR/DONE are write-1-clear) */
#define I2C_S_CLKT  (1u << 9)   /* clock-stretch timeout fired */
#define I2C_S_ERR   (1u << 8)   /* no ACK received (NACK) */
#define I2C_S_RXF   (1u << 7)
#define I2C_S_TXE   (1u << 6)
#define I2C_S_RXD   (1u << 5)   /* FIFO has data to read */
#define I2C_S_TXD   (1u << 4)   /* FIFO has room to write */
#define I2C_S_RXR   (1u << 3)
#define I2C_S_TXW   (1u << 2)
#define I2C_S_DONE  (1u << 1)
#define I2C_S_TA    (1u << 0)   /* transfer active */

/* Return codes (0 success, negative failure) */
enum {
    I2C1_OK       =  0,
    I2C1_EPARAM   = -1,   /* bad argument or state, including uninitialised */
    I2C1_ENACK    = -2,   /* address or data NACK - S.ERR */
    I2C1_ECLKT    = -3,   /* HW clock-stretch timeout - S.CLKT */
    I2C1_ETIMEOUT = -4,   /* SW deadline exceeded (hung bus); recover advised */
    I2C1_ESHORT   = -5,   /* DONE but bytes remain (protocol anomaly) */
    I2C1_ESTUCK   = -6,   /* SDA still low after bus_recover; check hardware */
};

/*
 * i2c1_init — configure BSC1. [in-band only, after init_pilib(PIBASE_INIT_NONE)]
 *   scl_hz  : target SCL (10k-1M; 100000 / 400000 are the standard rates)
 *   core_hz : BSC source (VPU) clock. 0 means auto-detect:
 *             /sys/kernel/debug/clk/vpu/clk_rate (root), falling back to a
 *             per-model default with a warning (Pi4 500M / Pi3 and Zero2W
 *             400M / older 250M).
 * If the kernel i2c-bcm2835 driver holds BSC1 it is released with a sysfs
 * unbind first, and an error is returned if that fails.
 * Returns 0 or a negative error code.
 */
int  i2c1_init(int scl_hz, int core_hz);

/* Tidy the registers, munmap, and rebind the kernel driver if init unbound
 * it. [in-band only] */
void i2c1_exit(void);

/*
 * i2c1_set_stretch_timeout — adjust the HW CLKT. [OOB-safe]
 *   scl_cycles : 1-0xFFFF. 0 disables CLKT (matching the kernel default) but
 *                leaves only the SW deadline, so it is not recommended.
 *                Returns 0 / I2C1_EPARAM.
 */
int  i2c1_set_stretch_timeout(int scl_cycles);

/*
 * Transfer family — all [OOB-safe]: no syscalls, upper deadline guaranteed.
 *   i2c1_write     : [S][addr W][buf..][P]. len >= 1. A zero-length address
 *                    probe is unsupported by the BSC hardware and produces
 *                    phantom ACKs, so probe with a read instead.
 *   i2c1_read      : [S][addr R][buf..][P].
 *   i2c1_write_reg : shorthand for write {reg, val}.
 *   i2c1_read_regs : [S][addr W][reg][Sr][addr R][buf..][P] — repeated start.
 *                    (In the rare race where the register-address write has
 *                     already completed inside the controller before READ ST
 *                     is issued, the bus sees P+S instead of Sr. Harmless for
 *                     most sensors; only matters for devices that require Sr.)
 *   i2c1_read_reg  : single-byte shorthand. Returns 0-255 or a negative error.
 * Returns 0 (I2C1_OK) or a negative error code.
 */
int  i2c1_write(uint8_t addr, const uint8_t *buf, int len);
int  i2c1_read(uint8_t addr, uint8_t *buf, int len);
int  i2c1_write_reg(uint8_t addr, uint8_t reg, uint8_t val);
int  i2c1_read_reg(uint8_t addr, uint8_t reg);
int  i2c1_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int len);

/*
 * i2c1_bus_recover — try to free a stuck bus. [OOB-safe, about 200 us]
 * Reclaims the pins as GPIO, bit-bangs 9 SCL pulses (flushing the slave's
 * unfinished byte) plus a STOP, then restores ALT0. Returns 0 once SDA is
 * released, or I2C1_ESTUCK if it stays low (check wiring and slave power).
 */
int  i2c1_bus_recover(void);

/* Dump registers, configuration and the last error state. [in-band only] */
void i2c1_dump(void);

#endif /* I2C1_H */
