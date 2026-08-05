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

#ifndef DSHOT_H
#define DSHOT_H

#include <stdint.h>
#include <stdbool.h>
#include "pibase.h"

/* =========================================================================
 * dshot — DShot150 over DMA->GPIO
 * =========================================================================
 * The PWM block runs as a 1 MHz pacer while a DMA CB chain writes GPSET0/
 * GPCLR0 directly to shape the DShot waveform:
 *   event e = gpio_cb(mask -> GPSET0/GPCLR0) + delay_cb(dummy -> PWM FIF1,
 *             txfr_len=4*us -> PWM DREQ paces the delay in whole us)
 *
 * ! Resolution is 1 us (the 1 MHz pacer), so timings are approximated on a
 *   1 us grid. Edge jitter stays around 10 ns because gpio_cb is paced by the
 *   PWM DREQ and therefore locked to the hardware clock grid (measured 200 ns
 *   without DREQ). What remains is quantisation and pacing headroom:
 *     DShot150: T=6us T0H=2 T1H=4 (~167 kbit, +/-1 us margin) — verified,
 *               recommended. Edge jitter ~10 ns, waveform stable.
 *     DShot300: T=3us T0H=1 T1H=2 (~333 kbit, +/-0.5 us margin) —
 *               experimental only.
 *
 * ! DShot300 shows intermittent jitter: splitting a 3 us bit into three 1 us
 *   slots leaves delay_cb filling only one FIFO word per slot, so there is no
 *   pacing headroom (DShot150 gets two words, twice the slack). Use DShot150
 *   where precise control matters.
 *
 * ! Shares the PWM block and DMA CH5 with pwm, so it cannot run alongside
 *   pwm/esc_protocols (analog). GPSET0/GPCLR0 only -> pins 1-31.
 * ========================================================================= */

#define DSHOT_MAX_MOTORS   8
#define DSHOT_THROTTLE_MIN 48
#define DSHOT_THROTTLE_MAX 2047
/* The frame repeat (retransmit) rate comes from dshot_init's frame_hz —
 * per-protocol defaults live in PROTO_TABLE.freq_hz in esc_protocols.c. */

/* Supported speeds. The 1 us grid approximations live in SPECS[] in the .c. */
typedef enum {
    DSHOT_SPEED_150 = 0,   /* T=6 T0H=2 T1H=4 (~167 kbit) — verified, recommended */
    DSHOT_SPEED_300 = 1,   /* T=3 T0H=1 T1H=2 (~333 kbit) — experimental: jitter */
    DSHOT_SPEED_COUNT
} DshotSpeed;

/*
 * dshot_init — set up the 1 MHz PWM pacer, DMA and GPIO.
 *   gpios[]  : motor GPIOs (1-31, bank0), count 1-8
 *   speed    : DSHOT_SPEED_150 / _300
 *   frame_hz : frame repeat (retransmit) rate. The idle gap is the period
 *              (1e6/frame_hz) minus the frame length (150=96us / 300=48us).
 *              Two constraints:
 *              (1) frame_hz >= the dshot_send call rate. send produces chain
 *                  nodes and DMA consumes one per frame period, so a frame
 *                  rate slower than send lets the backlog wrap the triple
 *                  buffer and collide.
 *              (2) the idle gap is the ESC's frame-boundary reset margin;
 *                  narrowing it below a few tens of us is unverified.
 * Call after init_pilib(). Returns 0 / -1, and emits one value-0 frame last.
 */
int  dshot_init(const int *gpios, int count, DshotSpeed speed, int frame_hz);

/* Switch to a value-0 (MOTOR_STOP) frame, stop DMA/PWM, then clean up. */
void dshot_exit(void);

/*
 * dshot_send — build the next frame's CB chain in the idle buffer (triple
 * buffered) and swap only the running chain's idle-CB next_cb, splicing it in
 * without stopping DMA/PWM. That costs no syscalls and a few us, so it is safe
 * to call every cycle from a real-time loop.
 *   values[] : per-motor DShot value (0-2047), in the init gpios[] order.
 * New values take effect at the boundary where the frame in flight ends (up to
 * ~2 frames, about 1 ms). DMA repeats [frame 96us][idle] on its own, so there
 * is no need to call again while the values are unchanged. Returns 0 / -1.
 */
int  dshot_send(const uint16_t *values);

/* Dump the live PWM/DMA/GPIO registers for signal diagnosis. */
void dshot_dump(void);

#endif /* DSHOT_H */
