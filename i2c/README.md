# i2c

`i2c1` is a bare-metal I2C master that mmaps the BSC1 registers and drives them
directly (GPIO2=SDA1, GPIO3=SCL1, ALT0). It skips the kernel `i2c-dev` (ioctl)
path, works by polling, and supports SCL from Standard mode (100 kHz) up to
Fast mode Plus (1 MHz).

The transfer path is designed to make no syscalls at all, so it can be called
straight from a real-time (OOB) loop. `write`/`read`/`read_regs`/`bus_recover` and the split
`async_write`/`async_read`/`async_poll` use only register polling and `clock_gettime(CLOCK_MONOTONIC)` (a pure memory
read through the aarch64 vDSO), while `init`/`exit`/`dump` are in-band only.

## Dependency

- [`dma-buffer`](../dma-buffer/) — **not needed**. i2c1 uses no DMA buffer, so
 initialising with `init_pilib(PIBASE_INIT_NONE)` never opens
 `/dev/dma_buffer` and the kernel module can stay unloaded.

- `pibase.c/h` — the shared register mapping layer, compiled in alongside this
 module. i2c1 only relies on its GPIO register map.

## How to use

1. Initialise. pibase only needs the register maps, so `PIBASE_INIT_NONE` is
 enough. Passing 0 for `core_hz` takes the core clock from
 `pibase_core_clock_hz()`:
 ```c
 #include "pibase.h"
 #include "i2c1.h"

 init_pilib(PIBASE_INIT_NONE);

 int ret = i2c1_init(400000, 0);
 if (ret < 0) {
    perror("i2c1_init error");
 }
 ```

2. Transfer. Addresses are 7-bit. The return value is `I2C1_OK` (0) or a
 negative error code:
 ```c
 i2c1_write(addr, buf, len);
 i2c1_read(addr, buf, len);

 i2c1_write_reg(addr, reg, val);
 i2c1_read_reg(addr, reg);
 i2c1_read_regs(addr, reg, buf, len);
 ```

3. Bus recovery. After a timeout or NACK a slave can stall while holding SDA.
 This attempts to release it with 9 SCL pulses plus a STOP; retrying is up to
 the caller:
 ```c
 if (i2c1_read_reg(addr, reg) < 0) {
    i2c1_bus_recover();
 }
 ```

4. Split transfers. The calls above wait until the transfer is over. For a
 periodic real-time loop, start a transfer (up to 16 bytes), return, and poll
 it on a later cycle; no call waits. A register read is a write of the
 register number, then a read (STOP in between):
 ```c
 /* cycle n */
 i2c1_async_write(addr, &reg, 1);
 /* cycle n+1: I2C1_BUSY while it runs */
 if (i2c1_async_poll(NULL) == I2C1_OK)
    i2c1_async_read(addr, len);
 /* cycle n+2 */
 if (i2c1_async_poll(buf) == I2C1_OK) { /* buf holds len bytes */ }
 ```
 On an error the poll aborts the transfer and returns at once; the next start
 returns `I2C1_BUSY` until the controller has finished the abort.

5. Clean up:
 ```c
 i2c1_exit();
 ```

`i2c1_set_stretch_timeout(scl_cycles)` adjusts the hardware stretch limit, and
`i2c1_dump()` reports the register state.

## Notes

- **Every transfer API blocks.** It busy-polls the registers until the
  transaction completes, occupying the calling thread for that whole time.
  There is no asynchronous split pair like `spi0`'s
  `spi_dma_start`/`spi_dma_collect`. Estimate the share below before putting
  this in a periodic loop.

  The bus time of an N-byte register read is roughly `(N+3) x 9 bits / SCL`
  (START/RS/STOP add a few us). For a 6-byte read:

  | SCL | Bus time | 1 kHz loop | 4 kHz loop | 8 kHz loop |
  |---|---|---|---|---|
  | 100 kHz | approx. 0.84 ms | 84% | exceeds | exceeds |
  | 400 kHz | approx. 0.21 ms | 21% | 84% | exceeds |
  | 1 MHz | approx. 0.08 ms | 8% | 34% | 67% |

  These are **lower bounds**. Clock stretching by the slave adds to them. They
  do not depend on CPU speed - the time is tied to the bus clock.

- **Raising SCL shrinks the stretch allowance with it.** The `CLKT` default of
  64 counts SCL cycles rather than time, so the real allowance is 639 us at
  100 kHz, 159 us at 400 kHz and 63 us at 1 MHz. Driving a slow slave at a high
  rate may need `i2c1_set_stretch_timeout()` raised.

- **This is hardware I2C, not bit-banging.** The main transfer path drives the
  BSC1 controller registers (FIFO, control, status) directly. The only real
  GPIO bit-banging is `i2c1_bus_recover()`.

- Timeouts are layered. In hardware the `CLKT` register cuts off a slave that
  stretches the clock too long (64 cycles = 160 us at 400 kHz by default); in
  software a wall-clock deadline covers the whole transaction, catching
  failures `CLKT` cannot. Either way an error return in finite time is
  guaranteed.

- SCL is the core clock divided by CDIV, which init rounds up so SCL stays at
  or below the requested value on any board model. The divider stays fixed
  while the firmware moves a core clock that `config.txt` does not pin (a
  Zero 2 W drops from 400 to 250 MHz 60 s after boot), and SCL moves with the
  clock. The divider is then sized for the top of the clock's range, so SCL
  only ever falls below the target. To run at the target, pin the clock:
  `core_freq_min` equal to `core_freq`, or `force_turbo=1`.

- The BCM283x/2711 BSC has a silicon bug in its clock-stretching handling.
  Sensors that do not stretch are the safest choice; otherwise lowering SCL
  often works around it.

- If the kernel `i2c-bcm2835` driver holds BSC1, init reclaims it with a sysfs
  unbind and exit rebinds it (root required).
