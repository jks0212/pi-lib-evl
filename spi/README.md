# spi

`spi` holds two drivers with different purposes. `spi0` drives hardware SPI0
over DMA for a single fast device, while `spi1` uses AUX SPI1 (GPIO16-21) for
multiple devices. They are separate hardware blocks in separate files and do
not affect each other.

In both, the clock and data lines are shifted by the hardware peripheral. The
only signal software generates in `spi1` is CS (chip select), which sidesteps
the three-device limit of native CS and avoids known timing issues - the same
choice the Linux mainline driver makes.

## Dependency

- [`dma-buffer`](../dma-buffer/) — **required by `spi0` only**, which places
 its DMA control blocks and payloads in that buffer. `spi1` never touches it
 and works without the module:
 ```bash
 sudo insmod ../dma-buffer/dma_buffer.ko
 ```

- `pibase.c/h` — the shared register and DMA-buffer mapping layer, compiled in
 alongside this module.

## How to use — spi0

1. Initialise. The DMA buffer is required, so bring pibase up with
 `PIBASE_INIT_DMABUF`. DMA channel 5 belongs to pwm and must not be passed
 here. Channels outside the device tree's `brcm,dma-channel-mask` belong to
 the firmware (6 and 7 on BCM2835/2837) and are refused; the defaults (8, 9)
 are available on every supported Pi. SCLK is the core clock divided by
 `clk_div`, and the core clock differs by board and firmware setting (a Pi Zero
 runs 250 MHz, or 400 MHz with `force_turbo`), so derive the divider from the
 frequency you want. The divider is sized for `pibase_core_clock_hz()`: when
 `config.txt` does not pin the core clock that is the top of its range, and
 SCLK falls below the target whenever the firmware runs the clock lower (a
 Zero 2 W drops from 400 to 250 MHz 60 s after boot):
 ```c
 #include "pibase.h"
 #include "spi0.h"

 init_pilib(PIBASE_INIT_DMABUF);
 init_spi_module(spi_clkdiv_for_hz(8000000),   /* at most 8 MHz */
                 SPI_DEFAULT_DMA_CH_TX, SPI_DEFAULT_DMA_CH_RX);
 ```

2. Polled transfer, for low-rate register access such as device setup. A NULL
 `rx` discards the received data:
 ```c
 spi_poll_xfer(tx, rx, len);
 ```

3. DMA transfer. The blocking form uses `usleep()` internally, so it is not
 safe in OOB context:
 ```c
 spi_dma_xfer(tx, rx, n);         // n is 1 .. SPI_MAX_XFER
 ```

4. OOB-safe non-blocking form: arm it with `start` and reap it later with
 `collect`, which returns 0 (done), -1 (DMA error) or -2 (still running):
 ```c
 spi_dma_start(tx, n);
 /* ... other work ... */
 if (spi_dma_collect(rx, n) == 0) {
    /* rx is valid */
 }
 ```

5. Clean up:
 ```c
 exit_spi_module();
 ```

`spi_set_clkdiv()` changes the clock between transfers, which helps on devices
whose config-register access and bulk reads have different clock limits.

## How to use — spi1

1. Initialise. No DMA buffer is needed, so `PIBASE_INIT_NONE` is enough. This
 enables AUXENB and switches GPIO19/20/21 to ALT4, leaving the CS pins alone:
 ```c
 #include "pibase.h"
 #include "spi1.h"

 init_pilib(PIBASE_INIT_NONE);
 spi1_init(0);        /* 0: the core clock, from pibase_core_clock_hz() */
 ```

2. Register a device. Give it a CS pin, mode and speed, and it returns a slot
 number. `cpol` false selects mode0, true selects mode3:
 ```c
 int slot = spi1_add_device(&(Spi1DevCfg){
    .cs_gpio = 18, .cpol = false, .speed_hz = 8000000 });
 ```

3. Transfer. CS low, transfer, CS high all happen in one call:
 ```c
 spi1_transfer(slot, tx, rx, len);
 ```

4. Split transfer, for devices that need a delay after the address byte and
 then read data within the same CS window. Only the same slot may transfer
 between begin and end:
 ```c
 spi1_begin(slot);
 spi1_transfer_selected(slot, tx, rx, len);
 spi1_end(slot);
 ```

5. Clean up:
 ```c
 spi1_exit();
 ```

## Notes

- Root privileges are required (`/dev/mem`, and `/dev/dma_buffer` for `spi0`).
- **`spi1` works without the [`dma-buffer`](../dma-buffer/) kernel module.**
  With `init_pilib(PIBASE_INIT_NONE)`, `/dev/dma_buffer` is never opened.
- `spi0` starts the RX channel before TX in a DMA transfer. Reversing the order
  loses the first byte.
- **Naming trap**: the Broadcom register documentation and the Linux driver
  call the channel `spi1` uses "AUX_SPI0" internally. It is the very channel
  the Raspberry Pi GPIO ALT table names "SPI1", and this driver follows the Pi
  name. The third AUX channel (Broadcom "AUX_SPI1" = Pi "SPI2") is not exposed
  on the 40-pin header and is not handled.
- The CS pins of `spi1` stay plain GPIO outputs rather than ALT4. Only
  SCK/MOSI/MISO switch to ALT4.
- `spi1` cleanly supports mode0 and mode3 only.
- `spi1` waits out each chunk of up to 3 bytes on the CPU clock for its shift
  time before it reads STAT_BUSY, then reads it every 250 ns. With the core
  clock right (pinned, or given to `spi1_init`) a chunk costs 1 read at 8 MHz
  and 3 at 2 MHz, against 22 and 80 when STAT was polled back to back, so the
  wait barely touches the peripheral bus the other cores also use. With the
  clock overestimated the first wait ends early and the 250 ns reads make up
  the rest. A chunk still busy 4x its shift time plus 20 us after the write is
  abandoned: the FIFOs are cleared and the call returns `SPI1_ETIMEDOUT`
  (`spi1_timeouts()` counts them), so a hung channel cannot hold the caller.
