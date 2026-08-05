# spi

`spi` holds two drivers with different purposes. `spi0` drives hardware SPI0
over DMA for a single fast device, while `spi1` uses AUX SPI1 (GPIO16-21) for
multiple devices. They are separate hardware blocks in separate files and do
not affect each other.

In both, the clock and data lines are shifted by the hardware peripheral. The
only signal software generates in `spi1` is CS (chip select), which sidesteps
the three-device limit of native CS and avoids known timing issues - the same
choice the Linux mainline driver makes.

## Installation

1. There is no standalone example. Consumers compile `spi0.c` / `spi1.c`
 together with `pibase.c` as part of their own build:
 ```bash
 gcc -O2 -Wall -I.. -c spi0.c spi1.c
 ```

2. `spi0` places control blocks and payloads in the DMA buffer, so it needs the
 [`dma-buffer`](../dma-buffer/) module. `spi1` does not use it and works
 without it:
 ```bash
 sudo insmod ../dma-buffer/dma_buffer.ko
 ```

## How to use — spi0

1. Initialise. The DMA buffer is required, so bring pibase up with
 `PIBASE_INIT_DMABUF`. DMA channel 5 belongs to pwm and must not be passed
 here:
 ```c
 #include "pibase.h"
 #include "spi0.h"

 init_pilib(PIBASE_INIT_DMABUF);
 init_spi_module(clk_div, SPI_DEFAULT_DMA_CH_TX, SPI_DEFAULT_DMA_CH_RX);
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
 spi1_init(aux_clk_hz);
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
