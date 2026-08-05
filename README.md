# pi-lib-evl

A set of I/O libraries that support real-time control on the Raspberry Pi by
bypassing the kernel drivers and driving the hardware directly.
On an EVL-patched Raspberry Pi they are OOB-safe, and they also work on a
stock Raspberry Pi.

| Module | Description |
|---|---|
| [`pwm`](pwm/) | General-purpose PWM waveform generation over DMA-to-GPIO, with a per-GPIO frequency and duty cycle, plus an ESC signalling layer (PWM/OneShot/DShot) on top |
| [`spi`](spi/) | Two independent SPI drivers: SPI0 (DMA) for a single fast device, SPI1 for multiple devices |
| [`i2c`](i2c/) | Kernel-bypassing BSC1 hardware I2C master, callable from a real-time loop |
| [`dma-buffer`](dma-buffer/) | Kernel module exposing a 1 MB uncached DMA buffer as `/dev/dma_buffer`, used only by PWM and SPI0 |

## Dependencies

`SPI0` and `PWM` require the `dma-buffer` module to be loaded into the kernel
first; see [`dma-buffer`](dma-buffer/) for details and usage. `SPI1` and `I2C`
work regardless of it.

Which of the two you get is decided by the argument to the shared
initialisation function `init_pilib(flags)`.

| flags | What is mapped | Modules |
|---|---|---|
| `PIBASE_INIT_NONE` | GPIO/DMA registers only | `SPI1`, `I2C` — `/dev/dma_buffer` is never opened |
| `PIBASE_INIT_DMABUF` | the above plus the DMA buffer | `PWM`, `SPI0` |

Requesting `PIBASE_INIT_DMABUF` after initialising with `PIBASE_INIT_NONE`
maps the DMA buffer at that point. Initialising `PWM` or `SPI0` without the DMA
buffer does not misbehave silently: it fails with an error message.
