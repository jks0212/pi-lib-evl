# pwm

`pwm` generates GPIO waveforms over DMA-to-GPIO. The PWM block runs as a 1 MHz
pacer while a DMA CB chain writes GPSET0/GPCLR0 directly, so nothing goes
through the VideoCore mailbox and it stays stable on an EVL-patched kernel.

It comes in two layers. The low-level `pwm.c/h` is general-purpose PWM with a
frequency and duty cycle per GPIO; the higher-level `esc_protocols.c/h` adds
ESC signalling (analog PWM/OneShot, digital DShot) on top as a per-motor API.
Use the former for LEDs, servos and general waveforms, the latter to drive
motor ESCs.

The files are `pwm.c/h` (waveform generation), `dshot.c/h` (DShot backend),
`esc_protocols.c/h` (ESC layer), plus the `esc_cal.c` and `motor_test.c`
utilities.

## Features

- 1 us resolution, up to 1 MHz per GPIO
- Different frequencies can run simultaneously on different GPIOs
  (GPIO 1-31, up to 31 channels)
- Duty resolution (range) is freely chosen from 1 to 10000

## Dependency

- [`dma-buffer`](../dma-buffer/) — **required**. Waveforms are pushed through
 DMA, so the kernel module has to be loaded before
 `init_pilib(PIBASE_INIT_DMABUF)`:
 ```bash
 sudo insmod ../dma-buffer/dma_buffer.ko
 ```

- `pibase.c/h` — the shared register and DMA-buffer mapping layer, compiled in
 alongside this module.

## How to use — pwm

1. Initialise. The DMA buffer is required, so bring pibase up with
 `PIBASE_INIT_DMABUF`:
 ```c
 #include "pibase.h"
 #include "pwm.h"

 init_pilib(PIBASE_INIT_DMABUF);
 init_pwm_module();
 ```

2. Register pins and set up the waveform. Frequency is in Hz, and range is the
 duty denominator:
 ```c
 int pin1 = 21, pin2 = 20;

 set_pwm_gpio(pin1);              set_pwm_gpio(pin2);
 set_pwm_frequency(pin1, 2);      set_pwm_frequency(pin2, 10);
 set_pwm_range(pin1, 100);        set_pwm_range(pin2, 100);
 ```

3. Set the duty and apply. The value is the numerator against range
 (`50/100` = 50%), and nothing changes on the wire until `apply_pwm()`:
 ```c
 set_pwm_value(pin1, 10);         // 10%
 apply_pwm();

 set_pwm_value(pin1, 50);         // 50%
 set_pwm_value(pin2, 50);
 apply_pwm();
 ```

4. Clean up. The argument to `exit_pwm_module()` is a delay taken *after* the
 DMA reset, during which the pins hold whatever level they froze at. To shut
 down safely, drive an all-low waveform first to settle the pins, then pass 0:
 ```c
 set_pwm_value(pin1, 0);          // zero duty on every channel
 set_pwm_value(pin2, 0);
 apply_pwm();
 usleep(50 * 1000);               // let the all-low waveform settle the pins

 exit_pwm_module(0);
 exit_pilib();
 ```

**The frequency must be a divisor of 1,000,000**, because the 1 MHz pacer has
to split the period into whole microseconds (1/2/4/5/8/10/.../500000/1000000
Hz). `set_pwm_frequency()` returns -1 for anything else.

## How to use — esc_protocols

Use this layer to drive ESCs. `esc_proto_init()` calls `init_pilib()` and
`init_pwm_module()` internally, so the initialisation above is not needed.

1. Initialise with a protocol and the motor GPIOs. On return the outputs are at
 `min_us` (armed idle) for analog, or `0` (MOTOR_STOP) for digital:
 ```c
 #include <stdio.h>
 #include "esc_protocols.h"

 int gpios[] = { 12, 13, 18, 19 };
 EscProtoCtx *esc = esc_proto_init(ESC_PROTO_ONESHOT125, gpios, 4);
 if (!esc) {
    perror("esc_proto_init error");
 }
 ```

2. Set values. Changes are buffered and reach the hardware together on
 `apply()`:
 ```c
 esc_proto_set(esc, 12, 180);     // one motor
 esc_proto_set_all(esc, 200);     // all of them
 esc_proto_apply(esc);            // push to hardware (restarts the DMA waveform)
 ```

3. Stop and release. `stop()` keeps the hardware up; `deinit()` finishes:
 ```c
 esc_proto_stop(esc);             // motors only
 esc_proto_deinit(esc);           // stop plus release the hardware
 ```

The value units differ per backend. Analog (PWM 50/100/200/400 Hz,
OneShot125/42) takes pulse widths in us, while digital (DShot150/300) takes raw
DShot throttle (0=stop, 1-47=special commands, 48-2047=throttle). Branch on
`esc_proto_is_digital()` in the caller's UI. For queries there are
`esc_proto_min_us` / `max_us` / `motor_count` / `current_us` / `name` / `dump`.

## Tools — esc_cal / motor_test

Both are built by `make` in this directory.

```
sudo ./esc_cal      # ESC throttle range calibration (1-8 channels at once)
sudo ./motor_test   # interactive per-motor output test (analog and DShot)
```

`esc_cal` starts with the ESCs powered off and walks MAX to MIN to set the
throttle range. `motor_test` checks the response afterwards.

## Notes

- Root privileges are required (`/dev/mem`, `/dev/dma_buffer`).
- **Why the GPIO limit is 31**: waveforms leave through `GPSET0`/`GPCLR0`, and
  those two registers only cover bank0 (GPIO 0-31). Analog and DShot are bound
  by the same constraint. Note that the 40-pin header only exposes up to GPIO
  27, so a plain Model B can really use 1-27; 28-31 matter only on boards such
  as the Compute Module that break those pins out.
- Differing frequencies can introduce up to about 1 us of jitter. Buffer usage
  is lowest and jitter smallest when every channel shares one frequency. If
  they must differ, closer multiples help (1Hz+5Hz or 500Hz+1kHz use less
  buffer than 1Hz+1kHz).
- DMA channel 5 is reserved for PWM pacing. Reassigning it to SPI or anything
  else breaks the waveform.
- `pwm` and `esc_protocols` share the same PWM block and DMA channel, so they
  cannot run at the same time. Only one `EscProtoCtx` may be active either.
- DShot300 shows intermittent jitter because of the 1 us pacer resolution. Use
  DShot150 where precise control matters.
