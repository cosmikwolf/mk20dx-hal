# mk20dx-hal

Hardware Abstraction Layer for the NXP Kinetis MK20DX128 and MK20DX256
microcontrollers, implementing [`embedded-hal`] 1.0 traits on top of the
[`mk20d5-pac`] and [`mk20d7-pac`] peripheral access crates.

[`embedded-hal`]: https://crates.io/crates/embedded-hal
[`mk20d5-pac`]: https://crates.io/crates/mk20d5-pac
[`mk20d7-pac`]: https://crates.io/crates/mk20d7-pac

## Supported Hardware

| Feature | Chip | Board | Core | Clock | RAM | Flash | DMA |
|---------|------|-------|------|-------|-----|-------|-----|
| `mk20d5` | MK20DX128VLH5 | Teensy 3.0 | Cortex-M4 | 48 MHz | 16 KB | 128 KB | 4 ch |
| `mk20d7` (default) | MK20DX256VLH7 | Teensy 3.1/3.2 | Cortex-M4 | 72 MHz | 64 KB | 256 KB | 16 ch |

Target: `thumbv7em-none-eabi` (Cortex-M4, no FPU).

### Note

The hardware test suite runs on a Teensy 3.2, which is an MK20DX256, so every
on-target result backs `mk20d7` and none of it backs `mk20d5`. The `mk20d5`
build compiles and shares the same drivers, but nothing has run on the part.
Please test thoroughly before relying on it. Bug reports are welcome.

## Usage

Add the HAL to your `Cargo.toml` with the appropriate feature for your board:

```toml
[dependencies]
mk20dx-hal = { version = "0.3", features = ["mk20d7", "rt", "critical-section"] }
# mk20dx-hal = { version = "0.3", features = ["mk20d5", "rt", "critical-section"] }
cortex-m = { version = "0.7", features = ["critical-section-single-core"] }
cortex-m-rt = "0.7"
```

`rt` brings in the vector table, and `critical-section` is what gives you
`Peripherals::take()` — without it the PAC only exposes `unsafe steal()`.
`cortex-m`'s `critical-section-single-core` supplies the implementation.

The HAL's build script writes the right `memory.x` for the selected chip and
puts it on the linker search path, so there is nothing to copy. Your crate only
needs a `.cargo/config.toml` setting the target and the `link.x` rustflag:

```toml
[build]
target = "thumbv7em-none-eabi"

[target.thumbv7em-none-eabi]
rustflags = ["-C", "link-arg=-Tlink.x"]
```

> **Flash security warning:** The 16-byte flash configuration field at 0x400
> must have FSEC = `0xFE` (unsecured). If erased to `0xFF`, the chip becomes
> **permanently secured** and cannot be reflashed without a mass erase recovery.
> The HAL's `flash_config.rs` handles this automatically.

### Minimal Example

```rust
#![no_std]
#![no_main]

use mk20dx_hal::prelude::*;
use mk20dx_hal::{pac, delay::Delay};

// The WDOG must be unlocked within 256 bus clock cycles of reset (K20 RM
// §23.3.2) or the chip resets. RAM init takes longer than that, so do it here,
// not in main. See `WdogExt` docs. Invisible under a debugger.
#[cortex_m_rt::pre_init]
unsafe fn disable_wdog_early() {
    let wdog = &*pac::Wdog::ptr();
    wdog.unlock().write(|w| w.bits(0xC520));
    wdog.unlock().write(|w| w.bits(0xD928));
    cortex_m::asm::nop();
    cortex_m::asm::nop();
    wdog.stctrlh().write(|w| w.wdogen().disabled());
}

#[cortex_m_rt::entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    dp.wdog.disable(); // consumes WDOG; the early unlock above is the one that matters
    let clocks = dp.mcg.constrain().freeze(dp.osc, &dp.sim);

    let pins_c = dp.portc.split(dp.ptc, &dp.sim);
    let mut led = pins_c.pc5.into_push_pull_output();

    let mut delay = Delay::new(cp.SYST, &clocks);
    loop {
        led.set_high().unwrap();
        delay.delay_ms(500);
        led.set_low().unwrap();
        delay.delay_ms(500);
    }
}
```

## Peripherals

| Peripheral | Module | embedded-hal Trait | Notes |
|------------|--------|--------------------|-------|
| GPIO | `gpio` | `InputPin`, `OutputPin`, `StatefulOutputPin` | Type-state pin modes, 5 ports (A-E) |
| UART | `uart` | `serial::Read`, `serial::Write`, `embedded-io` | UART0-2, FIFO, DMA |
| SPI | `spi` | `SpiBus` | DSPI, baud rate calc, a different SCK rate per transaction (`set_baud`), DMA (PUSHR) |
| I2C | `i2c` | `I2c` | 7-bit addressing, I2C0 (+I2C1 on mk20d7) |
| PWM | `pwm` | `SetDutyCycle` | FTM0-2, combined mode, dead-time, input capture, output compare, quadrature decoder |
| ADC | `adc` | *(HAL-specific)* | Calibration, averaging, DMA, PDB-triggered scans: `start_continuous_scan` (1-2 channels, one DMA channel; fixed in 0.3.2) and `start_multi_channel_scan` (3+ channels) |
| PIT | `timer` | *(HAL-specific)* | 4-channel periodic interrupt timer |
| DMA | `dma` | *(HAL-specific)* | eDMA + DMAMUX, channel linking, scatter-gather, waits with a DWT-cycle timeout |
| USB | `usb` | `usb-device::UsbBus` | Full-speed device, ping-pong buffers, `poll()` from the USB0 interrupt, SOF tick. Use `max_packet_size_0(64)`. 16 endpoints (4 with `usb-endpoints-4`); `UsbBus::with_buffers` takes only the packet buffers the endpoints need |
| DAC | `dac` | *(HAL-specific)* | 12-bit, mk20d7 only |
| Flash | `flash` | `NorFlash`, `ReadNorFlash` | FTFL, 2 KB sectors |
| EEPROM | `eeprom` | *(HAL-specific)* | FlexMemory emulated EEPROM |
| CMP | `cmp` | *(HAL-specific)* | 3 comparators, internal 6-bit DAC |
| RTC | `rtc` | *(HAL-specific)* | 32.768 kHz, alarm, seconds counter |
| LPTMR | `lptmr` | *(HAL-specific)* | Low-power timer, multiple clock sources |
| CRC | `crc_module` | *(HAL-specific)* | Hardware CRC-16/CRC-32 |
| PDB | `pdb` | *(HAL-specific)* | Programmable delay block for ADC triggering |
| Clocks | `clocks` | | MCG PLL config, 72/96/120 MHz presets (mk20d7) |
| Delay | `delay` | `DelayNs` | SysTick-based |
| Power | `power` | *(HAL-specific)* | Wait, Stop, VLPR, VLPS, LLS, VLLS modes |
| LLWU | `llwu` | *(HAL-specific)* | Low-leakage wakeup unit |
| Watchdog | `watchdog` | | Disable only. Must be unlocked within 256 bus cycles of reset — use `#[pre_init]`, see `WdogExt` |

## Feature Flags

| Feature | Description |
|---------|-------------|
| `mk20d7` | MK20DX256 / Teensy 3.1/3.2 (default) |
| `mk20d5` | MK20DX128 / Teensy 3.0 |
| `rt` | Cortex-M runtime (`cortex-m-rt`) with interrupt vectors |
| `defmt` | `defmt::Format` derives on error and status types |
| `async` | Async support via `embassy-sync` + `embedded-hal-async` |
| `embassy-usb` | Embassy full-speed USB device driver for USB0 |
| `critical-section` | Forward `critical-section` feature to the PAC |
| `usb-endpoints-4` | USB endpoints 0-3 only: 1,152 B of USB RAM in place of 4,608 B (640 B with `UsbBus::with_buffers` for EP0 + EP1 OUT/IN) |

Features `mk20d5` and `mk20d7` are **mutually exclusive** — selecting both
is a compile error.

## Embassy USB

Enable `embassy-usb` and pass `usb::embassy::Driver` to an Embassy USB
builder. Bind the USB0 vector to `usb::embassy::on_interrupt()` before
constructing the driver. The driver unmasks USB0 when the device starts.
Supply a critical-section implementation, for example
`cortex-m/critical-section-single-core`. Use 64 bytes for EP0.

The driver supports full-speed bulk and interrupt endpoints. USB0 has
one stall bit per endpoint number, so each IN or OUT direction uses a
separate number. With `usb-endpoints-4`, EP0 leaves three numbers for
class endpoints. For `Driver::with_buffers`, budget four buffers for
EP0 plus two per class endpoint and subtract `UsbBus::TAIL_BUFFERS`.

### USB remote wakeup

With Embassy, use `UsbDevice::remote_wakeup().await` and advertise remote
wakeup in the USB configuration. With `usb-device`, set
`supports_remote_wakeup(true)` on the builder and call
`mk20dx_hal::usb::UsbBus::remote_wakeup(&device)` from the context that
polls the device. Both paths require the host to arm remote wakeup.
Keep USB and the configured core clock running during suspend so the
controller can signal resume.

### Teensy USB validation

The [CDC echo fixture](examples/embassy-usb-cdc) exercises Embassy USB
without RMK or an Embassy time driver. It uses a pull-up on Teensy pin 2
(PTD0). Momentarily connect pin 2 to GND to request remote wakeup.

Build from the repository root and flash the HEX using the loader for
your Teensy model.

```sh
# Teensy 3.0 (MK20DX128)
cargo build --release --manifest-path examples/embassy-usb-cdc/Cargo.toml \
  --target-dir target/usb-cdc --no-default-features --features mk20d5,usb-endpoints-4

# Teensy 3.1 or 3.2 (MK20DX256)
cargo build --release --manifest-path examples/embassy-usb-cdc/Cargo.toml \
  --target-dir target/usb-cdc

arm-none-eabi-objcopy -O ihex \
  target/usb-cdc/thumbv7em-none-eabi/release/mk20dx-embassy-usb-cdc teensy-usb-echo.hex
```

On a USB host, use the following checks. A Beagle USB 12 trace can show
enumeration, control requests and when packet traffic resumes.

- Verify 64-byte EP0 and CDC enumeration at full speed. Check that the
  SET_ADDRESS status stage completes before the address changes.
- Open the serial port in raw mode with local echo disabled. Check the
  returned bytes for short, exactly 64-byte, and multi-packet writes.
  Close and reopen the port, then repeat after a USB reset or reconnect.
- Suspend the device with remote wakeup armed. Confirm that the host sent
  `SET_FEATURE(DEVICE_REMOTE_WAKEUP)`. Pulse pin 2 and verify that the host
  resumes polling and echo still works at the same USB address. Repeat with
  host-initiated resume and with remote wakeup disabled. In the disabled
  case, the pin should leave the device suspended.
- Verify the device's 1–15 ms resume drive and host handoff with a
  capture that exposes the electrical signaling. A packet trace verifies
  the resumed transfers. Record the chip, firmware revision, wakeup
  setting and trace with the result.

On Linux, the USB device's sysfs `power/wakeup` setting controls whether
remote wakeup is enabled at the next suspend. `power/control=auto` permits
runtime suspend and `power/runtime_status` reports its state. Host and
class-driver policy determine when the port suspends.
[Linux USB power management](https://docs.kernel.org/driver-api/usb/power-management.html)

## Building

```bash
cargo check                                              # Teensy 3.1/3.2 (default)
cargo check --no-default-features --features mk20d5      # Teensy 3.0
cargo check --features rt                                 # With runtime support
cargo check --features async                              # With async support
```

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT License ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)

at your option.
