#![no_std]
#![no_main]

use cortex_m::peripheral::NVIC;
use embassy_futures::{
    join::join,
    select::{Either, select},
};
use embassy_usb::{
    Builder, Config,
    class::cdc_acm::{CdcAcmClass, State},
};
use embedded_hal_async::digital::Wait;
use mk20dx_hal::{
    gpio, interrupt, pac,
    prelude::*,
    usb::{UsbBuffer, UsbBus, embassy},
};

const PACKET_SIZE: usize = 64;
// EP0 uses four buffers. CDC needs three directions, at two buffers each.
const BUFFER_COUNT: usize = 10 - UsbBus::TAIL_BUFFERS;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    loop {
        cortex_m::asm::bkpt();
    }
}

// Disable the watchdog before the runtime initializes RAM. On both MK20
// variants WDOG starts at 0x40052000 and UNLOCK is at offset 0x0e.
core::arch::global_asm!(
    r#"
    .section .text.__pre_init,"ax",%progbits
    .global __pre_init
    .thumb_func
__pre_init:
    ldr r0, =0x40052000
    movw r1, #0xc520
    strh r1, [r0, #0x0e]
    movw r1, #0xd928
    strh r1, [r0, #0x0e]
    nop
    nop
    ldrh r1, [r0]
    bic r1, r1, #1
    strh r1, [r0]
    bx lr
    .size __pre_init, .-__pre_init
"#
);

#[cortex_m_rt::interrupt]
fn USB0() {
    embassy::on_interrupt();
}

#[cortex_m_rt::interrupt]
fn PORTD() {
    gpio::on_portd_interrupt();
}

#[embassy_executor::main]
async fn main(_spawner: embassy_executor::Spawner) {
    let dp = pac::Peripherals::take().unwrap();
    #[cfg(feature = "mk20d5")]
    let osc = dp.osc0;
    #[cfg(feature = "mk20d7")]
    let osc = dp.osc;
    let clocks = dp.mcg.constrain().freeze(osc, &dp.sim);
    let portd = dp.portd.split(dp.ptd, &dp.sim);
    let mut wake_pin = portd.pd0.into_pull_up_input();
    // SAFETY: Both vectors are bound above. The USB driver unmasks USB0.
    let driver = unsafe {
        NVIC::unmask(pac::Interrupt::PORTD);
        let buffers = cortex_m::singleton!(
            : [UsbBuffer; BUFFER_COUNT] = [UsbBuffer::new(); BUFFER_COUNT]
        )
        .unwrap();
        embassy::Driver::with_buffers(dp.usb0, &dp.sim, &clocks, buffers)
    };

    // Example VID/PID for local testing.
    let mut config = Config::new(0xcafe, 0x4020);
    config.manufacturer = Some("mk20dx-hal");
    config.product = Some("MK20 USB echo");
    config.serial_number = Some("mk20-usb-echo");
    config.max_packet_size_0 = PACKET_SIZE as u8;
    config.supports_remote_wakeup = true;

    let mut config_descriptor = [0; 128];
    let mut bos_descriptor = [0; 32];
    let mut control_buffer = [0; PACKET_SIZE];
    let mut state = State::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buffer,
    );
    let mut class = CdcAcmClass::new(&mut builder, &mut state, PACKET_SIZE as u16);
    let mut device = builder.build();

    let usb = async {
        loop {
            device.run_until_suspend().await;
            while let Either::Second(Ok(())) =
                select(device.wait_resume(), wake_pin.wait_for_falling_edge()).await
            {
                if device.remote_wakeup().await.is_ok() {
                    break;
                }
            }
        }
    };

    let echo = async {
        let mut buffer = [0; PACKET_SIZE];
        loop {
            class.wait_connection().await;
            while let Ok(count) = class.read_packet(&mut buffer).await {
                if class.write_packet(&buffer[..count]).await.is_err() {
                    break;
                }
                if count == PACKET_SIZE && class.write_packet(&[]).await.is_err() {
                    break;
                }
            }
        }
    };

    join(usb, echo).await;
}
