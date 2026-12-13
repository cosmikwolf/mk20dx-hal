#![no_std]

// Ensure exactly one chip variant is selected
#[cfg(all(feature = "mk20d5", feature = "mk20d7"))]
compile_error!("Features `mk20d5` and `mk20d7` are mutually exclusive. Select only one.");

#[cfg(not(any(feature = "mk20d5", feature = "mk20d7")))]
compile_error!("Either feature `mk20d5` or `mk20d7` must be enabled.");

// Re-export the selected PAC
#[cfg(feature = "mk20d5")]
pub use mk20d5 as pac;
#[cfg(feature = "mk20d7")]
pub use mk20d7 as pac;

/// Interrupt enum re-export for use with `#[cortex_m_rt::interrupt]`.
///
/// svd2rust 0.37 places the `Interrupt` enum at the PAC crate root
/// without a `pub mod interrupt` wrapper. The `#[interrupt]` macro
/// expects `interrupt::VARIANT` to resolve, so this module bridges
/// that gap.
///
/// ```ignore
/// use mk20dx_hal::interrupt;
///
/// #[cortex_m_rt::interrupt]
/// fn PIT0() {
///     mk20dx_hal::timer::on_pit0_interrupt();
/// }
/// ```
pub mod interrupt {
    pub use crate::pac::Interrupt::*;
}

/// Re-exports that complete the `#[rtic::app(device = ...)]` contract.
///
/// RTIC resolves three things from whatever path is given as `device`:
/// `interrupt` (the module above), `Peripherals`, and `NVIC_PRIO_BITS`
/// (which it uses to compute BASEPRI ceilings for shared resources).
///
/// The PAC has the latter two but not the module; this crate has the
/// module but, until now, not the latter two. Neither alone satisfied
/// the contract, so an RTIC application had to hand-roll a join module.
/// With these, `device = mk20dx_hal` works directly.
///
/// ```ignore
/// #[rtic::app(device = mk20dx_hal, dispatchers = [CAN0_ORed_Message_buffer])]
/// mod app { /* ... */ }
/// ```
pub use crate::pac::{Peripherals, NVIC_PRIO_BITS};

pub mod adc;
pub mod clocks;
pub mod cmp;
pub mod crc_module;
#[cfg(feature = "mk20d7")]
pub mod dac;
pub mod delay;
pub mod dma;
pub mod eeprom;
pub mod flash;
pub mod flash_config;
pub mod fmc;
pub mod gpio;
pub mod i2c;
// No feature gate needed — PDB0 exists on both mk20d5 and mk20d7
pub mod llwu;
pub mod lptmr;
pub mod pdb;
pub mod pmc;
pub mod power;
pub mod prelude;
pub mod pwm;
pub mod rcm;
pub mod regfile;
pub mod rtc;
pub mod sim;
pub mod spi;
pub mod time;
pub mod timer;
pub mod uart;
pub mod usb;
pub mod watchdog;

// Re-export cortex-m for convenience
pub use cortex_m;
