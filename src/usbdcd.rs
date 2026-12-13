//! USB Device Charger Detection (`USBDCD`) driver.
//!
//! Implements USB Battery Charging (BC 1.1) charger type detection over the
//! USB D+/D- lines to classify an attached USB port as a Standard Downstream
//! Port (`SDP`), Charging Downstream Port (`CDP`), or Dedicated Charging Port
//! (`DCP`).
//!
//! **Ordering note:** Run charger detection *before* asserting the USB device
//! D+ pull-up (`USB0_CONTROL[DPPULLUPNONOTG] = 0`).
//!
//! Reference: K20P64M50SF0RM Chapter 41 (USBDCD).

use crate::clocks::Clocks;
use crate::pac;

/// Detected USB port / charger classification (`STATUS[SEQ_RES, SEQ_STAT]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ChargerType {
    /// Detection has not produced a result yet (`SEQ_RES = 0b00`).
    None,
    /// Standard Downstream Port (standard USB host, max 100/500 mA after enumeration).
    StandardHost,
    /// Charging port detected, charger type sub-phase (CDP vs DCP) still in progress.
    ChargingPort,
    /// Charging Downstream Port (host capable of data + up to 1.5 A charging).
    ChargingHost,
    /// Dedicated Charging Port (wall charger, shorted D+/D-).
    DedicatedCharger,
}

/// Charger detection state-machine phase (`STATUS[SEQ_STAT]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SequencePhase {
    /// Idle or data pin contact not yet detected (`0b00`).
    Idle,
    /// Data pin contact detection complete (`0b01`).
    DataPinContact,
    /// Primary charger detection complete (`0b10`).
    ChargerDetection,
    /// Secondary charger type detection complete (`0b11`).
    ChargerTypeDetection,
}

/// Snapshot of `USBDCD_STATUS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DcdStatus {
    /// Decoded charger classification.
    pub charger: ChargerType,
    /// Current state-machine phase.
    pub phase: SequencePhase,
    /// Hardware error flag (`STATUS[ERR]`).
    pub error: bool,
    /// Hardware 1-second timeout flag (`STATUS[TO]`).
    pub timeout: bool,
    /// Sequence currently running (`STATUS[ACTIVE]`).
    pub active: bool,
}

/// Error returned by blocking or async charger detection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DcdError {
    /// Sequence error occurred during `phase` (`STATUS[ERR] = 1`).
    SequenceError(SequencePhase),
    /// Data pin contact or detection timed out (`STATUS[TO] = 1`).
    Timeout,
}

/// USB Device Charger Detection (`USBDCD`) driver handle.
pub struct Usbdcd {
    bus_clk_hz: u32,
}

/// Extension trait to initialize `USBDCD` from `pac::Usbdcd`.
pub trait UsbdcdExt {
    /// Enable the USBDCD clock gate (`SIM_SCGC6[USBDCD]`), reset the module,
    /// configure `USBDCD_CLOCK` from `clocks.bus_clk()`, and return a [`Usbdcd`] handle.
    fn usbdcd(self, clocks: &Clocks, sim: &pac::Sim) -> Usbdcd;
}

impl UsbdcdExt for pac::Usbdcd {
    fn usbdcd(self, clocks: &Clocks, sim: &pac::Sim) -> Usbdcd {
        sim.scgc6().modify(|_, w| w.usbdcd().enabled());
        let mut dcd = Usbdcd {
            bus_clk_hz: clocks.bus_clk().to_raw(),
        };
        dcd.software_reset();
        dcd
    }
}

impl Usbdcd {
    fn regs() -> &'static pac::usbdcd::RegisterBlock {
        // SAFETY: PAC Usbdcd was consumed by UsbdcdExt::usbdcd.
        unsafe { &*pac::Usbdcd::PTR }
    }

    fn program_clock(&mut self) {
        let dcd = Self::regs();
        if self.bus_clk_hz >= 1_000_000 {
            let mhz = (self.bus_clk_hz / 1_000_000).clamp(1, 1023) as u16;
            dcd.clock()
                .write(|w| unsafe { w.clock_unit()._1().clock_speed().bits(mhz) });
        } else {
            let khz = (self.bus_clk_hz / 1_000).clamp(1, 1023) as u16;
            dcd.clock()
                .write(|w| unsafe { w.clock_unit()._0().clock_speed().bits(khz) });
        }
    }

    /// Perform a USBDCD software reset (`CONTROL[SR] = 1`), clear interrupts,
    /// and reprogram `USBDCD_CLOCK` from the bus clock.
    pub fn software_reset(&mut self) {
        let dcd = Self::regs();
        dcd.control().write(|w| w.sr()._1().ie()._0().iack()._1());
        self.program_clock();
    }

    /// Read the configured `(is_mhz, speed_value)` from `USBDCD_CLOCK`.
    pub fn clock_config(&self) -> (bool, u16) {
        let c = Self::regs().clock().read();
        (c.clock_unit().is_1(), c.clock_speed().bits())
    }

    /// Start the charger detection sequence (`CONTROL[START] = 1`).
    pub fn start(&mut self) {
        let dcd = Self::regs();
        let ie = dcd.control().read().ie().is_1();
        dcd.control()
            .write(|w| w.ie().bit(ie).iack()._1().start()._1());
    }

    /// Enable or disable the `USBDCD` interrupt (`CONTROL[IE]`).
    pub fn set_interrupt_enabled(&mut self, enabled: bool) {
        Self::regs()
            .control()
            .write(|w| w.ie().bit(enabled).iack()._0());
    }

    /// Returns `true` if `CONTROL[IF]` is set.
    pub fn interrupt_pending(&self) -> bool {
        Self::regs().control().read().if_().is_1()
    }

    /// Clear the `USBDCD` interrupt flag (`CONTROL[IACK] = 1`), preserving `IE`.
    pub fn clear_interrupt(&mut self) {
        let dcd = Self::regs();
        let ie = dcd.control().read().ie().is_1();
        dcd.control().write(|w| w.ie().bit(ie).iack()._1());
    }

    /// Read and decode `USBDCD_STATUS`.
    pub fn status(&self) -> DcdStatus {
        let s = Self::regs().status().read();
        let phase = match s.seq_stat().bits() {
            0 => SequencePhase::Idle,
            1 => SequencePhase::DataPinContact,
            2 => SequencePhase::ChargerDetection,
            _ => SequencePhase::ChargerTypeDetection,
        };
        let charger = match (s.seq_res().bits(), phase) {
            (0, _) => ChargerType::None,
            (1, _) => ChargerType::StandardHost,
            (2, SequencePhase::ChargerTypeDetection) => ChargerType::ChargingHost,
            (2, _) => ChargerType::ChargingPort,
            _ => ChargerType::DedicatedCharger,
        };
        DcdStatus {
            charger,
            phase,
            error: s.err().is_1(),
            timeout: s.to().is_1(),
            active: s.active().is_1(),
        }
    }

    /// Returns `true` while a detection sequence is active (`STATUS[ACTIVE]`).
    pub fn is_active(&self) -> bool {
        Self::regs().status().read().active().is_1()
    }

    /// Run a complete charger detection sequence, blocking until it completes,
    /// errors, or times out (~1 s if no USB host/charger is attached).
    pub fn detect_blocking(&mut self) -> Result<ChargerType, DcdError> {
        self.software_reset();
        self.start();
        loop {
            let st = self.status();
            if st.timeout {
                self.clear_interrupt();
                return Err(DcdError::Timeout);
            }
            if st.error {
                self.clear_interrupt();
                return Err(DcdError::SequenceError(st.phase));
            }
            if !st.active && st.charger != ChargerType::None {
                self.clear_interrupt();
                return Ok(st.charger);
            }
        }
    }

    /// Release the USBDCD peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Usbdcd {
        pac::Usbdcd::steal()
    }
}

#[cfg(feature = "async")]
mod async_usbdcd {
    use super::*;
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static USBDCD_WAKER: AtomicWaker = AtomicWaker::new();
    static USBDCD_IRQ: AtomicBool = AtomicBool::new(false);

    /// Interrupt handler helper for `pac::Interrupt::USBDCD`.
    ///
    /// Acknowledges `CONTROL[IACK]` (keeping `IE` enabled until detection completes)
    /// and wakes any awaiting task.
    pub fn on_usbdcd_interrupt() {
        let dcd = unsafe { &*pac::Usbdcd::PTR };
        if dcd.control().read().if_().is_1() {
            dcd.control().write(|w| w.ie()._0().iack()._1());
            USBDCD_IRQ.store(true, Ordering::Release);
            USBDCD_WAKER.wake();
        }
    }

    impl Usbdcd {
        /// Asynchronously run a charger detection sequence, yielding on `USBDCD`
        /// interrupts until complete, errored, or timed out.
        ///
        /// Requires `pac::Interrupt::USBDCD` unmasked in NVIC and wired to
        /// [`on_usbdcd_interrupt`].
        pub async fn detect_async(&mut self) -> Result<ChargerType, DcdError> {
            self.software_reset();
            USBDCD_IRQ.store(false, Ordering::Release);
            // Enable IE and start sequence
            Self::regs()
                .control()
                .write(|w| w.ie()._1().iack()._1().start()._1());

            poll_fn(|cx| {
                USBDCD_WAKER.register(cx.waker());
                let st = self.status();
                if st.timeout {
                    self.set_interrupt_enabled(false);
                    self.clear_interrupt();
                    return Poll::Ready(Err(DcdError::Timeout));
                }
                if st.error {
                    self.set_interrupt_enabled(false);
                    self.clear_interrupt();
                    return Poll::Ready(Err(DcdError::SequenceError(st.phase)));
                }
                if !st.active && st.charger != ChargerType::None {
                    self.set_interrupt_enabled(false);
                    self.clear_interrupt();
                    return Poll::Ready(Ok(st.charger));
                }
                // If an intermediate phase IRQ fired (e.g. primary detection done before
                // secondary finishes), re-arm IE to catch the final IRQ.
                if USBDCD_IRQ.swap(false, Ordering::AcqRel) {
                    self.set_interrupt_enabled(true);
                }
                Poll::Pending
            })
            .await
        }
    }
}

#[cfg(feature = "async")]
pub use async_usbdcd::on_usbdcd_interrupt;
