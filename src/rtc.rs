//! Real-Time Clock (RTC) driver.
//!
//! The RTC uses an independent 32.768 kHz crystal oscillator (present on
//! all Teensy 3.x boards) and counts seconds in a 32-bit register. When
//! powered by VBAT, the RTC maintains time across resets.
//!
//! # Usage
//!
//! ```no_run
//! use mk20dx_hal::prelude::*;
//!
//! let dp = pac::Peripherals::take().unwrap();
//! // ... disable watchdog, configure clocks ...
//! let mut rtc = dp.rtc.rtc(&dp.sim);
//!
//! if !rtc.time_is_valid() {
//!     rtc.set_time(1700000000); // set to a known epoch
//! }
//! let now = rtc.seconds().unwrap();
//! ```

use crate::pac;

/// Error returned when reading time while the Time Invalid Flag is set.
///
/// This occurs after initial power-on (before time has been set) or
/// after a software reset of the RTC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TimeInvalid;

/// Snapshot of the RTC register write-lock bits (`RTC_LR`, RM §39.2.8).
///
/// Once a lock bit is locked (`true`), writes to the corresponding register
/// are ignored until a VBAT POR or RTC software reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RtcLockStatus {
    /// Time Compensation Register (`TCR`) is locked (`LR[TCL] == 0`).
    pub time_compensation_locked: bool,
    /// Control Register (`CR`) is locked (`LR[CRL] == 0`).
    pub control_locked: bool,
    /// Status Register (`SR`) is locked (`LR[SRL] == 0`).
    pub status_locked: bool,
    /// Lock Register (`LR`) itself is locked (`LR[LRL] == 0`).
    pub lock_register_locked: bool,
}

/// Real-Time Clock driver.
pub struct Rtc {
    _private: (),
}

/// Extension trait to initialize the RTC from the PAC peripheral.
pub trait RtcExt {
    /// Enable the RTC clock gate and 32.768 kHz oscillator.
    ///
    /// Preserves existing time if VBAT was maintained. Enables the
    /// oscillator with ~10 pF load capacitance (SC8P + SC2P) if not
    /// already running. Disables all interrupts. Starts the counter
    /// if time is valid.
    ///
    /// Does NOT block for the ~500 ms oscillator startup time.
    fn rtc(self, sim: &pac::Sim) -> Rtc;
}

impl RtcExt for pac::Rtc {
    fn rtc(self, sim: &pac::Sim) -> Rtc {
        // Enable RTC clock gate (SIM SCGC6)
        sim.scgc6().modify(|_, w| w.rtc().enabled());

        let rtc = unsafe { &*pac::Rtc::PTR };

        // Clear software reset if set
        if rtc.cr().read().swr().is_1() {
            rtc.cr().modify(|_, w| w.swr()._0());
        }

        // Enable 32.768 kHz oscillator with ~10 pF load caps if not already running
        if rtc.cr().read().osce().is_0() {
            rtc.cr().modify(|_, w| {
                w.osce()._1()   // enable oscillator
                 .sc8p()._1()   // 8 pF
                 .sc2p()._1()   // 2 pF (total ~10 pF)
            });
        }

        // Disable all interrupts
        rtc.ier().write(|w| {
            w.tiie()._0()
             .toie()._0()
             .taie()._0()
             .tsie()._0()
        });

        // Start counter if time is valid (TIF == 0)
        if rtc.sr().read().tif().is_0() && rtc.sr().read().tce().is_0() {
            rtc.sr().write(|w| w.tce()._1());
        }

        Rtc { _private: () }
    }
}

impl Rtc {
    fn regs() -> &'static <pac::Rtc as core::ops::Deref>::Target {
        unsafe { &*pac::Rtc::PTR }
    }

    /// Returns `true` if the time is valid (TIF is not set).
    ///
    /// Time becomes invalid after initial power-on or software reset
    /// until `set_time()` is called.
    pub fn time_is_valid(&self) -> bool {
        Self::regs().sr().read().tif().is_0()
    }

    /// Read the current seconds counter.
    ///
    /// Returns `Err(TimeInvalid)` if the Time Invalid Flag is set,
    /// meaning the time has not been initialized.
    pub fn seconds(&self) -> Result<u32, TimeInvalid> {
        let rtc = Self::regs();
        if rtc.sr().read().tif().is_1() {
            return Err(TimeInvalid);
        }
        Ok(rtc.tsr().read().tsr().bits())
    }

    /// Set the seconds counter to the given value.
    ///
    /// The time counter must be disabled to write TSR, so this method
    /// temporarily disables the counter, writes the value, then
    /// re-enables it.
    pub fn set_time(&mut self, seconds: u32) {
        let rtc = Self::regs();

        // Disable counter (TCE=0) — required before writing TSR
        rtc.sr().write(|w| w.tce()._0());

        // Write time seconds register
        rtc.tsr().write(|w| unsafe { w.tsr().bits(seconds) });

        // Re-enable counter
        rtc.sr().write(|w| w.tce()._1());
    }

    /// Set the alarm time (in seconds).
    ///
    /// When the seconds counter matches this value, the Time Alarm Flag
    /// (TAF) is set. Enable the alarm interrupt with
    /// Set the alarm to fire at an absolute seconds value.
    ///
    /// Writing TAR also clears any pending alarm flag.
    ///
    /// **The alarm fires one second later than the value written.** TAF is
    /// set when TSR *matches* TAR and then increments (K20 RM ch.36), so an
    /// alarm armed for `t` asserts as TSR becomes `t + 1`. Measured on
    /// hardware: armed at TSR=1700000003 for TAR=1700000005, TAF set at
    /// TSR=1700000006 — three seconds for a "+2" alarm. Subtract one from
    /// the target if you need it to fire on `t` itself.
    ///
    /// This is the part's behaviour, not a timebase error: the 32.768 kHz
    /// prescaler measures 16386 counts per 500 ms against a 16384 ideal.
    pub fn set_alarm(&mut self, seconds: u32) {
        let rtc = Self::regs();
        rtc.tar().write(|w| unsafe { w.tar().bits(seconds) });
    }

    /// Returns `true` if the alarm has fired (TAF is set).
    pub fn alarm_fired(&self) -> bool {
        Self::regs().sr().read().taf().is_1()
    }

    /// Clear the alarm by writing 0 to TAR (clears TAF).
    pub fn clear_alarm(&mut self) {
        let rtc = Self::regs();
        rtc.tar().write(|w| unsafe { w.tar().bits(0) });
    }

    /// Enable the time alarm interrupt (TAIE).
    pub fn enable_alarm_interrupt(&mut self) {
        Self::regs().ier().modify(|_, w| w.taie()._1());
    }

    /// Disable the time alarm interrupt (TAIE).
    pub fn disable_alarm_interrupt(&mut self) {
        Self::regs().ier().modify(|_, w| w.taie()._0());
    }

    /// Enable the seconds interrupt (TSIE).
    ///
    /// Fires once per second when the counter increments.
    pub fn enable_seconds_interrupt(&mut self) {
        Self::regs().ier().modify(|_, w| w.tsie()._1());
    }

    /// Disable the seconds interrupt (TSIE).
    pub fn disable_seconds_interrupt(&mut self) {
        Self::regs().ier().modify(|_, w| w.tsie()._0());
    }

    /// Enable the time counter (TCE=1).
    pub fn enable(&mut self) {
        Self::regs().sr().write(|w| w.tce()._1());
    }

    /// Disable the time counter (TCE=0).
    pub fn disable(&mut self) {
        Self::regs().sr().write(|w| w.tce()._0());
    }

    /// Read the 15-bit 32.768 kHz sub-second prescaler register (`TPR`).
    pub fn prescaler(&self) -> u16 {
        Self::regs().tpr().read().tpr().bits()
    }

    /// Configure RTC crystal drift compensation (`TCR[TCR]` and `TCR[CIR]`, RM §39.2.5).
    ///
    /// - `compensation`: signed 8-bit compensation (`-128..=127`). Each positive count
    ///   subtracts one 32.768 kHz cycle from the prescaler (speeds up the clock: `32768 - comp`);
    ///   each negative count adds a cycle (slows down the clock: `32768 - comp`).
    /// - `interval_secs`: compensation interval (`CIR`: applied once every `interval_secs + 1` seconds).
    pub fn set_compensation(&mut self, compensation: i8, interval_secs: u8) {
        Self::regs().tcr().write(|w| unsafe {
            w.tcr()
                .bits(compensation as u8)
                .cir()
                .bits(interval_secs)
        });
    }

    /// Read the configured `(compensation, interval_secs)` from `TCR[TCR, CIR]`.
    pub fn compensation(&self) -> (i8, u8) {
        let r = Self::regs().tcr().read();
        (r.tcr().bits() as i8, r.cir().bits())
    }

    /// Read the active hardware `(current_compensation, remaining_interval)` from `TCR[TCV, CIC]`.
    pub fn compensation_status(&self) -> (i8, u8) {
        let r = Self::regs().tcr().read();
        (r.tcv().bits() as i8, r.cic().bits())
    }

    /// Enable or disable outputting the 32.768 kHz clock to other peripherals (`CR[CLKO]`).
    ///
    /// Note: hardware polarity is inverted (`CLKO = 0` enables output, `CLKO = 1` disables it).
    pub fn set_clkout_enabled(&mut self, enabled: bool) {
        Self::regs().cr().modify(|_, w| {
            if enabled {
                w.clko()._0()
            } else {
                w.clko()._1()
            }
        });
    }

    /// Returns `true` if the 32.768 kHz clock output to other peripherals is enabled (`CR[CLKO] == 0`).
    pub fn clkout_enabled(&self) -> bool {
        Self::regs().cr().read().clko().is_0()
    }

    /// Configure the internal crystal oscillator load capacitance (`CR[SC2P, SC4P, SC8P, SC16P]`).
    ///
    /// `pf` is rounded down to an even value in `0..=30` pF.
    pub fn set_load_capacitance_pf(&mut self, pf: u8) {
        let clamped = pf.min(30);
        Self::regs().cr().modify(|_, w| {
            w.sc2p()
                .bit((clamped & 2) != 0)
                .sc4p()
                .bit((clamped & 4) != 0)
                .sc8p()
                .bit((clamped & 8) != 0)
                .sc16p()
                .bit((clamped & 16) != 0)
        });
    }

    /// Read the current RTC register write-lock state (`RTC_LR`).
    pub fn lock_status(&self) -> RtcLockStatus {
        let lr = Self::regs().lr().read();
        RtcLockStatus {
            time_compensation_locked: lr.tcl().is_0(),
            control_locked: lr.crl().is_0(),
            status_locked: lr.srl().is_0(),
            lock_register_locked: lr.lrl().is_0(),
        }
    }

    /// Lock the Time Compensation Register (`LR[TCL] = 0`) until VBAT POR or `software_reset()`.
    pub fn lock_time_compensation(&mut self) {
        Self::regs().lr().modify(|_, w| w.tcl()._0());
    }

    /// Lock the Control Register (`LR[CRL] = 0`) until VBAT POR or `software_reset()`.
    pub fn lock_control(&mut self) {
        Self::regs().lr().modify(|_, w| w.crl()._0());
    }

    /// Lock the Status Register (`LR[SRL] = 0`) until VBAT POR or `software_reset()`.
    pub fn lock_status_register(&mut self) {
        Self::regs().lr().modify(|_, w| w.srl()._0());
    }

    /// Lock the Lock Register itself (`LR[LRL] = 0`) until VBAT POR or `software_reset()`.
    pub fn lock_lock_register(&mut self) {
        Self::regs().lr().modify(|_, w| w.lrl()._0());
    }

    /// Perform an RTC software reset (`CR[SWR] = 1`, then `0`), clearing all RTC
    /// registers (including lock bits) and re-enabling the 32.768 kHz oscillator.
    ///
    /// Note: `time_is_valid()` becomes `false` until [`set_time`](Rtc::set_time) is called.
    pub fn software_reset(&mut self) {
        let rtc = Self::regs();
        // RM §39.2.6: Set SWR=1 to reset all RTC registers, then clear SWR=0 in
        // a separate write BEFORE modifying other CR bits (writes while SWR=1
        // are ignored). Also clear IER since SWR resets TIIE/TOIE/TAIE to 1.
        rtc.cr().write(|w| w.swr()._1());
        rtc.cr().write(|w| w.swr()._0());
        rtc.ier()
            .write(|w| w.tiie()._0().toie()._0().taie()._0().tsie()._0());
        rtc.cr().write(|w| w.osce()._1().sc8p()._1().sc2p()._1());
    }

    /// Release the RTC peripheral, returning the PAC type.
    ///
    /// The RTC counter continues running — this does not disable the clock
    /// or oscillator, preserving timekeeping.
    ///
    /// # Safety
    ///
    /// The caller must ensure no other code holds a reference to this
    /// peripheral's registers.
    pub unsafe fn release(self) -> pac::Rtc {
        pac::Rtc::steal()
    }
}

#[cfg(feature = "async")]
mod async_rtc {
    use super::*;
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static RTC_ALARM_WAKER: AtomicWaker = AtomicWaker::new();
    static RTC_ALARM_FIRED: AtomicBool = AtomicBool::new(false);
    static RTC_SECONDS_WAKER: AtomicWaker = AtomicWaker::new();
    static RTC_SECONDS_FIRED: AtomicBool = AtomicBool::new(false);

    /// Interrupt handler helper for `pac::Interrupt::RTC` (alarm/invalid/overflow).
    ///
    /// Disables `IER[TAIE]` to prevent interrupt re-entry (leaving `TAF` readable
    /// until `clear_alarm()` / `set_alarm()`) and wakes any task awaiting [`Rtc::wait_alarm`].
    pub fn on_rtc_alarm_interrupt() {
        let rtc = Rtc::regs();
        let sr = rtc.sr().read();
        if sr.taf().is_1() {
            rtc.ier().modify(|_, w| w.taie()._0());
            RTC_ALARM_FIRED.store(true, Ordering::Release);
            RTC_ALARM_WAKER.wake();
        }
        if sr.tif().is_1() {
            rtc.ier().modify(|_, w| w.tiie()._0());
        }
        if sr.tof().is_1() {
            rtc.ier().modify(|_, w| w.toie()._0());
        }
    }

    /// Interrupt handler helper for `pac::Interrupt::RTC_Seconds`.
    ///
    /// Disables `IER[TSIE]` and wakes any task awaiting [`Rtc::wait_second`].
    pub fn on_rtc_seconds_interrupt() {
        let rtc = Rtc::regs();
        rtc.ier().modify(|_, w| w.tsie()._0());
        RTC_SECONDS_FIRED.store(true, Ordering::Release);
        RTC_SECONDS_WAKER.wake();
    }

    impl Rtc {
        /// Asynchronously wait for the RTC alarm to fire at `alarm_seconds`.
        ///
        /// Remember K20 hardware sets `TAF` when `TSR` matches `TAR` and then
        /// increments (i.e. as `TSR` becomes `alarm_seconds + 1`). Requires
        /// `pac::Interrupt::RTC` unmasked and wired to [`on_rtc_alarm_interrupt`].
        pub async fn wait_alarm(&mut self, alarm_seconds: u32) {
            RTC_ALARM_FIRED.store(false, Ordering::Release);
            self.set_alarm(alarm_seconds);
            self.enable_alarm_interrupt();
            poll_fn(|cx| {
                RTC_ALARM_WAKER.register(cx.waker());
                if RTC_ALARM_FIRED.swap(false, Ordering::AcqRel) || self.alarm_fired() {
                    self.disable_alarm_interrupt();
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await
        }

        /// Asynchronously wait for the next 1 Hz RTC seconds tick and return the
        /// new `seconds()` value.
        ///
        /// Requires `pac::Interrupt::RTC_Seconds` unmasked and wired to
        /// [`on_rtc_seconds_interrupt`].
        pub async fn wait_second(&mut self) -> Result<u32, TimeInvalid> {
            RTC_SECONDS_FIRED.store(false, Ordering::Release);
            self.enable_seconds_interrupt();
            poll_fn(|cx| {
                RTC_SECONDS_WAKER.register(cx.waker());
                if RTC_SECONDS_FIRED.swap(false, Ordering::AcqRel) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await;
            self.seconds()
        }
    }
}

#[cfg(feature = "async")]
pub use async_rtc::{on_rtc_alarm_interrupt, on_rtc_seconds_interrupt};
