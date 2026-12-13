//! External Watchdog Monitor (EWM) driver.
//!
//! The EWM is an independent, 1 kHz LPO-clocked windowed watchdog designed to
//! monitor the MCU and assert an external `EWM_OUT_b` safety pin (and optional
//! interrupt) without resetting the CPU directly.
//!
//! **Write-once hardware note (RM §22.3):** `CMPL`, `CMPH`, and the enable/input
//! bits of `CTRL` (`EWMEN`, `ASSIN`, `INEN`) can only be written **once** after
//! reset. Always configure `compare_low` and `compare_high` before enabling.
//!
//! Reference: K20P64M50SF0RM Chapter 22 (EWM).

use crate::pac;

/// External Watchdog Monitor configuration (`EWM`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EwmConfig {
    /// Minimum service window in 1 kHz LPO cycles (`CMPL`, `0..=254`).
    /// Calling `feed()` before the counter reaches `compare_low` asserts `EWM_OUT_b`.
    pub compare_low: u8,
    /// Maximum service window in 1 kHz LPO cycles (`CMPH`, `1..=254`; must exceed `compare_low`).
    /// Failing to call `feed()` before the counter reaches `compare_high` asserts `EWM_OUT_b`.
    pub compare_high: u8,
    /// Enable the external `EWM_IN` fault-input pin (`CTRL[INEN]`).
    pub input_enable: bool,
    /// `EWM_IN` assertion polarity (`CTRL[ASSIN]`): `false` = active-low (0), `true` = active-high (1).
    pub input_assert_high: bool,
    /// Enable the EWM interrupt (shared with the `Watchdog` NVIC vector) when `EWM_OUT_b` asserts.
    pub interrupt_enable: bool,
}

impl EwmConfig {
    /// Create a basic EWM configuration with `compare_low = 0` and the given
    /// timeout window in ~ms (`compare_high`, 1..=254 LPO ticks), external input disabled.
    pub const fn window_ms(compare_low: u8, compare_high: u8) -> Self {
        Self {
            compare_low,
            compare_high,
            input_enable: false,
            input_assert_high: false,
            interrupt_enable: false,
        }
    }
}

/// External Watchdog Monitor driver handle.
pub struct Ewm {
    _private: (),
}

/// Extension trait to initialize EWM from `pac::Ewm`.
pub trait EwmExt {
    /// Enable the EWM clock gate, program write-once `CMPL`/`CMPH`/`CTRL`, and
    /// return an active [`Ewm`] handle.
    ///
    /// # Panics
    ///
    /// Panics if `config.compare_high == 0xFF` or `config.compare_low >= config.compare_high`.
    fn configure(self, config: EwmConfig, sim: &pac::Sim) -> Ewm;
}

impl EwmExt for pac::Ewm {
    fn configure(self, config: EwmConfig, sim: &pac::Sim) -> Ewm {
        assert!(
            config.compare_high < 0xFF && config.compare_low < config.compare_high,
            "EWM requires compare_low < compare_high < 0xFF"
        );

        // Enable EWM clock gate (SIM_SCGC4[EWM])
        sim.scgc4().modify(|_, w| w.ewm().enabled());

        // Write compare registers BEFORE enabling EWMEN (all are write-once per RM §22.3)
        self.cmpl()
            .write(|w| unsafe { w.comparel().bits(config.compare_low) });
        self.cmph()
            .write(|w| unsafe { w.compareh().bits(config.compare_high) });

        // Enable EWM and set write-once input/polarity + interrupt bits
        self.ctrl().write(|w| {
            w.ewmen()
                .set_bit()
                .assin()
                .bit(config.input_assert_high)
                .inen()
                .bit(config.input_enable)
                .inten()
                .bit(config.interrupt_enable)
        });

        Ewm { _private: () }
    }
}

impl Ewm {
    fn regs() -> &'static pac::ewm::RegisterBlock {
        // SAFETY: PAC Ewm was consumed by EwmExt::configure.
        unsafe { &*pac::Ewm::PTR }
    }

    /// Service (feed) the EWM counter by writing `0xB4` then `0x2C` to `EWM_SERV`.
    ///
    /// Must be called within the configured `[compare_low, compare_high)` LPO tick window.
    pub fn feed(&mut self) {
        let ewm = Self::regs();
        cortex_m::interrupt::free(|_| unsafe {
            ewm.serv().write(|w| w.service().bits(0xB4));
            ewm.serv().write(|w| w.service().bits(0x2C));
        });
    }

    /// Returns `true` if EWM is enabled (`CTRL[EWMEN]`).
    pub fn is_enabled(&self) -> bool {
        Self::regs().ctrl().read().ewmen().bit_is_set()
    }

    /// Read the configured `(compare_low, compare_high)` window thresholds.
    pub fn window(&self) -> (u8, u8) {
        let ewm = Self::regs();
        (
            ewm.cmpl().read().comparel().bits(),
            ewm.cmph().read().compareh().bits(),
        )
    }

    /// Enable or disable the EWM interrupt (`CTRL[INTEN]`).
    ///
    /// Note: per RM §22.3.1, clearing `INTEN` clears an active EWM interrupt request.
    pub fn set_interrupt_enabled(&mut self, enabled: bool) {
        Self::regs().ctrl().modify(|_, w| w.inten().bit(enabled));
    }

    /// Returns `true` if the EWM interrupt is currently enabled (`CTRL[INTEN]`).
    pub fn interrupt_enabled(&self) -> bool {
        Self::regs().ctrl().read().inten().bit_is_set()
    }

    /// Release the EWM peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Ewm {
        pac::Ewm::steal()
    }
}

#[cfg(feature = "async")]
mod async_ewm {
    use super::*;
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static EWM_WAKER: AtomicWaker = AtomicWaker::new();
    static EWM_FIRED: AtomicBool = AtomicBool::new(false);

    /// Interrupt handler helper for EWM (shares the `Watchdog` interrupt vector on K20).
    ///
    /// Clears `CTRL[INTEN]` to deassert the EWM interrupt and wakes any registered task.
    pub fn on_ewm_interrupt() {
        let ewm = unsafe { &*pac::Ewm::PTR };
        if ewm.ctrl().read().inten().bit_is_set() {
            ewm.ctrl().modify(|_, w| w.inten().clear_bit());
            EWM_FIRED.store(true, Ordering::Release);
            EWM_WAKER.wake();
        }
    }

    impl Ewm {
        /// Asynchronously wait for the EWM fault/timeout interrupt.
        ///
        /// Requires `pac::Interrupt::Watchdog` to be unmasked in NVIC and wired
        /// to [`on_ewm_interrupt`].
        pub async fn wait_interrupt(&mut self) {
            EWM_FIRED.store(false, Ordering::Release);
            self.set_interrupt_enabled(true);
            poll_fn(|cx| {
                EWM_WAKER.register(cx.waker());
                if EWM_FIRED.swap(false, Ordering::AcqRel) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await
        }
    }
}

#[cfg(feature = "async")]
pub use async_ewm::on_ewm_interrupt;
