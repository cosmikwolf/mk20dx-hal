//! Power Management Controller (PMC) driver.
//!
//! Manages:
//! - Low-Voltage Detect (`LVDSC1`) and Low-Voltage Warning (`LVDSC2`) thresholds,
//!   flags, and interrupts (`LVD_LVW`)
//! - Internal bandgap buffer (`REGSC[BGBE]`, needed before sampling the internal
//!   bandgap channel on `ADC0`)
//! - Regulator status (`REGSC[REGONS]`)
//! - I/O isolation release (`REGSC[ACKISO]`), which **must** be called after
//!   waking from VLLS0–3 before reconfiguring I/O pins
//!
//! Reference: K20P64M50SF0RM Chapter 15 (PMC).

use crate::pac;

/// Low-Voltage Detect trip threshold (`LVDSC1[LVDV]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LvdThreshold {
    /// Low trip point (`0b00`, ~1.6 V typical).
    Low,
    /// High trip point (`0b01`, ~2.56 V typical).
    High,
}

/// Low-Voltage Warning trip threshold (`LVDSC2[LVWV]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LvwThreshold {
    /// Low trip point (`0b00`).
    Low,
    /// Mid-1 trip point (`0b01`).
    Mid1,
    /// Mid-2 trip point (`0b10`).
    Mid2,
    /// High trip point (`0b11`).
    High,
}

/// Low-Voltage Detect configuration (`LVDSC1`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LvdConfig {
    /// Trip threshold (`LVDV`).
    pub threshold: LvdThreshold,
    /// Generate a hardware reset on LVD (`LVDRE`; note: write-once after reset on K20!).
    pub reset_enable: bool,
    /// Generate an `LVD_LVW` interrupt on LVD (`LVDIE`).
    pub interrupt_enable: bool,
}

/// Low-Voltage Warning configuration (`LVDSC2`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LvwConfig {
    /// Warning threshold (`LVWV`).
    pub threshold: LvwThreshold,
    /// Generate an `LVD_LVW` interrupt on LVW (`LVWIE`).
    pub interrupt_enable: bool,
}

/// Power Management Controller driver.
pub struct Pmc {
    _private: (),
}

/// Extension trait to initialize PMC from `pac::Pmc`.
pub trait PmcExt {
    /// Consume `pac::Pmc` and return the HAL driver handle.
    fn pmc(self) -> Pmc;
}

impl PmcExt for pac::Pmc {
    fn pmc(self) -> Pmc {
        // PMC has no clock gate — always accessible.
        Pmc { _private: () }
    }
}

impl Pmc {
    fn regs() -> &'static pac::pmc::RegisterBlock {
        // SAFETY: PAC Pmc was consumed by PmcExt::pmc.
        unsafe { &*pac::Pmc::PTR }
    }

    /// Configure Low-Voltage Detect (`LVDSC1`).
    ///
    /// Note: `LVDRE` is write-once after reset per RM §15.5.1.
    pub fn configure_lvd(&mut self, cfg: LvdConfig) {
        Self::regs().lvdsc1().write(|w| {
            let w = match cfg.threshold {
                LvdThreshold::Low => w.lvdv()._00(),
                LvdThreshold::High => w.lvdv()._01(),
            };
            w.lvdre()
                .bit(cfg.reset_enable)
                .lvdie()
                .bit(cfg.interrupt_enable)
                .lvdack()
                .clear_bit()
        });
    }

    /// Returns `true` if a Low-Voltage Detect event is latched (`LVDSC1[LVDF]`).
    pub fn lvd_flag(&self) -> bool {
        Self::regs().lvdsc1().read().lvdf().is_1()
    }

    /// Acknowledge / clear the LVD flag (`LVDSC1[LVDACK] = 1`), preserving config bits.
    pub fn clear_lvd_flag(&mut self) {
        let r = Self::regs().lvdsc1().read().bits();
        // SAFETY: Preserves LVDV, LVDRE, LVDIE while setting LVDACK (bit 6).
        Self::regs()
            .lvdsc1()
            .write(|w| unsafe { w.bits(r | (1 << 6)) });
    }

    /// Configure Low-Voltage Warning (`LVDSC2`).
    pub fn configure_lvw(&mut self, cfg: LvwConfig) {
        Self::regs().lvdsc2().write(|w| {
            let w = match cfg.threshold {
                LvwThreshold::Low => w.lvwv()._00(),
                LvwThreshold::Mid1 => w.lvwv()._01(),
                LvwThreshold::Mid2 => w.lvwv()._10(),
                LvwThreshold::High => w.lvwv()._11(),
            };
            w.lvwie().bit(cfg.interrupt_enable).lvwack().clear_bit()
        });
    }

    /// Returns `true` if a Low-Voltage Warning event is latched (`LVDSC2[LVWF]`).
    pub fn lvw_flag(&self) -> bool {
        Self::regs().lvdsc2().read().lvwf().is_1()
    }

    /// Acknowledge / clear the LVW flag (`LVDSC2[LVWACK] = 1`), preserving config bits.
    pub fn clear_lvw_flag(&mut self) {
        let r = Self::regs().lvdsc2().read().bits();
        // SAFETY: Preserves LVWV and LVWIE while setting LVWACK (bit 6).
        Self::regs()
            .lvdsc2()
            .write(|w| unsafe { w.bits(r | (1 << 6)) });
    }

    /// Enable or disable the internal bandgap buffer (`REGSC[BGBE]`).
    ///
    /// Must be enabled before reading the internal 1.0 V bandgap channel on `ADC0`.
    pub fn set_bandgap_buffer(&mut self, enabled: bool) {
        // Write ACKISO=0 so we never accidentally release VLLS pin isolation.
        Self::regs()
            .regsc()
            .modify(|_, w| w.bgbe().bit(enabled).ackiso()._0());
    }

    /// Returns `true` if the bandgap buffer is enabled (`REGSC[BGBE]`).
    pub fn bandgap_buffer_enabled(&self) -> bool {
        Self::regs().regsc().read().bgbe().is_1()
    }

    /// Enable or disable the bandgap in VLPx/LLS/VLLSx modes (`REGSC[BGEN]`, `mk20d7` only).
    #[cfg(feature = "mk20d7")]
    pub fn set_bandgap_vlp(&mut self, enabled: bool) {
        Self::regs()
            .regsc()
            .modify(|_, w| w.bgen().bit(enabled).ackiso()._0());
    }

    /// Returns `true` if the internal voltage regulator is in Run regulation (`REGSC[REGONS]`).
    pub fn regulator_in_run(&self) -> bool {
        Self::regs().regsc().read().regons().is_1()
    }

    /// Returns `true` if I/O pins are currently held isolated after a VLLSx wakeup (`REGSC[ACKISO]`).
    pub fn is_io_isolated(&self) -> bool {
        Self::regs().regsc().read().ackiso().is_1()
    }

    /// Release I/O pin isolation after waking from VLLS0–3 (`REGSC[ACKISO] = 1`).
    ///
    /// Per RM §15.5.3, reconfigure I/O pins to their desired state *before*
    /// calling `ack_isolation()` to avoid glitches on external pins.
    pub fn ack_isolation(&mut self) {
        Self::regs().regsc().modify(|_, w| w.ackiso()._1());
    }

    /// Release the PMC peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Pmc {
        pac::Pmc::steal()
    }
}

#[cfg(feature = "async")]
mod async_pmc {
    use super::*;
    use core::future::poll_fn;
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static LVD_LVW_WAKER: AtomicWaker = AtomicWaker::new();

    /// Interrupt handler helper for the `LVD_LVW` interrupt vector.
    ///
    /// Disables `LVDIE` and `LVWIE` (preserving thresholds and `LVDRE`) and
    /// wakes any task awaiting an LVD/LVW event.
    pub fn on_lvd_lvw_interrupt() {
        let pmc = unsafe { &*pac::Pmc::PTR };
        let s1 = pmc.lvdsc1().read().bits();
        // Clear LVDIE (bit 5), keep LVDACK (bit 6) = 0
        pmc.lvdsc1()
            .write(|w| unsafe { w.bits(s1 & !((1 << 5) | (1 << 6))) });
        let s2 = pmc.lvdsc2().read().bits();
        // Clear LVWIE (bit 5), keep LVWACK (bit 6) = 0
        pmc.lvdsc2()
            .write(|w| unsafe { w.bits(s2 & !((1 << 5) | (1 << 6))) });
        LVD_LVW_WAKER.wake();
    }

    impl Pmc {
        /// Asynchronously wait for a Low-Voltage Warning (`LVWF`) event.
        ///
        /// Requires `pac::Interrupt::LVD_LVW` to be unmasked in NVIC and wired
        /// to [`on_lvd_lvw_interrupt`].
        pub async fn wait_lvw(&mut self) {
            poll_fn(|cx| {
                LVD_LVW_WAKER.register(cx.waker());
                if self.lvw_flag() {
                    self.clear_lvw_flag();
                    Poll::Ready(())
                } else {
                    let s2 = Self::regs().lvdsc2().read().bits();
                    Self::regs()
                        .lvdsc2()
                        .write(|w| unsafe { w.bits((s2 | (1 << 5)) & !(1 << 6)) });
                    if self.lvw_flag() {
                        self.clear_lvw_flag();
                        Poll::Ready(())
                    } else {
                        Poll::Pending
                    }
                }
            })
            .await
        }
    }
}

#[cfg(feature = "async")]
pub use async_pmc::on_lvd_lvw_interrupt;
