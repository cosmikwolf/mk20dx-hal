//! Reset Control Module (RCM) driver.
//!
//! Reads system reset source flags (`SRS0`/`SRS1`), configures the external
//! RESET pin digital filter (`RPFC`/`RPFW`), and reports EzPort boot status (`MR`).
//!
//! Reference: K20P64M50SF0RM Chapter 13 (RCM).

use crate::pac;

/// Decoded reset source flags from `RCM_SRS0` and `RCM_SRS1`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetReasons {
    /// Raw `RCM_SRS0` value.
    pub srs0: u8,
    /// Raw `RCM_SRS1` value.
    pub srs1: u8,
    /// Low-Leakage Wakeup (LLWU) reset (wakeup from VLLSx).
    pub wakeup: bool,
    /// Low-Voltage Detect (LVD) reset.
    pub low_voltage: bool,
    /// Loss-of-Clock (LOC) reset.
    pub loss_of_clock: bool,
    /// Loss-of-Lock (LOL) reset.
    pub loss_of_lock: bool,
    /// Watchdog (WDOG) reset.
    pub watchdog: bool,
    /// External `RESET_b` pin reset.
    pub pin: bool,
    /// Power-On Reset (POR).
    pub power_on: bool,
    /// JTAG-generated reset.
    pub jtag: bool,
    /// ARM Core Lockup reset.
    pub lockup: bool,
    /// Software reset (`SYSRESETREQ`).
    pub software: bool,
    /// MDM-AP debugger-requested system reset.
    pub mdm_ap: bool,
    /// EzPort reset.
    pub ezport: bool,
    /// Stop Mode Acknowledge Error (`SACKERR`) reset.
    pub stop_ack_error: bool,
}

/// Reset pin digital filter clock selection in Run and Wait modes (`RPFC[RSTFLTSRW]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ResetFilterRunWait {
    /// All filtering disabled.
    Disabled,
    /// Bus clock filter enabled (width set by `RPFW[RSTFLTSEL]`, 1–32 bus cycles).
    BusClock {
        /// Filter width in bus clock cycles (`1..=32`; clamped to range).
        bus_cycles: u8,
    },
    /// 1 kHz LPO clock filter enabled in Run and Wait modes.
    Lpo,
}

/// Reset pin filter configuration (`RPFC` + `RPFW`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetFilterConfig {
    /// Filter mode in Run and Wait modes.
    pub run_wait: ResetFilterRunWait,
    /// Enable the 1 kHz LPO filter in Stop modes (`RPFC[RSTFLTSS]`).
    pub stop_lpo_filter: bool,
}

/// Reset Control Module driver.
pub struct Rcm {
    _private: (),
}

/// Extension trait to initialize RCM from `pac::Rcm`.
pub trait RcmExt {
    /// Consume `pac::Rcm` and return the HAL driver handle.
    fn rcm(self) -> Rcm;
}

impl RcmExt for pac::Rcm {
    fn rcm(self) -> Rcm {
        // RCM has no clock gate — always accessible.
        Rcm { _private: () }
    }
}

impl Rcm {
    fn regs() -> &'static pac::rcm::RegisterBlock {
        // SAFETY: PAC Rcm was consumed by RcmExt::rcm.
        unsafe { &*pac::Rcm::PTR }
    }

    /// Read the latched system reset reasons from `SRS0` and `SRS1`.
    pub fn reset_reasons(&self) -> ResetReasons {
        let rcm = Self::regs();
        let s0 = rcm.srs0().read();
        let s1 = rcm.srs1().read();
        ResetReasons {
            srs0: s0.bits(),
            srs1: s1.bits(),
            wakeup: s0.wakeup().is_1(),
            low_voltage: s0.lvd().is_1(),
            loss_of_clock: s0.loc().is_1(),
            loss_of_lock: s0.lol().is_1(),
            watchdog: s0.wdog().is_1(),
            pin: s0.pin().is_1(),
            power_on: s0.por().is_1(),
            jtag: s1.jtag().is_1(),
            lockup: s1.lockup().is_1(),
            software: s1.sw().is_1(),
            mdm_ap: s1.mdm_ap().is_1(),
            ezport: s1.ezpt().is_1(),
            stop_ack_error: s1.sackerr().is_1(),
        }
    }

    /// Configure the external `RESET_b` pin filter (`RPFC` and `RPFW`).
    ///
    /// Note: per RM §13.2.3, `RPFC` and `RPFW` reset only on POR (not on normal
    /// resets). When changing filter modes, disable filtering first before
    /// switching clock sources.
    pub fn configure_reset_filter(&mut self, cfg: ResetFilterConfig) {
        let rcm = Self::regs();

        // Disable filter first before modifying width or switching source (RM §13.2.3)
        rcm.rpfc()
            .write(|w| w.rstfltsrw()._00().rstfltss()._0());

        if let ResetFilterRunWait::BusClock { bus_cycles } = cfg.run_wait {
            let sel = bus_cycles.clamp(1, 32) - 1;
            // SAFETY: sel is in 0..=31 (5-bit RSTFLTSEL field).
            rcm.rpfw().write(|w| unsafe { w.rstfltsel().bits(sel) });
        }

        rcm.rpfc().write(|w| {
            let w = match cfg.run_wait {
                ResetFilterRunWait::Disabled => w.rstfltsrw()._00(),
                ResetFilterRunWait::BusClock { .. } => w.rstfltsrw()._01(),
                ResetFilterRunWait::Lpo => w.rstfltsrw()._10(),
            };
            w.rstfltss().bit(cfg.stop_lpo_filter)
        });
    }

    /// Read the current reset pin filter configuration (`RPFC` and `RPFW`).
    pub fn reset_filter(&self) -> ResetFilterConfig {
        let rcm = Self::regs();
        let rpfc = rcm.rpfc().read();
        let rpfw = rcm.rpfw().read();
        let run_wait = match rpfc.rstfltsrw().bits() {
            0b01 => ResetFilterRunWait::BusClock {
                bus_cycles: rpfw.rstfltsel().bits() + 1,
            },
            0b10 => ResetFilterRunWait::Lpo,
            _ => ResetFilterRunWait::Disabled,
        };
        ResetFilterConfig {
            run_wait,
            stop_lpo_filter: rpfc.rstfltss().is_1(),
        }
    }

    /// Returns `true` if `EZP_CS_b` was asserted during the last reset (`MR[EZP_MS]`).
    pub fn ezport_reset_flag(&self) -> bool {
        Self::regs().mr().read().ezp_ms().is_1()
    }

    /// Release the RCM peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// The caller must ensure no other code holds a reference to RCM registers.
    pub unsafe fn release(self) -> pac::Rcm {
        pac::Rcm::steal()
    }
}
