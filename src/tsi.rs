//! Touch Sensing Input (`TSI0`) driver — 16-channel capacitive touch controller.
//!
//! Supports blocking software-triggered scans, configurable charge currents /
//! prescalers / scan counts, hardware out-of-range thresholds, low-power periodic
//! scanning (with LLWU `WUME4` wakeup), and optional `#[cfg(feature = "async")]`
//! interrupt-driven scans.
//!
//! On the FRDM-K20D50M board, the onboard capacitive touch slider is connected
//! to `TSI0_CH11` (`PTB18`) and `TSI0_CH12` (`PTB19`). Ensure electrode pins
//! are configured in analog/disabled mode (`MUX = 0`).
//!
//! Reference: K20P64M50SF0RM Chapter 48 (TSI).

use crate::pac;

/// Electrode oscillator prescaler (`GENCS[PS]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ElectrodePrescaler {
    Div1 = 0,
    Div2 = 1,
    Div4 = 2,
    Div8 = 3,
    Div16 = 4,
    Div32 = 5,
    Div64 = 6,
    Div128 = 7,
}

/// Active mode clock source (`SCANC[AMCLKS]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ActiveClock {
    /// 1 kHz LPO clock.
    Lpo = 0,
    /// MCG internal reference clock (`MCGIRCLK`).
    McgIrClk = 1,
    /// External oscillator clock (`OSCERCLK`).
    OscErClk = 2,
}

/// Active mode clock prescaler (`SCANC[AMPSC]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ActivePrescaler {
    Div1 = 0,
    Div2 = 1,
    Div4 = 2,
    Div8 = 3,
    Div16 = 4,
    Div32 = 5,
    Div64 = 6,
    Div128 = 7,
}

/// Low-power mode scan clock source (`GENCS[LPCLKS]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LowPowerClock {
    /// 1 kHz LPO clock (`LPCLKS = 0`).
    Lpo,
    /// 32.768 kHz VLPOSC / ERCLK32K (`LPCLKS = 1`).
    VlpOsc,
}

/// Low-power mode periodic scan interval (`GENCS[LPSCNITV]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum LowPowerInterval {
    Ms1 = 0,
    Ms5 = 1,
    Ms10 = 2,
    Ms15 = 3,
    Ms20 = 4,
    Ms30 = 5,
    Ms40 = 6,
    Ms50 = 7,
    Ms75 = 8,
    Ms100 = 9,
    Ms125 = 10,
    Ms150 = 11,
    Ms200 = 12,
    Ms300 = 13,
    Ms400 = 14,
    Ms500 = 15,
}

/// Configuration for the `TSI0` capacitive touch sensing controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TsiConfig {
    /// Electrode oscillator prescaler (`GENCS[PS]`).
    pub prescaler: ElectrodePrescaler,
    /// Number of consecutive scans per electrode (`1..=32`, clamped).
    pub scans_per_electrode: u8,
    /// Reference oscillator charge current in µA (`2..=32` in 2 µA steps).
    pub ref_charge_ua: u8,
    /// External electrode charge current in µA (`2..=32` in 2 µA steps).
    pub ext_charge_ua: u8,
    /// Active mode clock source (`SCANC[AMCLKS]`).
    pub active_clock: ActiveClock,
    /// Active mode prescaler (`SCANC[AMPSC]`).
    pub active_prescaler: ActivePrescaler,
    /// Active periodic scan modulo (`SCANC[SMOD]`; `0` = continuous).
    pub scan_modulo: u8,
    /// Keep TSI enabled in low-power Stop/VLPS/LLS/VLLS modes (`GENCS[STPE]`).
    pub stop_enable: bool,
}

impl Default for TsiConfig {
    fn default() -> Self {
        Self {
            prescaler: ElectrodePrescaler::Div8,
            scans_per_electrode: 8,
            ref_charge_ua: 16,
            ext_charge_ua: 16,
            active_clock: ActiveClock::Lpo,
            active_prescaler: ActivePrescaler::Div1,
            scan_modulo: 0,
            stop_enable: false,
        }
    }
}

/// Mask of w1c status flags + write-only SWTS bit in `TSI0_GENCS`:
/// SWTS (8), OVRF (12), EXTERF (13), OUTRGF (14), EOSF (15).
const GENCS_VOLATILE_MASK: u32 = (1 << 8) | (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15);

fn ua_to_chrg_bits(ua: u8) -> u8 {
    let clamped = ua.clamp(2, 32);
    (clamped / 2).saturating_sub(1).min(15)
}

/// Touch Sensing Input (`TSI0`) driver handle.
pub struct Tsi {
    _private: (),
}

/// Extension trait to initialize `TSI0` from `pac::Tsi0`.
pub trait TsiExt {
    /// Enable the TSI clock gate (`SIM_SCGC5[TSI]`), apply `config`, and return
    /// an enabled [`Tsi`] handle (with no channels enabled yet — call
    /// [`Tsi::enable_channel`] or [`Tsi::set_channel_mask`]).
    fn tsi(self, config: TsiConfig, sim: &pac::Sim) -> Tsi;
}

impl TsiExt for pac::Tsi0 {
    fn tsi(self, config: TsiConfig, sim: &pac::Sim) -> Tsi {
        sim.scgc5().modify(|_, w| w.tsi().enabled());
        let mut tsi = Tsi { _private: () };
        tsi.reconfigure(config);
        tsi
    }
}

impl Tsi {
    fn regs() -> &'static pac::tsi0::RegisterBlock {
        // SAFETY: PAC Tsi0 was consumed by TsiExt::tsi.
        unsafe { &*pac::Tsi0::PTR }
    }

    /// Safely modify `GENCS` without inadvertently writing 1 to w1c flags or `SWTS`.
    fn update_gencs(&mut self, f: impl FnOnce(u32) -> u32) {
        let cur = Self::regs().gencs().read().bits() & !GENCS_VOLATILE_MASK;
        let next = f(cur);
        // SAFETY: Caller sets valid GENCS control bits; volatile flags masked off.
        Self::regs().gencs().write(|w| unsafe { w.bits(next) });
    }

    /// Reconfigure TSI timing, charge currents, and prescalers.
    ///
    /// Briefly disables `TSIEN` while updating `SCANC` and `GENCS`, clears any
    /// latched flags, and re-enables `TSIEN` in software-trigger mode.
    pub fn reconfigure(&mut self, config: TsiConfig) {
        let tsi = Self::regs();

        // Disable module while changing configuration (required for STM/PS/NSCN)
        tsi.gencs().write(|w| unsafe { w.bits(0) });

        let refchrg = ua_to_chrg_bits(config.ref_charge_ua);
        let extchrg = ua_to_chrg_bits(config.ext_charge_ua);
        tsi.scanc().write(|w| unsafe {
            w.ampsc()
                .bits(config.active_prescaler as u8)
                .amclks()
                .bits(config.active_clock as u8)
                .smod()
                .bits(config.scan_modulo)
                .extchrg()
                .bits(extchrg)
                .refchrg()
                .bits(refchrg)
        });

        let nscn = config.scans_per_electrode.clamp(1, 32) - 1;
        tsi.gencs().write(|w| unsafe {
            w.stpe()
                .bit(config.stop_enable)
                .stm()
                ._0() // software trigger
                .esor()
                ._1() // end-of-scan interrupt mode by default
                .erie()
                ._0()
                .tsiie()
                ._0()
                .ps()
                .bits(config.prescaler as u8)
                .nscn()
                .bits(nscn)
                // Clear all latched w1c flags on init
                .ovrf()
                .set_bit()
                .exterf()
                .set_bit()
                .outrgf()
                .set_bit()
                .eosf()
                .set_bit()
                .tsien()
                ._1()
        });
    }

    /// Enable or disable the TSI module (`GENCS[TSIEN]`).
    pub fn set_enabled(&mut self, enabled: bool) {
        self.update_gencs(|v| {
            if enabled {
                v | (1 << 7)
            } else {
                v & !(1 << 7)
            }
        });
    }

    /// Set the 16-bit active electrode channel mask (`PEN[PEN0..PEN15]`).
    ///
    /// Preserves the low-power wakeup channel (`PEN[LPSP]`).
    pub fn set_channel_mask(&mut self, mask: u16) {
        let tsi = Self::regs();
        let lpsp = tsi.pen().read().lpsp().bits();
        tsi.pen().write(|w| unsafe {
            w.bits((mask as u32) | ((lpsp as u32) << 16))
        });
    }

    /// Read the currently enabled 16-bit electrode channel mask.
    pub fn channel_mask(&self) -> u16 {
        (Self::regs().pen().read().bits() & 0xFFFF) as u16
    }

    /// Enable a single TSI channel (`0..=15`).
    pub fn enable_channel(&mut self, channel: u8) {
        assert!(channel < 16, "TSI channel must be 0..=15");
        let mask = self.channel_mask() | (1u16 << channel);
        self.set_channel_mask(mask);
    }

    /// Disable a single TSI channel (`0..=15`).
    pub fn disable_channel(&mut self, channel: u8) {
        assert!(channel < 16, "TSI channel must be 0..=15");
        let mask = self.channel_mask() & !(1u16 << channel);
        self.set_channel_mask(mask);
    }

    /// Set the low-power / threshold comparison channel (`PEN[LPSP]`, `0..=15`)
    /// and the high/low thresholds (`THRESHOLD[HTHH]`, `THRESHOLD[LTHH]`).
    pub fn set_thresholds(&mut self, channel: u8, low: u16, high: u16) {
        assert!(channel < 16, "TSI channel must be 0..=15");
        let tsi = Self::regs();
        tsi.pen()
            .modify(|_, w| unsafe { w.lpsp().bits(channel) });
        tsi.threshold()
            .write(|w| unsafe { w.hthh().bits(high).lthh().bits(low) });
    }

    /// Configure TSI for low-power periodic scanning (e.g. wakeup via LLWU `WUME4`).
    ///
    /// Sets `PEN[LPSP]`, `THRESHOLD`, enables `STPE` and periodic scan (`STM=1`),
    /// selects Out-of-Range interrupt (`ESOR=0`, `TSIIE=1`), and re-enables `TSIEN`.
    pub fn configure_low_power_wakeup(
        &mut self,
        channel: u8,
        low_threshold: u16,
        high_threshold: u16,
        interval: LowPowerInterval,
        clock: LowPowerClock,
    ) {
        assert!(channel < 16, "TSI channel must be 0..=15");
        self.enable_channel(channel);
        self.set_thresholds(channel, low_threshold, high_threshold);

        // Disable TSIEN to safely change STM/LPSCNITV/LPCLKS
        let base = Self::regs().gencs().read().bits() & !GENCS_VOLATILE_MASK;
        let cleared = base
            & !((1 << 7) // TSIEN
                | (1 << 4) // ESOR=0 (out of range)
                | (0x0F << 24) // LPSCNITV
                | (1 << 28)); // LPCLKS
        Self::regs().gencs().write(|w| unsafe { w.bits(cleared) });

        let lpclks = match clock {
            LowPowerClock::Lpo => 0u32,
            LowPowerClock::VlpOsc => 1u32 << 28,
        };
        let next = cleared
            | (1 << 0) // STPE=1
            | (1 << 1) // STM=1 (periodic)
            | (1 << 6) // TSIIE=1
            | ((interval as u32) << 24)
            | lpclks
            | (1 << 12) // clear OVRF
            | (1 << 13) // clear EXTERF
            | (1 << 14) // clear OUTRGF
            | (1 << 15) // clear EOSF
            | (1 << 7); // TSIEN=1
        Self::regs().gencs().write(|w| unsafe { w.bits(next) });
    }

    /// Clear `EOSF`, `OUTRGF`, `OVRF`, and `EXTERF` flags and start a software scan.
    pub fn start_scan(&mut self) {
        let cur = Self::regs().gencs().read().bits() & !GENCS_VOLATILE_MASK;
        // Write 1 to w1c flags to clear them and set SWTS (bit 8) to start scan
        let cmd = cur | (1 << 8) | (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15);
        Self::regs().gencs().write(|w| unsafe { w.bits(cmd) });
    }

    /// Returns `true` while a scan is in progress (`GENCS[SCNIP]`).
    pub fn scan_in_progress(&self) -> bool {
        Self::regs().gencs().read().scnip().bit_is_set()
    }

    /// Returns `true` if the End-of-Scan flag is set (`GENCS[EOSF]`).
    pub fn scan_complete(&self) -> bool {
        Self::regs().gencs().read().eosf().bit_is_set()
    }

    /// Returns `true` if the Out-of-Range flag is set (`GENCS[OUTRGF]`).
    pub fn out_of_range(&self) -> bool {
        Self::regs().gencs().read().outrgf().bit_is_set()
    }

    /// Returns `(overrun_error, external_electrode_error)` from `GENCS[OVRF, EXTERF]`.
    pub fn error_flags(&self) -> (bool, bool) {
        let g = Self::regs().gencs().read();
        (g.ovrf().bit_is_set(), g.exterf().bit_is_set())
    }

    /// Clear all latched TSI status/error flags (`EOSF`, `OUTRGF`, `OVRF`, `EXTERF`).
    pub fn clear_flags(&mut self) {
        let cur = Self::regs().gencs().read().bits() & !GENCS_VOLATILE_MASK;
        Self::regs().gencs().write(|w| unsafe {
            w.bits(cur | (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15))
        });
    }

    /// Trigger a single software scan of all enabled channels and block until `EOSF`.
    ///
    /// Clears `EOSF` before returning. Requires at least one channel enabled
    /// in [`set_channel_mask`](Tsi::set_channel_mask) / [`enable_channel`](Tsi::enable_channel).
    pub fn scan_blocking(&mut self) {
        assert!(
            self.channel_mask() != 0,
            "At least one TSI channel must be enabled before scanning"
        );
        self.start_scan();
        while !self.scan_complete() {}
        // Clear EOSF (preserve OUTRGF so caller can inspect it if desired)
        let cur = Self::regs().gencs().read().bits() & !GENCS_VOLATILE_MASK;
        Self::regs()
            .gencs()
            .write(|w| unsafe { w.bits(cur | (1 << 15)) });
    }

    /// Read the 16-bit counter register for channel `channel` (`0..=15`).
    pub fn read_channel(&self, channel: u8) -> u16 {
        assert!(channel < 16, "TSI channel must be 0..=15");
        let reg = Self::regs().cntr((channel / 2) as usize).read();
        if channel % 2 == 0 {
            reg.ctn1().bits()
        } else {
            reg.ctn().bits()
        }
    }

    /// Read all 16 channel counter values into an array.
    pub fn read_all(&self) -> [u16; 16] {
        let mut out = [0u16; 16];
        let tsi = Self::regs();
        for i in 0..8 {
            let reg = tsi.cntr(i).read();
            out[2 * i] = reg.ctn1().bits();
            out[2 * i + 1] = reg.ctn().bits();
        }
        out
    }

    /// Read the low-power wakeup channel counter (`WUCNTR[WUCNT]`).
    pub fn wakeup_counter(&self) -> u16 {
        Self::regs().wucntr().read().wucnt().bits()
    }

    /// Release the TSI0 peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Tsi0 {
        pac::Tsi0::steal()
    }
}

#[cfg(feature = "async")]
mod async_tsi {
    use super::*;
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static TSI_WAKER: AtomicWaker = AtomicWaker::new();
    static TSI_DONE: AtomicBool = AtomicBool::new(false);

    /// Interrupt handler helper for the `TSI0` interrupt vector.
    ///
    /// Clears `EOSF`/`OUTRGF`, disables `TSIIE`, and wakes any awaiting task.
    pub fn on_tsi0_interrupt() {
        let tsi = unsafe { &*pac::Tsi0::PTR };
        let g = tsi.gencs().read().bits();
        if (g & ((1 << 14) | (1 << 15))) != 0 {
            let next = (g & !GENCS_VOLATILE_MASK & !(1 << 6)) | (1 << 14) | (1 << 15);
            tsi.gencs().write(|w| unsafe { w.bits(next) });
            TSI_DONE.store(true, Ordering::Release);
            TSI_WAKER.wake();
        }
    }

    impl Tsi {
        /// Asynchronously perform a software-triggered TSI scan of all enabled channels.
        ///
        /// Requires `pac::Interrupt::TSI0` to be unmasked in NVIC and wired to
        /// [`on_tsi0_interrupt`].
        pub async fn scan_async(&mut self) {
            assert!(
                self.channel_mask() != 0,
                "At least one TSI channel must be enabled before scanning"
            );
            TSI_DONE.store(false, Ordering::Release);

            // Configure End-of-Scan IRQ (ESOR=1, TSIIE=1), clear flags, and trigger SWTS
            let cur = Self::regs().gencs().read().bits() & !GENCS_VOLATILE_MASK;
            let cmd = cur
                | (1 << 4) // ESOR=1 (end of scan)
                | (1 << 6) // TSIIE=1
                | (1 << 8) // SWTS=1
                | (1 << 12)
                | (1 << 13)
                | (1 << 14)
                | (1 << 15);
            Self::regs().gencs().write(|w| unsafe { w.bits(cmd) });

            poll_fn(|cx| {
                TSI_WAKER.register(cx.waker());
                if TSI_DONE.swap(false, Ordering::AcqRel) {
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
pub use async_tsi::on_tsi0_interrupt;
