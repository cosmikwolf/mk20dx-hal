//! System Integration Module (SIM) utilities and USB Voltage Regulator control.
//!
//! Provides non-consuming helpers on `&pac::Sim` (so `SIM` remains borrowable
//! by peripheral drivers) for:
//! - 128-bit chip Unique Identification (`UIDH`, `UIDMH`, `UIDML`, `UIDL`)
//! - System Device Identification (`SDID`)
//! - `CLKOUT` and `RTC_CLKOUT` clock routing (`SOPT2`)
//! - USB Voltage Regulator control (`SOPT1` / `SOPT1CFG`, RM Chapter 42)
//! - ADC alternate hardware trigger routing (`SOPT7`)

use crate::pac;

/// Decoded System Device Identification (`SIM_SDID`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DeviceId {
    /// Raw 32-bit `SIM_SDID` register value.
    pub raw: u32,
    /// Package pin-count code (`PINID`, bits 3:0; e.g. `0x5` = 64-pin).
    pub pin_id: u8,
    /// Kinetis family ID (`FAMID`, bits 6:4; `0x1` = K20).
    pub family_id: u8,
    /// Silicon revision ID (`REVID`, bits 15:12).
    pub rev_id: u8,
}

/// Clock source routed to the `CLKOUT` pin (`SIM_SOPT2[CLKOUTSEL]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClkoutSelect {
    /// FlexBus / Bus clock (`0b000`).
    FlexBus,
    /// Flash clock (`0b010`).
    Flash,
    /// 1 kHz LPO clock (`0b011`).
    Lpo,
    /// MCG internal reference clock (`MCGIRCLK`, `0b100`).
    McgIrClk,
    /// RTC 32.768 kHz clock (`0b101`).
    Rtc32kHz,
    /// OSC0 external reference clock (`OSCERCLK`, `0b110`).
    OscErClk,
}

/// Clock source routed to the `RTC_CLKOUT` pin (`SIM_SOPT2[RTCCLKOUTSEL]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RtcClkoutSelect {
    /// RTC 1 Hz clock (`0`).
    Hz1,
    /// RTC 32.768 kHz oscillator clock (`1`).
    Khz32,
}

/// On-chip USB Voltage Regulator configuration (`SIM_SOPT1`, RM Chapter 42).
///
/// The MK20 includes an integrated 5 V → 3.3 V regulator powering the USB
/// transceiver (and optionally the MCU). Writes to `SOPT1` regulator bits
/// are guarded by one-shot write-enable flags in `SIM_SOPT1CFG`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UsbRegulatorConfig {
    /// Enable the USB voltage regulator (`USBREGEN`, default `true` after reset).
    pub enabled: bool,
    /// Place the regulator into standby during Stop, VLPS, LLS, and VLLS modes (`USBSSTBY`).
    pub standby_in_stop: bool,
    /// Place the regulator into standby during VLPR and VLPW modes (`USBVSTBY`).
    pub standby_in_vlpr: bool,
}

impl Default for UsbRegulatorConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            standby_in_stop: false,
            standby_in_vlpr: false,
        }
    }
}

/// ADC hardware pre-trigger select (`SIM_SOPT7[ADCxPRETRGSEL]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum AdcPreTrigger {
    /// Pre-trigger A (`SC1A` / `RA`).
    A,
    /// Pre-trigger B (`SC1B` / `RB`).
    B,
}

/// ADC alternate hardware trigger source (`SIM_SOPT7[ADCxTRGSEL]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum AdcAltTrigger {
    /// External trigger pin input (`PDB0_EXTRG`).
    ExternalPin = 0,
    /// High-speed comparator 0 output (`CMP0`).
    Cmp0 = 1,
    /// High-speed comparator 1 output (`CMP1`).
    Cmp1 = 2,
    /// High-speed comparator 2 output (`CMP2`, `mk20d7` only).
    #[cfg(feature = "mk20d7")]
    Cmp2 = 3,
    /// PIT trigger 0.
    Pit0 = 4,
    /// PIT trigger 1.
    Pit1 = 5,
    /// PIT trigger 2.
    Pit2 = 6,
    /// PIT trigger 3.
    Pit3 = 7,
    /// FTM0 trigger.
    Ftm0 = 8,
    /// FTM1 trigger.
    Ftm1 = 9,
    /// FTM2 trigger (`mk20d7` only).
    #[cfg(feature = "mk20d7")]
    Ftm2 = 10,
    /// RTC alarm.
    RtcAlarm = 12,
    /// RTC seconds.
    RtcSeconds = 13,
    /// Low-power timer (`LPTMR0`) trigger.
    Lptmr0 = 14,
}

/// Non-consuming extension trait for `pac::Sim` system utilities.
pub trait SimExt {
    /// Read the factory-programmed 128-bit unique chip identifier
    /// as `[UIDH, UIDMH, UIDML, UIDL]`.
    fn unique_id(&self) -> [u32; 4];

    /// Read the 128-bit unique chip identifier as 16 big-endian bytes.
    fn unique_id_bytes(&self) -> [u8; 16];

    /// Read the decoded `SIM_SDID` device identification fields.
    fn device_id(&self) -> DeviceId;

    /// Select the clock routed to the `CLKOUT` pin (`SOPT2[CLKOUTSEL]`).
    fn set_clkout(&self, sel: ClkoutSelect);

    /// Select the clock routed to the `RTC_CLKOUT` pin (`SOPT2[RTCCLKOUTSEL]`).
    fn set_rtc_clkout(&self, sel: RtcClkoutSelect);

    /// Configure the on-chip USB voltage regulator (`SOPT1` / `SOPT1CFG`).
    fn configure_usb_regulator(&self, cfg: UsbRegulatorConfig);

    /// Read the current USB voltage regulator configuration (`SOPT1`).
    fn usb_regulator_config(&self) -> UsbRegulatorConfig;

    /// Configure the ADC0 hardware trigger source (`SIM_SOPT7`).
    ///
    /// Pass `None` to select the default PDB0 trigger (`ADC0ALTTRGEN = 0`),
    /// or `Some((source, pre_trigger))` for an alternate trigger (`ADC0ALTTRGEN = 1`).
    fn set_adc0_trigger(&self, trigger: Option<(AdcAltTrigger, AdcPreTrigger)>);

    /// Configure the ADC1 hardware trigger source (`SIM_SOPT7`, `mk20d7` only).
    #[cfg(feature = "mk20d7")]
    fn set_adc1_trigger(&self, trigger: Option<(AdcAltTrigger, AdcPreTrigger)>);
}

impl SimExt for pac::Sim {
    fn unique_id(&self) -> [u32; 4] {
        [
            self.uidh().read().bits(),
            self.uidmh().read().bits(),
            self.uidml().read().bits(),
            self.uidl().read().bits(),
        ]
    }

    fn unique_id_bytes(&self) -> [u8; 16] {
        let words = self.unique_id();
        let mut out = [0u8; 16];
        for (i, w) in words.iter().enumerate() {
            out[i * 4..(i + 1) * 4].copy_from_slice(&w.to_be_bytes());
        }
        out
    }

    fn device_id(&self) -> DeviceId {
        let r = self.sdid().read();
        DeviceId {
            raw: r.bits(),
            pin_id: r.pinid().bits(),
            family_id: r.famid().bits(),
            rev_id: r.revid().bits(),
        }
    }

    fn set_clkout(&self, sel: ClkoutSelect) {
        self.sopt2().modify(|_, w| match sel {
            ClkoutSelect::FlexBus => w.clkoutsel().flex_bus(),
            ClkoutSelect::Flash => w.clkoutsel().flash(),
            ClkoutSelect::Lpo => w.clkoutsel().lpo(),
            ClkoutSelect::McgIrClk => w.clkoutsel().irc(),
            ClkoutSelect::Rtc32kHz => w.clkoutsel().rtc(),
            ClkoutSelect::OscErClk => w.clkoutsel().osc_erclk(),
        });
    }

    fn set_rtc_clkout(&self, sel: RtcClkoutSelect) {
        self.sopt2().modify(|_, w| match sel {
            RtcClkoutSelect::Hz1 => w.rtcclkoutsel()._0(),
            RtcClkoutSelect::Khz32 => w.rtcclkoutsel()._1(),
        });
    }

    fn configure_usb_regulator(&self, cfg: UsbRegulatorConfig) {
        // RM §12.2.2: Set SOPT1CFG write-enable bits before modifying SOPT1 regulator bits.
        // Each write to SOPT1 clears all three write-enable bits automatically.
        self.sopt1cfg().write(|w| {
            w.urwe()._1().usswe()._1().uvswe()._1()
        });
        self.sopt1().modify(|_, w| {
            w.usbregen()
                .bit(cfg.enabled)
                .usbsstby()
                .bit(cfg.standby_in_stop)
                .usbvstby()
                .bit(cfg.standby_in_vlpr)
        });
    }

    fn usb_regulator_config(&self) -> UsbRegulatorConfig {
        let r = self.sopt1().read();
        UsbRegulatorConfig {
            enabled: r.usbregen().is_1(),
            standby_in_stop: r.usbsstby().is_1(),
            standby_in_vlpr: r.usbvstby().is_1(),
        }
    }

    fn set_adc0_trigger(&self, trigger: Option<(AdcAltTrigger, AdcPreTrigger)>) {
        match trigger {
            None => {
                self.sopt7().modify(|_, w| w.adc0alttrgen()._0());
            }
            Some((src, pre)) => {
                self.sopt7().modify(|_, w| {
                    // SAFETY: AdcAltTrigger discriminants are valid 4-bit ADC0TRGSEL encodings.
                    let w = unsafe { w.adc0trgsel().bits(src as u8) };
                    let w = match pre {
                        AdcPreTrigger::A => w.adc0pretrgsel()._0(),
                        AdcPreTrigger::B => w.adc0pretrgsel()._1(),
                    };
                    w.adc0alttrgen()._1()
                });
            }
        }
    }

    #[cfg(feature = "mk20d7")]
    fn set_adc1_trigger(&self, trigger: Option<(AdcAltTrigger, AdcPreTrigger)>) {
        match trigger {
            None => {
                self.sopt7().modify(|_, w| w.adc1alttrgen()._0());
            }
            Some((src, pre)) => {
                self.sopt7().modify(|_, w| {
                    // SAFETY: AdcAltTrigger discriminants are valid 4-bit ADC1TRGSEL encodings.
                    let w = unsafe { w.adc1trgsel().bits(src as u8) };
                    let w = match pre {
                        AdcPreTrigger::A => w.adc1pretrgsel()._0(),
                        AdcPreTrigger::B => w.adc1pretrgsel()._1(),
                    };
                    w.adc1alttrgen()._1()
                });
            }
        }
    }
}
