//! Voltage Reference (VREFV1) driver — internal 1.2 V precision reference.
//!
//! The VREF module supplies a trimmed ~1.2 V reference (`VREF_OUT`) that can
//! be routed internally to ADC0 (channel 22 on MK20DX128/256), CMP internal
//! 6-bit DAC (`Vin1`), and the external `VREF_OUT` pin.
//!
//! Reference: K20P64M50SF0RM Chapter 33 (VREF).

use crate::pac;

/// VREF output buffer operating mode (`SC[MODE_LV]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VrefBufferMode {
    /// Bandgap enabled only, for startup and stabilization (`0b00`).
    BandgapOnly,
    /// Low-power buffer mode enabled (`0b01`).
    LowPower,
    /// Tight-regulation buffer mode enabled (`0b10`, recommended for ADC/CMP).
    TightRegulation,
}

/// Configuration for the internal 1.2 V Voltage Reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct VrefConfig {
    /// Output buffer mode (`SC[MODE_LV]`).
    pub mode: VrefBufferMode,
    /// Enable the internal 1.75 V regulator (`SC[REGEN]`, recommended `true`).
    pub regulator_enable: bool,
    /// Enable the internal chop oscillator to minimize offset (`TRM[CHOPEN]`, recommended `true`).
    pub chop_enable: bool,
    /// Optional 6-bit trim override (`0..=63`). Leave `None` to preserve the
    /// factory trim loaded at reset.
    pub trim: Option<u8>,
}

impl Default for VrefConfig {
    fn default() -> Self {
        Self {
            mode: VrefBufferMode::TightRegulation,
            regulator_enable: true,
            chop_enable: true,
            trim: None,
        }
    }
}

/// Internal Voltage Reference driver handle.
pub struct Vref {
    _private: (),
}

/// Extension trait to initialize `VREF` from `pac::Vref`.
pub trait VrefExt {
    /// Enable the VREF clock gate (`SIM_SCGC4[VREF]`) and return a [`Vref`] driver.
    ///
    /// Does not modify the factory trim or enable the output until
    /// [`Vref::enable`] is called.
    fn vref(self, sim: &pac::Sim) -> Vref;
}

impl VrefExt for pac::Vref {
    fn vref(self, sim: &pac::Sim) -> Vref {
        sim.scgc4().modify(|_, w| w.vref().enabled());
        Vref { _private: () }
    }
}

impl Vref {
    fn regs() -> &'static pac::vref::RegisterBlock {
        // SAFETY: PAC Vref was consumed by VrefExt::vref.
        unsafe { &*pac::Vref::PTR }
    }

    /// Enable the VREF module, wait for bandgap stabilization (`SC[VREFST]`),
    /// and switch to the requested buffer mode (RM §33.4.1).
    pub fn enable(&mut self, config: VrefConfig) {
        let vref = Self::regs();

        // Configure TRM (preserve factory trim if config.trim is None)
        vref.trm().modify(|_, w| {
            let w = if config.chop_enable {
                w.chopen()._1()
            } else {
                w.chopen()._0()
            };
            if let Some(trim) = config.trim {
                // SAFETY: trim is masked to 6 bits (0..=63).
                unsafe { w.trim().bits(trim & 0x3F) }
            } else {
                w
            }
        });

        // Step 1: Enable VREF in BandgapOnly mode with requested REGEN
        vref.sc().write(|w| {
            let w = w.vrefen()._1().mode_lv()._00();
            if config.regulator_enable {
                w.regen()._1()
            } else {
                w.regen()._0()
            }
        });

        // Step 2: Wait for internal bandgap to stabilize
        while !self.is_stable() {}

        // Step 3: Switch to target buffer mode
        self.set_buffer_mode(config.mode);
    }

    /// Configure and enable VREF immediately without polling `VREFST`.
    pub fn enable_nonblocking(&mut self, config: VrefConfig) {
        let vref = Self::regs();
        vref.trm().modify(|_, w| {
            let w = if config.chop_enable {
                w.chopen()._1()
            } else {
                w.chopen()._0()
            };
            if let Some(trim) = config.trim {
                unsafe { w.trim().bits(trim & 0x3F) }
            } else {
                w
            }
        });
        vref.sc().write(|w| {
            let w = w.vrefen()._1();
            let w = if config.regulator_enable {
                w.regen()._1()
            } else {
                w.regen()._0()
            };
            match config.mode {
                VrefBufferMode::BandgapOnly => w.mode_lv()._00(),
                VrefBufferMode::LowPower => w.mode_lv()._01(),
                VrefBufferMode::TightRegulation => w.mode_lv()._10(),
            }
        });
    }

    /// Change the output buffer mode (`SC[MODE_LV]`).
    pub fn set_buffer_mode(&mut self, mode: VrefBufferMode) {
        Self::regs().sc().modify(|_, w| match mode {
            VrefBufferMode::BandgapOnly => w.mode_lv()._00(),
            VrefBufferMode::LowPower => w.mode_lv()._01(),
            VrefBufferMode::TightRegulation => w.mode_lv()._10(),
        });
    }

    /// Disable the VREF module and internal 1.75 V regulator.
    pub fn disable(&mut self) {
        Self::regs()
            .sc()
            .write(|w| w.vrefen()._0().regen()._0().mode_lv()._00());
    }

    /// Returns `true` if the internal voltage reference is stable (`SC[VREFST]`).
    pub fn is_stable(&self) -> bool {
        Self::regs().sc().read().vrefst().is_1()
    }

    /// Returns `true` if the VREF module is enabled (`SC[VREFEN]`).
    pub fn is_enabled(&self) -> bool {
        Self::regs().sc().read().vrefen().is_1()
    }

    /// Read the current 6-bit trim value (`TRM[TRIM]`, `0..=63`).
    pub fn trim(&self) -> u8 {
        Self::regs().trm().read().trim().bits()
    }

    /// Write a 6-bit trim value (`TRM[TRIM]`, `0..=63`, masked to 6 bits).
    pub fn set_trim(&mut self, trim: u8) {
        Self::regs()
            .trm()
            .modify(|_, w| unsafe { w.trim().bits(trim & 0x3F) });
    }

    /// Returns `true` if the internal chop oscillator is enabled (`TRM[CHOPEN]`).
    pub fn chop_enabled(&self) -> bool {
        Self::regs().trm().read().chopen().is_1()
    }

    /// Enable or disable the internal chop oscillator (`TRM[CHOPEN]`).
    pub fn set_chop_enabled(&mut self, enabled: bool) {
        Self::regs().trm().modify(|_, w| {
            if enabled {
                w.chopen()._1()
            } else {
                w.chopen()._0()
            }
        });
    }

    /// Release the VREF peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Vref {
        pac::Vref::steal()
    }
}
