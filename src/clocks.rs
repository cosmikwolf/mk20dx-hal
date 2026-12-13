use crate::pac;
use crate::time::Hertz;

/// Frozen clock frequencies.
///
/// This type is returned by [`Mcg::freeze`], [`Mcg::freeze_at`],
/// [`Mcg::freeze_with_osc`], or [`Mcg::freeze_fei`] after the clock tree has
/// been set up. It records the resulting frequencies and serves as proof
/// that clocks have been configured (required by most peripheral drivers).
#[derive(Clone, Copy, Debug)]
pub struct Clocks {
    core_clk: Hertz,
    bus_clk: Hertz,
    flash_clk: Hertz,
    pll_active: bool,
}

impl Clocks {
    /// Core / system clock frequency (OUTDIV1).
    pub fn core_clk(&self) -> Hertz {
        self.core_clk
    }

    /// Bus clock frequency (OUTDIV2). Used by most peripherals.
    pub fn bus_clk(&self) -> Hertz {
        self.bus_clk
    }

    /// Flash clock frequency (OUTDIV4).
    pub fn flash_clk(&self) -> Hertz {
        self.flash_clk
    }

    /// Returns `true` if the MCG is running from the crystal-locked PLL (PEE),
    /// or `false` if running from the internal FLL (FEI).
    pub fn is_pll(&self) -> bool {
        self.pll_active
    }
}

/// OSC peripheral type alias — differs between chip variants.
#[cfg(feature = "mk20d7")]
pub type OscPeripheral = pac::Osc;
#[cfg(feature = "mk20d5")]
pub type OscPeripheral = pac::Osc0;

/// External crystal frequency selection for PEE (PLL) clock modes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CrystalFreq {
    /// 8 MHz crystal (standard on NXP FRDM-K20D50M).
    Mhz8,
    /// 16 MHz crystal (standard on Teensy 3.0/3.1/3.2).
    Mhz16,
    /// Custom external crystal frequency in the 2–32 MHz range.
    Custom(Hertz),
}

#[cfg(feature = "defmt")]
impl defmt::Format for CrystalFreq {
    fn format(&self, f: defmt::Formatter) {
        match *self {
            CrystalFreq::Mhz8 => defmt::write!(f, "Mhz8"),
            CrystalFreq::Mhz16 => defmt::write!(f, "Mhz16"),
            CrystalFreq::Custom(hz) => defmt::write!(f, "Custom({=u32} Hz)", hz.to_raw()),
        }
    }
}

impl CrystalFreq {
    /// Return the crystal frequency in Hz.
    pub const fn to_hz(self) -> u32 {
        match self {
            CrystalFreq::Mhz8 => 8_000_000,
            CrystalFreq::Mhz16 => 16_000_000,
            CrystalFreq::Custom(hz) => hz.to_raw(),
        }
    }
}

/// External crystal oscillator configuration (`OSC_CR` and `MCG_C2`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OscConfig {
    /// Crystal frequency.
    pub crystal: CrystalFreq,
    /// Internal oscillator load capacitance in pF (bitmask of 2, 4, 8, 16 pF).
    ///
    /// Teensy boards omit external crystal load capacitors and use `10`
    /// (`SC8P + SC2P`). Boards with external load capacitors (such as the
    /// FRDM-K20D50M) use `0`.
    pub load_caps_pf: u8,
    /// Oscillator gain mode (`MCG_C2[HGO0]`): `false` = low-power, `true` = high-gain.
    pub high_gain: bool,
}

impl OscConfig {
    /// Preset for Teensy 3.0 / 3.1 / 3.2 (16 MHz crystal, 10 pF internal load caps).
    pub const fn teensy_16mhz() -> Self {
        Self {
            crystal: CrystalFreq::Mhz16,
            load_caps_pf: 10, // SC8P + SC2P
            high_gain: false,
        }
    }

    /// Preset for NXP FRDM-K20D50M (8 MHz crystal with external load capacitors).
    pub const fn frdm_8mhz() -> Self {
        Self {
            crystal: CrystalFreq::Mhz8,
            load_caps_pf: 0,
            high_gain: false,
        }
    }

    /// Create a configuration for an external crystal with external load capacitors.
    pub const fn crystal(crystal: CrystalFreq) -> Self {
        Self {
            crystal,
            load_caps_pf: 0,
            high_gain: false,
        }
    }

    /// Set internal load capacitance in pF (bitmask of 2, 4, 8, 16 pF).
    pub const fn load_caps_pf(mut self, pf: u8) -> Self {
        self.load_caps_pf = pf;
        self
    }

    /// Enable or disable high-gain oscillator mode (`HGO0`).
    pub const fn high_gain(mut self, enabled: bool) -> Self {
        self.high_gain = enabled;
        self
    }
}

/// PLL clock speed preset for MK20D5 (MK20DX128, 50 MHz family).
#[cfg(feature = "mk20d5")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSpeed {
    /// 48 MHz core, 48 MHz bus, 24 MHz flash — USB-compatible (default).
    Mhz48,
    /// 50 MHz core, 50 MHz bus, 25 MHz flash — datasheet rated maximum (non-USB).
    Mhz50,
}

/// PLL clock speed preset for MK20D7 (MK20DX256, 72 MHz family).
///
/// `Mhz96` and `Mhz120` exceed the datasheet-rated maximum of 72 MHz
/// but are widely used and tested in the Teensy community.
#[cfg(feature = "mk20d7")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSpeed {
    /// 72 MHz core, 36 MHz bus, 24 MHz flash — datasheet rated maximum (default).
    Mhz72,
    /// 96 MHz core, 48 MHz bus, 24 MHz flash — overclock, widely used.
    Mhz96,
    /// 120 MHz core, 60 MHz bus, 24 MHz flash — overclock, Teensy default.
    Mhz120,
}

/// Internal-oscillator-only FLL (FEI) speed preset.
///
/// Runs from the factory-trimmed 32.768 kHz slow internal reference clock
/// without requiring an external crystal. Note that FEI mode is not accurate
/// enough for USB0 full-speed operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FeiSpeed {
    /// ~20.97 MHz core/bus/flash (`DRST_DRS=0, DMX32=0`, 32.768 kHz × 640 — reset default).
    Mhz21,
    /// ~47.97 MHz core/bus, ~23.99 MHz flash (`DRST_DRS=1, DMX32=1`, 32.768 kHz × 1464).
    Mhz48,
}

/// Extension trait for the MCG peripheral.
///
/// Provides `constrain()` to convert the PAC MCG into the HAL's
/// clock configuration builder.
pub trait McgExt {
    /// Consume the PAC MCG peripheral and return the HAL wrapper.
    fn constrain(self) -> Mcg;
}

impl McgExt for pac::Mcg {
    fn constrain(self) -> Mcg {
        Mcg { mcg: self }
    }
}

/// MCG wrapper that provides clock configuration.
///
/// Created by calling [`McgExt::constrain`] on the PAC MCG peripheral.
/// Call [`freeze`](Mcg::freeze), [`freeze_at`](Mcg::freeze_at),
/// [`freeze_with_osc`](Mcg::freeze_with_osc), or [`freeze_fei`](Mcg::freeze_fei)
/// to configure the clock tree and obtain the frozen [`Clocks`] token.
pub struct Mcg {
    mcg: pac::Mcg,
}

/// Compute `RANGE0`, `FRDIV`, `PRDIV0`, and `VDIV0` for an external crystal and target PLL frequency.
///
/// PLL reference `xtal_hz / (PRDIV0 + 1)` must fall in 2–4 MHz (RM §24.5.3).
/// FLL reference during the FBE transition must fall in 31.25–39.0625 kHz.
fn compute_pll_params(xtal_hz: u32, target_pll_hz: u32) -> (u8, u8, u8, u8) {
    assert!(
        (2_000_000..=32_000_000).contains(&xtal_hz),
        "External crystal frequency must be between 2 MHz and 32 MHz"
    );

    // RANGE0: 1 = high frequency (1-8 MHz), 2 = very high frequency (8-32 MHz).
    let range0: u8 = if xtal_hz <= 8_000_000 { 1 } else { 2 };

    // High-range FRDIV dividers (when RANGE0 != 0): /32 .. /1536.
    const FRDIV_TABLE: [u32; 8] = [32, 64, 128, 256, 512, 1024, 1280, 1536];
    let mut frdiv: u8 = 0;
    let mut found_frdiv = false;
    let mut i = 0usize;
    while i < FRDIV_TABLE.len() {
        let fll_ref = xtal_hz / FRDIV_TABLE[i];
        if (31_250..=39_063).contains(&fll_ref) {
            frdiv = i as u8;
            found_frdiv = true;
            break;
        }
        i += 1;
    }
    if !found_frdiv {
        // Fallback: pick the divider yielding closest to 31.25 kHz
        let mut best_err = u32::MAX;
        for (idx, &div) in FRDIV_TABLE.iter().enumerate() {
            let fll_ref = xtal_hz / div;
            let err = fll_ref.abs_diff(31_250);
            if err < best_err {
                best_err = err;
                frdiv = idx as u8;
            }
        }
    }

    // Search PRDIV0 (0..=24 => /1..=/25) and VDIV0 (0..=31 => x24..=x55) for exact match.
    // Prefer higher reference frequency (smaller PRDIV) only after checking clean integer ratios,
    // or iterate from largest valid divider (2 MHz ref) to match standard K20 reference settings.
    for prdiv in (0u8..=24).rev() {
        let div = (prdiv as u32) + 1;
        if xtal_hz % div != 0 {
            continue;
        }
        let pll_ref = xtal_hz / div;
        if !(2_000_000..=4_000_000).contains(&pll_ref) {
            continue;
        }
        if target_pll_hz % pll_ref != 0 {
            continue;
        }
        let mul = target_pll_hz / pll_ref;
        if (24..=55).contains(&mul) {
            let vdiv = (mul - 24) as u8;
            return (range0, frdiv, prdiv, vdiv);
        }
    }

    panic!("Cannot derive exact PLL frequency from given crystal frequency");
}

impl Mcg {
    /// Configure the clock tree for a Teensy's 16 MHz crystal at the default speed.
    ///
    /// Transitions the MCG through FEI → FBE → PBE → PEE to achieve
    /// PLL-engaged-external mode. Configures SIM clock dividers for
    /// the target frequencies.
    ///
    /// # Target Frequencies
    ///
    /// - **mk20d7** (Teensy 3.1/3.2): 72 MHz core, 36 MHz bus, 24 MHz flash
    /// - **mk20d5** (Teensy 3.0): 48 MHz core, 48 MHz bus, 24 MHz flash
    ///
    /// For other boards (such as the FRDM-K20D50M with an 8 MHz crystal), use
    /// [`freeze_with_osc`](Mcg::freeze_with_osc) with [`OscConfig::frdm_8mhz()`].
    ///
    /// Consumes the OSC peripheral. Borrows SIM since other modules also need it.
    pub fn freeze(self, osc: OscPeripheral, sim: &pac::Sim) -> Clocks {
        #[cfg(feature = "mk20d7")]
        return self.freeze_with_osc(ClockSpeed::Mhz72, OscConfig::teensy_16mhz(), osc, sim);

        #[cfg(feature = "mk20d5")]
        return self.freeze_with_osc(ClockSpeed::Mhz48, OscConfig::teensy_16mhz(), osc, sim);
    }

    /// Configure the clock tree at a specific speed preset assuming a Teensy 16 MHz crystal.
    ///
    /// Equivalent to `self.freeze_with_osc(speed, OscConfig::teensy_16mhz(), osc, sim)`.
    pub fn freeze_at(self, speed: ClockSpeed, osc: OscPeripheral, sim: &pac::Sim) -> Clocks {
        self.freeze_with_osc(speed, OscConfig::teensy_16mhz(), osc, sim)
    }

    /// Configure the clock tree at a specific speed preset with a custom oscillator configuration.
    ///
    /// Transitions the MCG through FEI → FBE → PBE → PEE to achieve
    /// PLL-engaged-external mode. Supports 8 MHz (e.g., FRDM-K20D50M),
    /// 16 MHz (Teensy), or any custom crystal in 2–32 MHz that can produce
    /// the target PLL frequency cleanly.
    ///
    /// # Example (FRDM-K20D50M)
    ///
    /// ```ignore
    /// use mk20dx_hal::clocks::{ClockSpeed, OscConfig};
    /// let clocks = dp.mcg.constrain().freeze_with_osc(
    ///     ClockSpeed::Mhz48,
    ///     OscConfig::frdm_8mhz(),
    ///     dp.osc0,
    ///     &dp.sim,
    /// );
    /// ```
    pub fn freeze_with_osc(
        self,
        speed: ClockSpeed,
        osc_cfg: OscConfig,
        osc: OscPeripheral,
        sim: &pac::Sim,
    ) -> Clocks {
        let mcg = self.mcg;

        #[cfg(feature = "mk20d5")]
        let (outdiv2, outdiv4, core_hz, bus_hz, flash_hz) = match speed {
            // 48 MHz core, ÷1=48 MHz bus, ÷2=24 MHz flash (USB-compatible)
            ClockSpeed::Mhz48 => (0u8, 1u8, 48_000_000u32, 48_000_000u32, 24_000_000u32),
            // 50 MHz core, ÷1=50 MHz bus, ÷2=25 MHz flash (datasheet rated max)
            ClockSpeed::Mhz50 => (0u8, 1u8, 50_000_000u32, 50_000_000u32, 25_000_000u32),
        };

        #[cfg(feature = "mk20d7")]
        let (outdiv2, outdiv4, core_hz, bus_hz, flash_hz) = match speed {
            // 72 MHz core, ÷2=36 MHz bus, ÷3=24 MHz flash
            ClockSpeed::Mhz72 => (1u8, 2u8, 72_000_000u32, 36_000_000u32, 24_000_000u32),
            // 96 MHz core, ÷2=48 MHz bus, ÷4=24 MHz flash
            ClockSpeed::Mhz96 => (1u8, 3u8, 96_000_000u32, 48_000_000u32, 24_000_000u32),
            // 120 MHz core, ÷2=60 MHz bus, ÷5=24 MHz flash
            ClockSpeed::Mhz120 => (1u8, 4u8, 120_000_000u32, 60_000_000u32, 24_000_000u32),
        };

        let (range0, frdiv, prdiv, vdiv) = compute_pll_params(osc_cfg.crystal.to_hz(), core_hz);

        // -- Step 0: Set SIM clock dividers before switching clock source --
        // SAFETY: CLKDIV1 fields are 4 bits each; values 0..=4 all fit.
        unsafe {
            sim.clkdiv1().write(|w| {
                w.outdiv1().bits(0)        // ÷1 → core = PLL out
                 .outdiv2().bits(outdiv2)  // ÷(outdiv2+1) → bus
                 .outdiv4().bits(outdiv4)  // ÷(outdiv4+1) → flash
            });
        }

        // -- Step 1: Enable external oscillator with requested load capacitors --
        let caps = osc_cfg.load_caps_pf;
        osc.cr().write(|w| {
            w.erclken()._1()
             .sc2p().bit(caps & 2 != 0)
             .sc4p().bit(caps & 4 != 0)
             .sc8p().bit(caps & 8 != 0)
             .sc16p().bit(caps & 16 != 0)
        });

        // -- Step 2: FEI → FBE (FLL Bypassed External) --
        // SAFETY: range0 is a 2-bit field (1 or 2).
        unsafe {
            mcg.c2().write(|w| {
                let w = w.range0().bits(range0).erefs0().oscillator();
                if osc_cfg.high_gain {
                    w.hgo0().high_gain()
                } else {
                    w.hgo0().low_power()
                }
            });
        }

        mcg.c1().write(|w| {
            // SAFETY: frdiv is a 3-bit field (0..=7).
            let w = unsafe { w.frdiv().bits(frdiv) };
            w.clks().external()  // Select external reference clock
             .irefs().external() // External FLL reference
        });

        // Wait for oscillator to initialize
        while mcg.s().read().oscinit0().bit_is_clear() {}
        // Wait for clock source to switch to external reference
        while !mcg.s().read().clkst().is_external() {}
        // Wait for FLL reference to switch to external
        while mcg.s().read().irefst().is_internal() {}

        // -- Step 3: FBE → PBE (PLL Bypassed External) --
        // SAFETY: prdiv0 is a 5-bit field (0..=24), vdiv0 is a 5-bit field (0..=31).
        unsafe {
            mcg.c5().write(|w| w.prdiv0().bits(prdiv));
            mcg.c6().write(|w| w.vdiv0().bits(vdiv).plls()._1());
        }

        // Wait for PLL to be selected as PLLS clock source
        while !mcg.s().read().pllst().is_pll() {}
        // Wait for PLL to lock
        while !mcg.s().read().lock0().is_locked() {}

        // -- Step 4: PBE → PEE (PLL Engaged External) --
        mcg.c1().modify(|_, w| w.clks().fll_pll());
        while !mcg.s().read().clkst().is_pll() {}

        Clocks {
            core_clk: Hertz::from_raw(core_hz),
            bus_clk: Hertz::from_raw(bus_hz),
            flash_clk: Hertz::from_raw(flash_hz),
            pll_active: true,
        }
    }

    /// Configure the clock tree in FEI (FLL Engaged Internal) mode using only
    /// the factory-trimmed 32.768 kHz slow internal reference clock.
    ///
    /// Does not require an external crystal and leaves the OSC peripheral unused.
    /// Note that FEI mode cannot drive the USB0 full-speed controller.
    pub fn freeze_fei(self, speed: FeiSpeed, sim: &pac::Sim) -> Clocks {
        let mcg = self.mcg;

        let (outdiv2, outdiv4, core_hz, bus_hz, flash_hz) = match speed {
            FeiSpeed::Mhz21 => (0u8, 0u8, 20_971_520u32, 20_971_520u32, 20_971_520u32),
            FeiSpeed::Mhz48 => (0u8, 1u8, 47_972_352u32, 47_972_352u32, 23_986_176u32),
        };

        // Set SIM dividers before increasing FLL range
        // SAFETY: CLKDIV1 fields are 4 bits each; 0 and 1 fit.
        unsafe {
            sim.clkdiv1().write(|w| {
                w.outdiv1().bits(0)
                 .outdiv2().bits(outdiv2)
                 .outdiv4().bits(outdiv4)
            });
        }

        // Ensure FEI clock selection (CLKS=00 FLL/PLL, IREFS=1 slow IRC, PLLS=0 FLL)
        mcg.c6().modify(|_, w| w.plls()._0());
        while mcg.s().read().pllst().is_pll() {}
        mcg.c1().modify(|_, w| w.clks().fll_pll().irefs().internal());
        while !mcg.s().read().irefst().is_internal() {}
        while !mcg.s().read().clkst().is_fll() {}

        // Configure DCO range (preserving factory trim bits in C4[4:0])
        match speed {
            FeiSpeed::Mhz21 => {
                mcg.c4().modify(|_, w| w.dmx32()._0().drst_drs()._00());
            }
            FeiSpeed::Mhz48 => {
                mcg.c4().modify(|_, w| w.dmx32()._1().drst_drs()._01());
            }
        }

        // FLL lock stabilization delay (~1 ms per RM §24.5.1 / datasheet t_fll_acquire)
        // At up to 48 MHz, ~50,000 cycles is >1 ms.
        cortex_m::asm::delay(60_000);

        Clocks {
            core_clk: Hertz::from_raw(core_hz),
            bus_clk: Hertz::from_raw(bus_hz),
            flash_clk: Hertz::from_raw(flash_hz),
            pll_active: false,
        }
    }
}

/// Saved MCG state for restoring after BLPI exit.
///
/// Created by [`enter_blpi`](Clocks::enter_blpi), consumed by
/// [`exit_blpi`](Clocks::exit_blpi).
pub struct PeeState {
    core_clk: Hertz,
    bus_clk: Hertz,
    flash_clk: Hertz,
    clkdiv1: u32,
    was_pee: bool,
}

/// Reduced-frequency clocks for VLPR mode (BLPI).
///
/// In BLPI mode the MCG outputs the fast internal reference clock (4 MHz with
/// `FCRDIV=/1`), divided by SIM `CLKDIV1` to meet VLPR limits:
/// - **mk20d7**: 4 MHz core, 1 MHz bus, 1 MHz flash
/// - **mk20d5**: 2 MHz core, 1 MHz bus, 1 MHz flash
///
/// The `Clocks` token is consumed to prevent peripheral drivers from using
/// stale frequency values.
pub struct BlpiClocks {
    core_clk: Hertz,
    bus_clk: Hertz,
    flash_clk: Hertz,
}

impl BlpiClocks {
    /// Core clock frequency in BLPI mode.
    pub fn core_clk(&self) -> Hertz {
        self.core_clk
    }

    /// Bus clock frequency in BLPI mode.
    pub fn bus_clk(&self) -> Hertz {
        self.bus_clk
    }

    /// Flash clock frequency in BLPI mode.
    pub fn flash_clk(&self) -> Hertz {
        self.flash_clk
    }
}

impl Clocks {
    /// Transition MCG from PEE (or FEI) to BLPI for VLPR mode entry.
    ///
    /// MCG transition path:
    /// - From PEE: PEE → PBE → FBE → FBI → BLPI
    /// - From FEI: FEI → FBI → BLPI
    ///
    /// Sets `MCG_SC[FCRDIV] = /1` for a 4 MHz fast internal reference clock and
    /// adjusts SIM dividers so all clocks stay within VLPR limits:
    /// - **mk20d7**: 4 MHz core, 1 MHz bus, 1 MHz flash
    /// - **mk20d5**: 2 MHz core, 1 MHz bus, 1 MHz flash
    ///
    /// Returns `BlpiClocks` (reduced-frequency token) and `PeeState`
    /// (saved state for restoring normal run clocks later).
    pub fn enter_blpi(self, sim: &pac::Sim) -> (BlpiClocks, PeeState) {
        let mcg = Self::mcg_regs();

        // Save current frequencies, clock mode, and SIM dividers for restoration
        let saved = PeeState {
            core_clk: self.core_clk,
            bus_clk: self.bus_clk,
            flash_clk: self.flash_clk,
            clkdiv1: sim.clkdiv1().read().bits(),
            was_pee: self.pll_active,
        };

        if self.pll_active {
            // -- Step 1: PEE → PBE --
            mcg.c1().modify(|_, w| w.clks().external());
            while !mcg.s().read().clkst().is_external() {}

            // -- Step 2: PBE → FBE --
            mcg.c6().modify(|_, w| w.plls()._0());
            while mcg.s().read().pllst().is_pll() {}

            // -- Step 3: FBE → FBI --
            mcg.c1().modify(|_, w| w.clks().internal().irefs().internal());
            while !mcg.s().read().clkst().is_internal() {}
            while !mcg.s().read().irefst().is_internal() {}
        } else {
            // -- FEI → FBI --
            mcg.c1().modify(|_, w| w.clks().internal());
            while !mcg.s().read().clkst().is_internal() {}
        }

        // Ensure slow IRC is selected before changing FCRDIV (RM §24.3.7 note)
        mcg.c2().modify(|_, w| w.ircs().slow_irc());
        while mcg.s().read().ircst().is_fast() {}

        // Set Fast IRC divider to /1 (4 MHz); write LOCS0=0 to preserve w1c status
        mcg.sc().modify(|_, w| w.fcrdiv()._000().locs0()._0());

        // Select fast internal reference clock (4 MHz undivided)
        mcg.c2().modify(|_, w| w.ircs().fast_irc());
        while !mcg.s().read().ircst().is_fast() {}

        // -- Step 4: FBI → BLPI --
        // Set LP bit to disable FLL in bypass mode
        mcg.c2().modify(|_, w| w.lp().fll_pll_disabled());

        // -- Step 5: Adjust SIM dividers for VLPR limits --
        // Fast IRC = 4 MHz.
        // mk20d7: core ≤ 4 MHz (/1), bus ≤ 1 MHz (/4), flash ≤ 1 MHz (/4)
        // mk20d5: core ≤ 2 MHz (/2), bus ≤ 1 MHz (/4), flash ≤ 1 MHz (/4)
        #[cfg(feature = "mk20d7")]
        let blpi_clocks = {
            sim.clkdiv1().write(|w| {
                w.outdiv1().div1()  // ÷1 → 4 MHz core
                 .outdiv2().div4()  // ÷4 → 1 MHz bus
                 .outdiv4().div4()  // ÷4 → 1 MHz flash
            });
            BlpiClocks {
                core_clk: Hertz::from_raw(4_000_000),
                bus_clk: Hertz::from_raw(1_000_000),
                flash_clk: Hertz::from_raw(1_000_000),
            }
        };

        #[cfg(feature = "mk20d5")]
        let blpi_clocks = {
            sim.clkdiv1().write(|w| {
                w.outdiv1().div2()  // ÷2 → 2 MHz core
                 .outdiv2().div4()  // ÷4 → 1 MHz bus
                 .outdiv4().div4()  // ÷4 → 1 MHz flash
            });
            BlpiClocks {
                core_clk: Hertz::from_raw(2_000_000),
                bus_clk: Hertz::from_raw(1_000_000),
                flash_clk: Hertz::from_raw(1_000_000),
            }
        };

        (blpi_clocks, saved)
    }

    /// Transition MCG from BLPI back to PEE or FEI (normal run mode).
    ///
    /// Restores clock dividers and frequencies to the values saved
    /// when [`enter_blpi`](Clocks::enter_blpi) was called.
    pub fn exit_blpi(_blpi: BlpiClocks, saved: PeeState, sim: &pac::Sim) -> Clocks {
        let mcg = Self::mcg_regs();

        // -- Step 1: BLPI → FBI --
        mcg.c2().modify(|_, w| w.lp().fll_pll_active());

        if saved.was_pee {
            // -- Step 2: FBI → FBE --
            mcg.c1().modify(|_, w| w.clks().external().irefs().external());
            while !mcg.s().read().clkst().is_external() {}
            while mcg.s().read().irefst().is_internal() {}

            // -- Step 3: Restore SIM dividers before PLL engagement --
            // SAFETY: Restoring the exact CLKDIV1 value saved during enter_blpi().
            unsafe { sim.clkdiv1().write(|w| w.bits(saved.clkdiv1)) };

            // -- Step 4: FBE → PBE --
            mcg.c6().modify(|_, w| w.plls()._1());
            while !mcg.s().read().pllst().is_pll() {}
            while !mcg.s().read().lock0().is_locked() {}

            // -- Step 5: PBE → PEE --
            mcg.c1().modify(|_, w| w.clks().fll_pll());
            while !mcg.s().read().clkst().is_pll() {}
        } else {
            // -- Restore SIM dividers before switching back to FLL --
            // SAFETY: Restoring the exact CLKDIV1 value saved during enter_blpi().
            unsafe { sim.clkdiv1().write(|w| w.bits(saved.clkdiv1)) };

            // -- FBI → FEI --
            mcg.c1().modify(|_, w| w.clks().fll_pll().irefs().internal());
            while !mcg.s().read().clkst().is_fll() {}
        }

        Clocks {
            core_clk: saved.core_clk,
            bus_clk: saved.bus_clk,
            flash_clk: saved.flash_clk,
            pll_active: saved.was_pee,
        }
    }

    /// Access the MCG register block after the PAC peripheral was consumed.
    ///
    /// This is safe because the PAC `Mcg` is consumed by `freeze*()` and never
    /// reconstructed — no `steal()` call exists for MCG in this crate. Only
    /// `Clocks` methods access MCG afterwards, and `enter_blpi()` consumes
    /// `Clocks` while `exit_blpi()` consumes `BlpiClocks`, so at most one
    /// context can access MCG registers at a time. This guarantees exclusive
    /// access to MCG through the ownership chain.
    fn mcg_regs() -> &'static pac::mcg::RegisterBlock {
        // SAFETY: PAC Mcg was consumed by freeze*() and is never reconstructed.
        // Exclusive access is enforced by the Clocks/BlpiClocks ownership chain.
        unsafe { &*pac::Mcg::PTR }
    }
}
