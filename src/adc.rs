use core::marker::PhantomData;

use crate::clocks::Clocks;
use crate::pac;

// ----- Instance Markers -----

/// Marker type for ADC0.
pub struct Adc0;

/// Marker type for ADC1 (mk20d7 only).
#[cfg(feature = "mk20d7")]
pub struct Adc1;

// ----- Configuration Enums -----

/// Well-known MK20 ADC channel numbers (`SC1n[ADCH]`, RM §3.7.1.3.1).
pub mod channel {
    /// Differential pair 0 (`ADC0_DP0` - `ADC0_DM0`), or single-ended `ADC0_DP0`.
    pub const DAD0: u8 = 0;
    /// Differential pair 1 (`ADCx_DP1` - `ADCx_DM1`), or single-ended `ADCx_DP1`.
    pub const DAD1: u8 = 1;
    /// Differential pair 2 (`ADCx_DP2` - `ADCx_DM2`), or single-ended `ADCx_DP2`.
    pub const DAD2: u8 = 2;
    /// Differential pair 3 (`ADC0_DP3` - `ADC0_DM3`), or single-ended `ADC0_DP3`.
    pub const DAD3: u8 = 3;
    /// Single-ended `ADC0_DM0` (onboard ambient light sensor on FRDM-K20D50M).
    pub const DM0: u8 = 19;
    /// Single-ended `ADC0_DM3`.
    pub const DM3: u8 = 21;
    /// Internal 1.2 V `VREF_OUT` reference (enable VREF module first).
    pub const VREF_OUT: u8 = 22;
    /// Internal temperature sensor (single-ended or differential).
    pub const TEMP_SENSOR: u8 = 26;
    /// Internal ~1.0 V bandgap reference (enable `PMC::set_bandgap_buffer(true)` first).
    pub const BANDGAP: u8 = 27;
    /// `VREFSH` high reference (single-ended), or `-VREFSH` in differential mode.
    pub const VREFSH: u8 = 29;
    /// `VREFSL` low reference (single-ended).
    pub const VREFSL: u8 = 30;
}

/// ADC conversion resolution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Resolution {
    /// 8-bit conversion (9-bit in differential mode).
    Bits8,
    /// 10-bit conversion (11-bit in differential mode).
    Bits10,
    /// 12-bit conversion (13-bit in differential mode).
    Bits12,
    /// 16-bit conversion.
    Bits16,
}

/// Hardware averaging configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Averaging {
    /// Hardware averaging disabled.
    Disabled,
    /// Average 4 samples.
    Avg4,
    /// Average 8 samples.
    Avg8,
    /// Average 16 samples.
    Avg16,
    /// Average 32 samples.
    Avg32,
}

/// ADC channel multiplexer bank (`CFG2[MUXSEL]`) for channels 4–7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ChannelBank {
    /// ADxxA channels (`MUXSEL = 0`, default).
    A,
    /// ADxxB channels (`MUXSEL = 1`).
    B,
}

/// ADC voltage reference pair (`SC2[REFSEL]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VoltageRef {
    /// Default reference pair (`VREFH` / `VREFL`).
    Default,
    /// Alternate reference pair (`VALTH` / `VALTL`, typically `VREF_OUT` / `VSSA`).
    Alternate,
}

/// ADC hardware compare mode (`SC2[ACFE, ACFGT, ACREN]`, `CV1`, `CV2`, RM Table 31-4).
///
/// When enabled, conversions only complete (set `COCO` and fire interrupts/DMA)
/// if the result satisfies the compare condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CompareMode {
    /// Hardware compare disabled (every conversion completes).
    Disabled,
    /// Complete only when `result < threshold`.
    LessThan(u16),
    /// Complete only when `result >= threshold`.
    GreaterOrEqual(u16),
    /// Complete only when `low <= result <= high` (inclusive range).
    InsideRange { low: u16, high: u16 },
    /// Complete only when `result < low || result > high` (exclusive outside range).
    OutsideRange { low: u16, high: u16 },
}

// ----- Error -----

/// ADC calibration failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CalibrationError;

// ----- Driver Type -----

/// ADC driver for single-shot conversions.
///
/// Provides blocking single-ended ADC reads with configurable resolution
/// and hardware averaging. Call [`calibrate`](Adc::calibrate) after
/// construction for best accuracy.
pub struct Adc<ADC> {
    _adc: PhantomData<ADC>,
}

// ----- Extension Trait -----

/// Extension trait for creating ADC drivers from PAC ADC peripherals.
///
/// Consumes the ADC peripheral, enables its clock gate, and configures
/// sensible defaults (10-bit, bus/2 clock, /4 divider, long sample time).
pub trait AdcExt: Sized {
    type Instance;

    /// Initialize the ADC with default configuration.
    ///
    /// Defaults: 10-bit resolution, bus clock /2, ADIV /4, long sample time,
    /// software trigger, no averaging. Call [`Adc::calibrate`] afterward
    /// for best accuracy.
    ///
    /// The `clocks` parameter is required to prove that clocks have been
    /// configured, ensuring the ADC input clock is valid. The ADC clock
    /// is derived from the bus clock via the ADICLK and ADIV settings.
    fn adc(self, clocks: &Clocks, sim: &pac::Sim) -> Adc<Self::Instance>;
}

// ----- Per-instance macro -----

macro_rules! adc_impl {
    ($PacType:ty, $Instance:ty, $scgc_reg:ident, $scgc_field:ident, $dma_source:expr) => {
        impl Adc<$Instance> {
            fn regs() -> &'static <$PacType as core::ops::Deref>::Target {
                // SAFETY: PTR is a valid pointer to the ADC register block.
                unsafe { &*<$PacType>::PTR }
            }

            fn init() -> Self {
                let adc = Self::regs();

                // CFG1: bus/2 clock, 10-bit, long sample, /4 divider, normal power
                adc.cfg1().write(|w| {
                    w.adiclk()._01()    // bus clock / 2
                     .mode().bits10()   // 10-bit resolution
                     .adlsmp()._1()    // long sample time
                     .adiv()._10()     // divide by 4
                     .adlpc()._0()     // normal power
                });

                // CFG2: ADxxA channels, normal speed, longest sample
                adc.cfg2().write(|w| {
                    w.muxsel()._0()    // ADxxA channels
                     .adhsc()._0()     // normal speed
                     .adacken()._0()   // async clock disabled
                     .adlsts()._00()   // default longest sample time
                });

                // SC2: software trigger, default VREF, no compare, no DMA
                adc.sc2().write(|w| {
                    w.adtrg()._0()     // software trigger
                     .refsel().default() // VREFH/VREFL
                });

                // SC3: no averaging, no continuous, no calibration
                adc.sc3().write(|w| w);

                // SC1A: disable conversions (ADCH = 0x1F)
                adc.sc1(0).write(|w| w.adch()._11111());

                Adc { _adc: PhantomData }
            }

            /// Set the ADC conversion resolution.
            pub fn set_resolution(&mut self, res: Resolution) {
                let adc = Self::regs();
                adc.cfg1().modify(|_, w| match res {
                    Resolution::Bits8 => w.mode().bits8(),
                    Resolution::Bits10 => w.mode().bits10(),
                    Resolution::Bits12 => w.mode().bits12(),
                    Resolution::Bits16 => w.mode().bits16(),
                });
            }

            /// Set the hardware averaging mode.
            pub fn set_averaging(&mut self, avg: Averaging) {
                let adc = Self::regs();
                // Use write() instead of modify() to avoid w1c hazard with CALF
                match avg {
                    Averaging::Disabled => {
                        adc.sc3().write(|w| w);
                    }
                    Averaging::Avg4 => {
                        adc.sc3().write(|w| w.avge()._1().avgs()._00());
                    }
                    Averaging::Avg8 => {
                        adc.sc3().write(|w| w.avge()._1().avgs()._01());
                    }
                    Averaging::Avg16 => {
                        adc.sc3().write(|w| w.avge()._1().avgs()._10());
                    }
                    Averaging::Avg32 => {
                        adc.sc3().write(|w| w.avge()._1().avgs()._11());
                    }
                }
            }

            /// Run the ADC self-calibration sequence.
            ///
            /// Temporarily reconfigures the ADC for maximum accuracy (16-bit,
            /// 32-sample averaging, slow clock), then restores the previous
            /// configuration. Returns `Err` if calibration fails.
            ///
            /// Blocks until calibration completes. This assumes the ADC
            /// hardware is functioning correctly — there is no timeout.
            pub fn calibrate(&mut self) -> Result<(), CalibrationError> {
                let adc = Self::regs();

                // Save current configuration
                let saved_cfg1 = adc.cfg1().read().bits();
                let saved_sc3 = adc.sc3().read().bits();

                // Configure for calibration: 16-bit, bus/2, /8, long sample
                adc.cfg1().write(|w| {
                    w.adiclk()._01()    // bus clock / 2
                     .mode().bits16()   // 16-bit for max accuracy
                     .adlsmp()._1()    // long sample time
                     .adiv()._11()     // divide by 8
                     .adlpc()._0()     // normal power
                });

                // Start calibration with 32-sample averaging
                adc.sc3().write(|w| {
                    w.cal().set_bit()
                     .avge()._1()
                     .avgs()._11()
                });

                // Wait for calibration to complete (COCO in SC1A)
                while adc.sc1(0).read().coco().is_0() {}

                // Check for calibration failure
                if adc.sc3().read().calf().is_1() {
                    // Clear CALF (w1c)
                    adc.sc3().write(|w| w.calf()._1());
                    // SAFETY: Restoring previously-read register value.
                    adc.cfg1().write(|w| unsafe { w.bits(saved_cfg1) });
                    // SAFETY: Restoring saved_sc3 with CALF bit (bit 6) cleared.
                    // Using raw bits because modify() would risk a w1c hazard on CALF.
                    adc.sc3().write(|w| unsafe { w.bits(saved_sc3 & !(1 << 6)) });
                    return Err(CalibrationError);
                }

                // Calculate plus-side gain calibration value
                // Formula from K20 reference manual section 28.4.6
                let plus: u32 = adc.clps().read().clps().bits() as u32
                    + adc.clp4().read().clp4().bits() as u32
                    + adc.clp3().read().clp3().bits() as u32
                    + adc.clp2().read().clp2().bits() as u32
                    + adc.clp1().read().clp1().bits() as u32
                    + adc.clp0().read().clp0().bits() as u32;
                let pg = ((plus / 2) | 0x8000) as u16;
                // SAFETY: pg is a 16-bit field; the calibration formula produces
                // a value with bit 15 set (the 0x8000 OR), fitting in u16.
                adc.pg().write(|w| unsafe { w.pg().bits(pg) });

                // Calculate minus-side gain calibration value
                let minus: u32 = adc.clms().read().clms().bits() as u32
                    + adc.clm4().read().clm4().bits() as u32
                    + adc.clm3().read().clm3().bits() as u32
                    + adc.clm2().read().clm2().bits() as u32
                    + adc.clm1().read().clm1().bits() as u32
                    + adc.clm0().read().clm0().bits() as u32;
                let mg = ((minus / 2) | 0x8000) as u16;
                // SAFETY: mg is a 16-bit field; same calibration formula as pg.
                adc.mg().write(|w| unsafe { w.mg().bits(mg) });

                // SAFETY: Restoring previously-read register value.
                adc.cfg1().write(|w| unsafe { w.bits(saved_cfg1) });
                // Restore SC3 without CALF or CAL bits
                // SAFETY: Restoring saved_sc3 with CAL (bit 7) and CALF (bit 6) cleared.
                adc.sc3().write(|w| unsafe { w.bits(saved_sc3 & !((1 << 7) | (1 << 6))) });

                Ok(())
            }

            /// Perform a single-shot ADC conversion on the given channel.
            ///
            /// Blocks until the conversion is complete. This assumes the ADC
            /// hardware is functioning correctly — there is no timeout.
            ///
            /// Channel numbers are hardware-specific (see [`channel`] constants:
            /// 0-23 for external/internal inputs, 22=VREF_OUT, 26=temp sensor,
            /// 27=bandgap, 29=VREFSH, 30=VREFSL).
            pub fn read(&mut self, channel: u8) -> u16 {
                let adc = Self::regs();

                // Start conversion: write channel to SC1A
                // write() starts from zero → DIFF=0 (single-ended), AIEN=0 (no interrupt)
                // SAFETY: adch is a 5-bit field; masked to 0x1F.
                adc.sc1(0).write(|w| unsafe { w.adch().bits(channel & 0x1F) });

                // Wait for conversion complete
                while adc.sc1(0).read().coco().is_0() {}

                // Read result
                adc.r(0).read().d().bits()
            }

            /// Perform a single-shot differential ADC conversion (`SC1A[DIFF = 1]`).
            ///
            /// Returns the signed two's-complement result (9-, 11-, 13-, or 16-bit
            /// sign-extended to `i16` by hardware per RM §31.4.4.1).
            ///
            /// Valid differential channels on MK20DX128/256: [`channel::DAD0`],
            /// [`channel::DAD3`], [`channel::TEMP_SENSOR`], [`channel::BANDGAP`],
            /// and [`channel::VREFSH`].
            pub fn read_differential(&mut self, channel: u8) -> i16 {
                let adc = Self::regs();
                adc.sc1(0).write(|w| unsafe {
                    w.diff()._1().adch().bits(channel & 0x1F)
                });
                while adc.sc1(0).read().coco().is_0() {}
                adc.r(0).read().d().bits() as i16
            }

            /// Select channel bank A or B (`CFG2[MUXSEL]`) for channels 4–7.
            pub fn set_channel_bank(&mut self, bank: ChannelBank) {
                Self::regs().cfg2().modify(|_, w| match bank {
                    ChannelBank::A => w.muxsel()._0(),
                    ChannelBank::B => w.muxsel()._1(),
                });
            }

            /// Select the voltage reference pair (`SC2[REFSEL]`).
            pub fn set_voltage_ref(&mut self, vref: VoltageRef) {
                Self::regs().sc2().modify(|_, w| match vref {
                    VoltageRef::Default => w.refsel().default(),
                    VoltageRef::Alternate => w.refsel().alternate(),
                });
            }

            /// Configure hardware compare (`SC2[ACFE, ACFGT, ACREN]`, `CV1`, `CV2`).
            pub fn set_compare(&mut self, mode: CompareMode) {
                let adc = Self::regs();
                match mode {
                    CompareMode::Disabled => {
                        adc.sc2().modify(|_, w| w.acfe()._0().acren()._0().acfgt()._0());
                    }
                    CompareMode::LessThan(thresh) => {
                        adc.cv1().write(|w| unsafe { w.cv().bits(thresh) });
                        adc.sc2().modify(|_, w| w.acfe()._1().acren()._0().acfgt()._0());
                    }
                    CompareMode::GreaterOrEqual(thresh) => {
                        adc.cv1().write(|w| unsafe { w.cv().bits(thresh) });
                        adc.sc2().modify(|_, w| w.acfe()._1().acren()._0().acfgt()._1());
                    }
                    CompareMode::InsideRange { low, high } => {
                        // RM Table 31-4: ACREN=1, ACFGT=1, CV1 <= CV2 => CV1 <= val <= CV2
                        let (lo, hi) = if low <= high { (low, high) } else { (high, low) };
                        adc.cv1().write(|w| unsafe { w.cv().bits(lo) });
                        adc.cv2().write(|w| unsafe { w.cv().bits(hi) });
                        adc.sc2().modify(|_, w| w.acfe()._1().acren()._1().acfgt()._1());
                    }
                    CompareMode::OutsideRange { low, high } => {
                        // RM Table 31-4: ACREN=1, ACFGT=0, CV1 <= CV2 => val < CV1 || val > CV2
                        let (lo, hi) = if low <= high { (low, high) } else { (high, low) };
                        adc.cv1().write(|w| unsafe { w.cv().bits(lo) });
                        adc.cv2().write(|w| unsafe { w.cv().bits(hi) });
                        adc.sc2().modify(|_, w| w.acfe()._1().acren()._1().acfgt()._0());
                    }
                }
            }

            /// Start a non-blocking single-shot conversion on `SC1A`.
            pub fn start_conversion(&mut self, channel: u8, differential: bool, enable_irq: bool) {
                Self::regs().sc1(0).write(|w| unsafe {
                    w.diff()
                        .bit(differential)
                        .aien()
                        .bit(enable_irq)
                        .adch()
                        .bits(channel & 0x1F)
                });
            }

            /// Returns `true` if a conversion on `SC1A` has completed (`SC1A[COCO]`).
            pub fn is_complete(&self) -> bool {
                Self::regs().sc1(0).read().coco().is_1()
            }

            /// Read the raw result register `RA` (`R[0]`), clearing `COCO`.
            pub fn read_result_raw(&self) -> u16 {
                Self::regs().r(0).read().d().bits()
            }

            /// Convenience helper to read the internal temperature sensor (`channel::TEMP_SENSOR`).
            pub fn read_temp_sensor(&mut self) -> u16 {
                self.read(channel::TEMP_SENSOR)
            }

            /// Convenience helper to read the internal ~1.0 V bandgap (`channel::BANDGAP`).
            ///
            /// Enable the PMC bandgap buffer first (`pmc.set_bandgap_buffer(true)`).
            pub fn read_bandgap(&mut self) -> u16 {
                self.read(channel::BANDGAP)
            }

            /// Convenience helper to read the internal 1.2 V `VREF_OUT` (`channel::VREF_OUT`).
            ///
            /// Enable the VREF module first (`vref.enable(VrefConfig::default())`).
            pub fn read_vref_out(&mut self) -> u16 {
                self.read(channel::VREF_OUT)
            }

            /// Convenience helper to read `VREFSH` (`channel::VREFSH`, full-scale reference).
            pub fn read_vrefsh(&mut self) -> u16 {
                self.read(channel::VREFSH)
            }

            /// Convenience helper to read `VREFSL` (`channel::VREFSL`, zero reference).
            pub fn read_vrefsl(&mut self) -> u16 {
                self.read(channel::VREFSL)
            }

            /// Release the ADC peripheral, returning the PAC type.
            ///
            /// Pins are not returned since they were consumed during construction.
            ///
            /// # Safety
            ///
            /// The caller must ensure no other code holds a reference to this
            /// peripheral's registers.
            pub unsafe fn release(self) -> $PacType {
                <$PacType>::steal()
            }

            /// Return the result register (RA) address for DMA configuration.
            pub fn result_dma_addr() -> u32 {
                <$PacType>::PTR as u32 + 0x10 // R[0] (RA) offset
            }

            /// Return the SC1A register address for DMA mux writes.
            ///
            /// `SC1[0]` (SC1A) is at offset 0x00 from the ADC base address.
            /// Used by multi-channel scan to let DMA write the next channel
            /// number into SC1A between conversions.
            pub fn sc1a_dma_addr() -> u32 {
                <$PacType>::PTR as u32 // SC1[0] is at offset 0x00
            }

            /// Start a DMA-backed multi-sample read.
            ///
            /// Configures the ADC for continuous conversion with DMA enabled.
            /// Each conversion result is written to `results` via DMA.
            /// The DMA major loop count equals `results.len()`.
            ///
            /// After the transfer completes, continuous mode and DMA are disabled.
            ///
            /// # Arguments
            /// * `channel` — ADC input channel (0-23, or special channels).
            /// * `results` — Buffer for conversion results (16-bit each).
            /// * `ch` — DMA channel to use.
            pub fn read_dma<'a, const DMA_CH: u8>(
                &'a mut self,
                channel: u8,
                results: &'a mut [u16],
                ch: &'a mut crate::dma::DmaChannel<DMA_CH>,
            ) -> crate::dma::DmaTransfer<'a, DMA_CH> {
                let adc = Self::regs();

                // Enable DMA and continuous conversion
                adc.sc2().modify(|_, w| w.dmaen()._1());
                adc.sc3().write(|w| w.adco()._1());

                // Configure DMA: ADC RA → memory buffer (16-bit)
                unsafe {
                    ch.configure_peripheral_read(
                        Self::result_dma_addr(),
                        results.as_mut_ptr() as *mut u8,
                        crate::dma::TransferSize::Bits16,
                        results.len() as u16,
                    );
                }

                ch.set_source($dma_source);
                ch.enable_request();

                // Start first conversion
                // SAFETY: adch is a 5-bit field; masked to 0x1F.
                adc.sc1(0).write(|w| unsafe { w.adch().bits(channel & 0x1F) });

                crate::dma::DmaTransfer { channel: ch }
            }
        }

        impl AdcExt for $PacType {
            type Instance = $Instance;

            fn adc(self, _clocks: &Clocks, sim: &pac::Sim) -> Adc<$Instance> {
                sim.$scgc_reg().modify(|_, w| w.$scgc_field().enabled());
                Adc::<$Instance>::init()
            }
        }
    };
}

// Both variants have ADC0
adc_impl!(pac::Adc0, Adc0, scgc6, adc0, crate::dma::DmaSource::ADC0);

// Only mk20d7 has ADC1
#[cfg(feature = "mk20d7")]
adc_impl!(pac::Adc1, Adc1, scgc3, adc1, crate::dma::DmaSource::ADC1);

// ----- PDB-triggered continuous scanning -----

/// Configuration for PDB-triggered continuous ADC scanning.
///
/// Hardware averaging is not a field here: a scan keeps the averaging that
/// [`Adc::set_averaging`] set (call it after [`Adc::calibrate`], which
/// restores SC3). Each PDB trigger then gives one averaged result, so the
/// averaged conversion must end before the next trigger: about 12 µs per
/// sample at the default 10-bit, long-sample, bus/8 ADC clock at 72 MHz.
///
/// If one (averaged) conversion takes longer than the PDB period, the next
/// trigger sets a PDB sequence error and the scan stops for good: it keeps
/// the last results and does not update them. Starting a new scan clears
/// the error.
pub struct ScanConfig {
    /// ADC channels to scan (1-2 for basic mode).
    ///
    /// For 3+ channels, DMA channel linking is used to cycle the ADC
    /// channel mux automatically.
    pub channels: &'static [u8],
    /// PDB counter modulus (sets scan repetition period in PDB clock ticks).
    pub modulus: u16,
    /// PDB prescaler divider.
    pub prescaler: crate::pdb::Prescaler,
    /// PDB prescaler multiplication factor.
    pub multiplier: crate::pdb::Multiplier,
}

/// Handle for a running continuous ADC scan.
///
/// Dropping this value stops the scan by disabling PDB, ADC hardware
/// trigger, and DMA.
pub struct ContinuousScan<'a, const DMA_CH: u8> {
    dma_ch: &'a mut crate::dma::DmaChannel<DMA_CH>,
    pdb: &'a mut crate::pdb::Pdb,
    results: *const u16,
    num_channels: usize,
}

impl<'a, const DMA_CH: u8> ContinuousScan<'a, DMA_CH> {
    /// Read the latest value for a channel index.
    ///
    /// Uses a volatile read since DMA writes asynchronously.
    ///
    /// # Panics
    ///
    /// Panics if `index >= num_channels`.
    pub fn read_latest(&self, index: usize) -> u16 {
        assert!(index < self.num_channels);
        // SAFETY: DMA is writing to results buffer asynchronously. Volatile
        // read ensures we get the latest value without compiler reordering.
        unsafe { core::ptr::read_volatile(self.results.add(index)) }
    }

    /// Stop the scan and return borrowed resources.
    pub fn stop(mut self) -> (&'a mut crate::dma::DmaChannel<DMA_CH>, &'a mut crate::pdb::Pdb) {
        self.cleanup();
        let dma_ch_ptr = self.dma_ch as *mut crate::dma::DmaChannel<DMA_CH>;
        let pdb_ptr = self.pdb as *mut crate::pdb::Pdb;
        // SAFETY: We need to return the references while preventing Drop.
        // The raw pointers preserve the original 'a lifetime, and cleanup()
        // ensures hardware is stopped before we return the references.
        core::mem::forget(self);
        unsafe { (&mut *dma_ch_ptr, &mut *pdb_ptr) }
    }

    fn cleanup(&mut self) {
        // Disable PDB
        self.pdb.disable();
        // Disable DMA request
        self.dma_ch.disable_request();
        self.dma_ch.clear_done();
    }
}

impl<'a, const DMA_CH: u8> Drop for ContinuousScan<'a, DMA_CH> {
    fn drop(&mut self) {
        self.cleanup();
    }
}

/// Handle for a running multi-channel (3+) ADC scan using DMA channel linking.
///
/// Uses two DMA channels: DMA-A reads ADC results into the buffer, and
/// DMA-A's channel link (minor and major loop) triggers DMA-B to write the
/// next channel number into SC1A. This cycles the ADC input mux automatically.
///
/// Dropping this value stops the scan by disabling PDB, ADC hardware
/// trigger, and both DMA channels.
pub struct MultiChannelScan<'a, const DMA_A: u8, const DMA_B: u8> {
    dma_a: &'a mut crate::dma::DmaChannel<DMA_A>,
    dma_b: &'a mut crate::dma::DmaChannel<DMA_B>,
    pdb: &'a mut crate::pdb::Pdb,
    results: *const u16,
    num_channels: usize,
}

impl<'a, const DMA_A: u8, const DMA_B: u8> MultiChannelScan<'a, DMA_A, DMA_B> {
    /// Read the latest value for a channel index.
    ///
    /// Uses a volatile read since DMA writes asynchronously.
    ///
    /// # Panics
    ///
    /// Panics if `index >= num_channels`.
    pub fn read_latest(&self, index: usize) -> u16 {
        assert!(index < self.num_channels);
        // SAFETY: DMA is writing to results buffer asynchronously. Volatile
        // read ensures we get the latest value without compiler reordering.
        unsafe { core::ptr::read_volatile(self.results.add(index)) }
    }

    /// Stop the scan and return borrowed resources.
    pub fn stop(
        mut self,
    ) -> (
        &'a mut crate::dma::DmaChannel<DMA_A>,
        &'a mut crate::dma::DmaChannel<DMA_B>,
        &'a mut crate::pdb::Pdb,
    ) {
        self.cleanup();
        let dma_a_ptr = self.dma_a as *mut crate::dma::DmaChannel<DMA_A>;
        let dma_b_ptr = self.dma_b as *mut crate::dma::DmaChannel<DMA_B>;
        let pdb_ptr = self.pdb as *mut crate::pdb::Pdb;
        // SAFETY: We need to return the references while preventing Drop.
        // The raw pointers preserve the original 'a lifetime, and cleanup()
        // ensures hardware is stopped before we return the references.
        core::mem::forget(self);
        unsafe { (&mut *dma_a_ptr, &mut *dma_b_ptr, &mut *pdb_ptr) }
    }

    fn cleanup(&mut self) {
        // Disable PDB
        self.pdb.disable();
        // Disable DMA requests on both channels
        self.dma_a.disable_request();
        self.dma_a.clear_done();
        self.dma_b.disable_request();
        self.dma_b.clear_done();
    }
}

impl<'a, const DMA_A: u8, const DMA_B: u8> Drop for MultiChannelScan<'a, DMA_A, DMA_B> {
    fn drop(&mut self) {
        self.cleanup();
    }
}

macro_rules! adc_scan_impl {
    ($PacType:ty, $Instance:ty, $dma_source:expr, $pdb_channel:literal) => {
        impl Adc<$Instance> {
            /// Start a PDB-triggered continuous multi-channel ADC scan.
            ///
            /// Configures the ADC for hardware-triggered conversions, sets up
            /// PDB pre-triggers for each channel, and uses DMA to read results
            /// into the provided buffer.
            ///
            /// # 2-channel path
            ///
            /// For 1-2 channels, PDB pre-trigger 0 triggers SC1A and
            /// pre-trigger 1 (back-to-back) triggers SC1B. The ADC asks for
            /// DMA when any `SC1n[COCO]` sets (K20 RM ch31, `SC2[DMAEN]`); the
            /// DMA reads RA, then RB (4 bytes on), then goes back to RA for the
            /// next scan. Reading a result register clears its COCO.
            ///
            /// Before 0.3.2 the DMA read RA for both slots, so `results[1]`
            /// held channel 0 and RB stayed unread, and `auto_disable`
            /// stopped the DMA after the first scan.
            ///
            /// # Arguments
            ///
            /// * `config` — Scan configuration (channels, timing).
            /// * `results` — Buffer for conversion results. Must have
            ///   `config.channels.len()` elements.
            /// * `dma_ch` — DMA channel for ADC result reads.
            /// * `pdb` — PDB driver.
            ///
            /// # Panics
            ///
            /// Panics if `config.channels` is empty, has more than 2 entries,
            /// or if `results.len() < config.channels.len()`.
            pub fn start_continuous_scan<'a, const DMA_CH: u8>(
                &'a mut self,
                config: &ScanConfig,
                results: &'a mut [u16],
                dma_ch: &'a mut crate::dma::DmaChannel<DMA_CH>,
                pdb: &'a mut crate::pdb::Pdb,
            ) -> ContinuousScan<'a, DMA_CH> {
                let num_ch = config.channels.len();
                assert!((1..=2).contains(&num_ch));
                assert!(results.len() >= num_ch);

                let adc = Self::regs();

                // 1. Enable hardware trigger mode and DMA
                adc.sc2().modify(|_, w| w.adtrg()._1().dmaen()._1());
                // Disable continuous mode — PDB triggers each conversion.
                // Keep AVGE/AVGS from set_averaging(); clear ADCO and CAL.
                // CALF (w1c) is written 0, which has no effect.
                let avg = adc.sc3().read().bits() & 0b0111;
                // SAFETY: only AVGE (bit 2) and AVGS (bits 1:0) can be set.
                adc.sc3().write(|w| unsafe { w.bits(avg) });

                // 2. Write channel mux values to SC1A (and SC1B if 2 channels)
                // SAFETY: adch is a 5-bit field; masked to 0x1F.
                adc.sc1(0).write(|w| unsafe {
                    w.adch().bits(config.channels[0] & 0x1F)
                });
                if num_ch >= 2 {
                    adc.sc1(1).write(|w| unsafe {
                        w.adch().bits(config.channels[1] & 0x1F)
                    });
                }

                // 3. Configure PDB
                pdb.configure(
                    crate::pdb::TriggerSource::Software,
                    config.prescaler,
                    config.multiplier,
                    config.modulus,
                );
                pdb.set_continuous(true);
                // A sequence error left from an earlier scan (a trigger that
                // came while a conversion ran) blocks the pre-trigger until
                // ERR is cleared; a disable does not clear it.
                pdb.clear_errors($pdb_channel);

                // Pre-trigger 0: delay=0, triggers SC1A → channel[0]
                pdb.set_pretrigger_delay($pdb_channel, 0, 0);
                pdb.enable_pretrigger($pdb_channel, 0);

                if num_ch >= 2 {
                    // Pre-trigger 1: back-to-back after pre-trigger 0
                    // triggers SC1B → channel[1]
                    pdb.enable_pretrigger($pdb_channel, 1);
                    pdb.enable_back_to_back($pdb_channel, 1);
                } else {
                    // A 2-channel scan before this one left pre-trigger 1
                    // on: it would convert SC1B into RB, which this scan
                    // never reads, and that COCO would keep the DMA request up.
                    pdb.disable_pretrigger($pdb_channel, 1);
                    pdb.disable_back_to_back($pdb_channel, 1);
                }

                // LDOK moves MOD and CHnDLY0 across only while PDBEN is set
                // (K20 RM ch35, SC[LDOK]), and configure() wrote PDBEN = 0.
                // The counter does not start before the software trigger.
                pdb.enable();
                pdb.load_ok();

                // 4. Configure DMA: RA (then RB) → results buffer. RA and RB
                // are 32-bit registers 4 bytes apart (0x10, 0x14); the 16-bit
                // read takes the low half, which holds the result.
                let total_bytes = num_ch as i32 * 2; // 16-bit per result
                unsafe {
                    dma_ch.configure(&crate::dma::TransferConfig {
                        source_addr: Self::result_dma_addr(),
                        dest_addr: results.as_mut_ptr() as u32,
                        source_size: crate::dma::TransferSize::Bits16,
                        dest_size: crate::dma::TransferSize::Bits16,
                        source_offset: 4,     // RA, then RB
                        dest_offset: 2,       // Advance 2 bytes per result
                        minor_loop_bytes: 2,  // 1 result per DMA activation
                        major_loop_count: num_ch as u16,
                        source_last_adjust: -(num_ch as i32 * 4), // Back to RA
                        dest_last_adjust: -total_bytes, // Reset buffer pointer
                        dest_modulo: 0,
                        // Keep the request on: the scan runs until stopped.
                        auto_disable: false,
                    });
                }

                dma_ch.set_source($dma_source);
                dma_ch.enable_request();

                // 5. Start the PDB (enabled above, before LDOK).
                pdb.software_trigger();

                ContinuousScan {
                    dma_ch,
                    pdb,
                    results: results.as_ptr(),
                    num_channels: num_ch,
                }
            }

            /// Start a PDB-triggered continuous multi-channel ADC scan (3+ channels).
            ///
            /// Uses DMA minor loop channel linking to cycle the ADC input mux:
            ///
            /// 1. PDB fires pre-trigger 0 continuously at the configured rate.
            /// 2. ADC converts the channel currently selected in SC1A.
            /// 3. ADC completion fires a DMA request.
            /// 4. DMA-A reads the result register (RA) into `results[i]`.
            /// 5. DMA-A's channel link triggers DMA-B (minor-loop link, plus
            ///    the major-loop link for the last result of each scan).
            /// 6. DMA-B writes the next channel number from `mux_buf[i]` into SC1A.
            /// 7. The cycle repeats continuously.
            ///
            /// This function fills `mux_buf` with SC1A register values rotated
            /// by 1 position: `[ch[1], ch[2], ..., ch[N-1], ch[0]]`. Before
            /// starting, `ch[0]` is written to SC1A. After each result read,
            /// DMA-B queues the next channel, so `results[i]` always holds
            /// `channels[i]`.
            ///
            /// # Arguments
            ///
            /// * `config` — Scan configuration (channels, timing). Must have 3+
            ///   channels.
            /// * `results` — Buffer for conversion results (one u16 per channel).
            /// * `mux_buf` — Scratch buffer for DMA mux writes (one u32 per channel).
            ///   Filled automatically from `config.channels`.
            /// * `dma_a` — DMA channel for result reads (DMAMUX → ADCx).
            /// * `dma_b` — DMA channel for mux writes (link-triggered only).
            /// * `pdb` — PDB driver.
            ///
            /// # Panics
            ///
            /// Panics if `config.channels.len() < 3`, or if `results` or `mux_buf`
            /// are too small.
            pub fn start_multi_channel_scan<'a, const DMA_A: u8, const DMA_B: u8>(
                &'a mut self,
                config: &ScanConfig,
                results: &'a mut [u16],
                mux_buf: &'a mut [u32],
                dma_a: &'a mut crate::dma::DmaChannel<DMA_A>,
                dma_b: &'a mut crate::dma::DmaChannel<DMA_B>,
                pdb: &'a mut crate::pdb::Pdb,
            ) -> MultiChannelScan<'a, DMA_A, DMA_B> {
                let num_ch = config.channels.len();
                assert!(num_ch >= 3);
                assert!(results.len() >= num_ch);
                assert!(mux_buf.len() >= num_ch);

                let adc = Self::regs();

                // 1. Fill mux_buf with SC1A values, rotated by 1 position.
                //    After reading result[i], DMA-B writes mux_buf[i] = channels[(i+1) % N]
                //    into SC1A, so the NEXT conversion uses the correct channel.
                for i in 0..num_ch {
                    let next_ch = config.channels[(i + 1) % num_ch];
                    // SC1A format: bits[4:0]=ADCH, bit 5=DIFF (0), bit 6=AIEN (0)
                    mux_buf[i] = (next_ch & 0x1F) as u32;
                }

                // 2. Enable hardware trigger mode and DMA on the ADC.
                adc.sc2().modify(|_, w| w.adtrg()._1().dmaen()._1());
                // Disable continuous mode — PDB triggers each conversion.
                // Keep AVGE/AVGS from set_averaging(); clear ADCO and CAL.
                // CALF (w1c) is written 0, which has no effect.
                let avg = adc.sc3().read().bits() & 0b0111;
                // SAFETY: only AVGE (bit 2) and AVGS (bits 1:0) can be set.
                adc.sc3().write(|w| unsafe { w.bits(avg) });

                // 3. Write the first channel into SC1A to prime the pipeline.
                // SAFETY: adch is a 5-bit field; masked to 0x1F.
                adc.sc1(0).write(|w| unsafe {
                    w.adch().bits(config.channels[0] & 0x1F)
                });

                // 4. Configure PDB: single pre-trigger 0, continuous mode.
                pdb.configure(
                    crate::pdb::TriggerSource::Software,
                    config.prescaler,
                    config.multiplier,
                    config.modulus,
                );
                pdb.set_continuous(true);
                // A sequence error left from an earlier scan (a trigger that
                // came while a conversion ran) blocks the pre-trigger until
                // ERR is cleared; a disable does not clear it.
                pdb.clear_errors($pdb_channel);

                // Pre-trigger 0: delay=0, triggers SC1A
                pdb.set_pretrigger_delay($pdb_channel, 0, 0);
                pdb.enable_pretrigger($pdb_channel, 0);
                // Explicitly disable pre-trigger 1 (only using pre-trigger 0)
                pdb.disable_pretrigger($pdb_channel, 1);
                pdb.disable_back_to_back($pdb_channel, 1);

                // LDOK moves MOD and CHnDLY0 across only while PDBEN is set
                // (K20 RM ch35, SC[LDOK]), and configure() wrote PDBEN = 0.
                // The counter does not start before the software trigger.
                pdb.enable();
                pdb.load_ok();

                // 5. Configure DMA-A: ADC RA → results buffer (16-bit).
                //    Each result must start DMA-B. The minor-loop link does
                //    not fire on the minor loop that ends the major loop (K20
                //    RM ch21, CITER[ELINK]: "suppressed in favor of the
                //    MAJORELINK channel linking"), so link DMA-B on both. With
                //    the minor link only, DMA-B ran N-1 times per N results
                //    and the channel-to-slot map moved one step every scan.
                let n = num_ch as u16;
                unsafe {
                    dma_a.configure_linked(
                        &crate::dma::TransferConfig {
                            source_addr: Self::result_dma_addr(),
                            dest_addr: results.as_mut_ptr() as u32,
                            source_size: crate::dma::TransferSize::Bits16,
                            dest_size: crate::dma::TransferSize::Bits16,
                            source_offset: 0,       // Fixed ADC RA address
                            dest_offset: 2,         // Advance 2 bytes per result
                            minor_loop_bytes: 2,    // 1 x u16 per DMA activation
                            major_loop_count: n,
                            source_last_adjust: 0,
                            dest_last_adjust: -(n as i32 * 2), // Wrap destination
                            dest_modulo: 0,
                            auto_disable: false,    // Continuous — never stop
                        },
                        crate::dma::ChannelLink::Both {
                            minor_channel: DMA_B,
                            major_channel: DMA_B,
                        },
                    );
                }

                dma_a.set_source($dma_source);

                // 6. Configure DMA-B: mux_buf → SC1A (32-bit).
                //    Triggered only by DMA-A's minor loop link (no DMAMUX source).
                unsafe {
                    dma_b.configure(&crate::dma::TransferConfig {
                        source_addr: mux_buf.as_ptr() as u32,
                        dest_addr: Self::sc1a_dma_addr(),
                        source_size: crate::dma::TransferSize::Bits32,
                        dest_size: crate::dma::TransferSize::Bits32,
                        source_offset: 4,       // Advance 4 bytes per mux entry
                        dest_offset: 0,         // Fixed SC1A address
                        minor_loop_bytes: 4,    // 1 x u32 per DMA activation
                        major_loop_count: n,
                        source_last_adjust: -(n as i32 * 4), // Wrap source
                        dest_last_adjust: 0,
                        dest_modulo: 0,
                        auto_disable: false,    // Continuous — never stop
                    });
                }

                // DMA-B has no DMAMUX source — it is purely link-triggered.
                // Disable any previous DMAMUX routing on this channel.
                dma_b.disable_source();

                // Enable hardware requests on both channels.
                dma_a.enable_request();
                dma_b.enable_request();

                // 7. Start the PDB (enabled above, before LDOK).
                pdb.software_trigger();

                MultiChannelScan {
                    dma_a,
                    dma_b,
                    pdb,
                    results: results.as_ptr(),
                    num_channels: num_ch,
                }
            }
        }
    };
}

adc_scan_impl!(pac::Adc0, Adc0, crate::dma::DmaSource::ADC0, 0);
#[cfg(feature = "mk20d7")]
adc_scan_impl!(pac::Adc1, Adc1, crate::dma::DmaSource::ADC1, 1);

// ----- Async single-shot conversions -----

#[cfg(feature = "async")]
mod async_adc {
    use super::*;
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicBool, AtomicU16, Ordering};
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static ADC0_WAKER: AtomicWaker = AtomicWaker::new();
    static ADC0_DONE: AtomicBool = AtomicBool::new(false);
    static ADC0_RESULT: AtomicU16 = AtomicU16::new(0);

    /// Interrupt handler helper for `pac::Interrupt::ADC0`.
    ///
    /// Reads `RA` (clearing `COCO`), stores the conversion result, disables
    /// further conversions on `SC1A`, and wakes any awaiting task.
    pub fn on_adc0_interrupt() {
        let adc = unsafe { &*pac::Adc0::PTR };
        if adc.sc1(0).read().coco().is_1() {
            let val = adc.r(0).read().d().bits();
            adc.sc1(0).write(|w| w.adch()._11111());
            ADC0_RESULT.store(val, Ordering::Release);
            ADC0_DONE.store(true, Ordering::Release);
            ADC0_WAKER.wake();
        }
    }

    #[cfg(feature = "mk20d7")]
    static ADC1_WAKER: AtomicWaker = AtomicWaker::new();
    #[cfg(feature = "mk20d7")]
    static ADC1_DONE: AtomicBool = AtomicBool::new(false);
    #[cfg(feature = "mk20d7")]
    static ADC1_RESULT: AtomicU16 = AtomicU16::new(0);

    /// Interrupt handler helper for `pac::Interrupt::ADC1` (`mk20d7` only).
    #[cfg(feature = "mk20d7")]
    pub fn on_adc1_interrupt() {
        let adc = unsafe { &*pac::Adc1::PTR };
        if adc.sc1(0).read().coco().is_1() {
            let val = adc.r(0).read().d().bits();
            adc.sc1(0).write(|w| w.adch()._11111());
            ADC1_RESULT.store(val, Ordering::Release);
            ADC1_DONE.store(true, Ordering::Release);
            ADC1_WAKER.wake();
        }
    }

    macro_rules! adc_async_impl {
        ($Instance:ty, $waker:ident, $done:ident, $result:ident) => {
            impl Adc<$Instance> {
                /// Perform an interrupt-driven async single-ended ADC conversion.
                ///
                /// Requires the corresponding `ADC0`/`ADC1` NVIC interrupt to be
                /// unmasked and wired to [`on_adc0_interrupt`] / `on_adc1_interrupt`.
                pub async fn read_async(&mut self, channel: u8) -> u16 {
                    $done.store(false, Ordering::Release);
                    self.start_conversion(channel, false, true);
                    poll_fn(|cx| {
                        $waker.register(cx.waker());
                        if $done.swap(false, Ordering::AcqRel) {
                            Poll::Ready($result.load(Ordering::Acquire))
                        } else {
                            Poll::Pending
                        }
                    })
                    .await
                }

                /// Perform an interrupt-driven async differential ADC conversion.
                ///
                /// Requires the corresponding `ADC0`/`ADC1` NVIC interrupt to be
                /// unmasked and wired to [`on_adc0_interrupt`] / `on_adc1_interrupt`.
                pub async fn read_differential_async(&mut self, channel: u8) -> i16 {
                    $done.store(false, Ordering::Release);
                    self.start_conversion(channel, true, true);
                    poll_fn(|cx| {
                        $waker.register(cx.waker());
                        if $done.swap(false, Ordering::AcqRel) {
                            Poll::Ready($result.load(Ordering::Acquire) as i16)
                        } else {
                            Poll::Pending
                        }
                    })
                    .await
                }
            }
        };
    }

    adc_async_impl!(Adc0, ADC0_WAKER, ADC0_DONE, ADC0_RESULT);
    #[cfg(feature = "mk20d7")]
    adc_async_impl!(Adc1, ADC1_WAKER, ADC1_DONE, ADC1_RESULT);
}

#[cfg(feature = "async")]
pub use async_adc::on_adc0_interrupt;
#[cfg(all(feature = "async", feature = "mk20d7"))]
pub use async_adc::on_adc1_interrupt;
