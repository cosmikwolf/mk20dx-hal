//! Carrier Modulator Transmitter (`CMT`) driver.
//!
//! Generates infrared (IR), FSK, and baseband pulse-modulated waveforms on the
//! `CMT_IRO` output pin (`PTD7` ALT2 on MK20DX128/256) with hardware mark/space
//! timers, end-of-cycle interrupts, and DMA streaming support.
//!
//! Reference: K20P64M50SF0RM Chapter 38 (CMT).

use crate::pac;

/// CMT modulation operating mode (`MSC[BASE, FSK]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CmtMode {
    /// Time mode: carrier modulated by mark/space timing (`BASE = 0, FSK = 0`).
    Time,
    /// Baseband mode: carrier generator bypassed; output is raw mark/space envelope (`BASE = 1`).
    Baseband,
    /// Frequency-Shift Keying mode: alternates between primary (`CGH1/CGL1`) and
    /// secondary (`CGH2/CGL2`) carrier generators (`BASE = 0, FSK = 1`).
    Fsk,
}

/// Secondary prescaler divider (`MSC[CMTDIV]`), dividing the ~8 MHz intermediate frequency (`IF`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum CmtDiv {
    Div1 = 0,
    Div2 = 1,
    Div4 = 2,
    Div8 = 3,
}

/// Configuration for the Carrier Modulator Transmitter (`CMT`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CmtConfig {
    /// Primary prescaler divider (`1..=16`, stored as `PPSDIV = primary_prescaler - 1`).
    /// Should divide `bus_clk` to roughly 8 MHz intermediate frequency (`IF`).
    pub primary_prescaler: u8,
    /// Secondary prescaler (`IF / 1, 2, 4, or 8`).
    pub secondary_div: CmtDiv,
    /// Modulation mode (`Time`, `Baseband`, or `Fsk`).
    pub mode: CmtMode,
    /// Enable Extended Space mode (`MSC[EXSPC]`).
    pub extended_space: bool,
    /// Drive the `CMT_IRO` output signal (`OC[IROPEN]`).
    pub output_enable: bool,
    /// Output polarity (`OC[CMTPOL]`): `true` = active-high, `false` = active-low.
    pub active_high: bool,
    /// Primary carrier high half-period in `CMT_CLK` ticks (`CGH1`, must be >= 1 in Time/FSK).
    pub carrier_high: u8,
    /// Primary carrier low half-period in `CMT_CLK` ticks (`CGL1`, must be >= 1 in Time/FSK).
    pub carrier_low: u8,
    /// Secondary FSK carrier high half-period (`CGH2`).
    pub fsk_high: u8,
    /// Secondary FSK carrier low half-period (`CGL2`).
    pub fsk_low: u8,
}

impl CmtConfig {
    /// Preset for a standard ~38 kHz IR carrier (50% duty) derived from `bus_clk_hz`.
    ///
    /// Scales `PPSDIV` so `IF ≈ 8 MHz`, sets `CMTDIV = Div1`, and sets
    /// `CGH1 = CGL1` for ~38 kHz (`IF / (2 * N)`).
    pub fn ir_38khz(bus_clk_hz: u32) -> Self {
        let pps = ((bus_clk_hz + 4_000_000) / 8_000_000).clamp(1, 16) as u8;
        let if_hz = bus_clk_hz / pps as u32;
        let half = ((if_hz / (2 * 38_000)).clamp(1, 255)) as u8;
        Self {
            primary_prescaler: pps,
            secondary_div: CmtDiv::Div1,
            mode: CmtMode::Time,
            extended_space: false,
            output_enable: true,
            active_high: true,
            carrier_high: half,
            carrier_low: half,
            fsk_high: half,
            fsk_low: half,
        }
    }

    /// Preset for baseband pulse modulation (carrier bypassed) at `IF ≈ 8 MHz / secondary_div`.
    pub fn baseband(bus_clk_hz: u32, secondary_div: CmtDiv) -> Self {
        let pps = ((bus_clk_hz + 4_000_000) / 8_000_000).clamp(1, 16) as u8;
        Self {
            primary_prescaler: pps,
            secondary_div,
            mode: CmtMode::Baseband,
            extended_space: false,
            output_enable: true,
            active_high: true,
            carrier_high: 1,
            carrier_low: 1,
            fsk_high: 1,
            fsk_low: 1,
        }
    }
}

/// Carrier Modulator Transmitter (`CMT`) driver handle.
pub struct Cmt {
    _private: (),
}

/// Extension trait to initialize `CMT` from `pac::Cmt`.
pub trait CmtExt {
    /// Enable the CMT clock gate (`SIM_SCGC4[CMT]`), apply `config` (leaving
    /// the modulator stopped until [`Cmt::start`]), and return a [`Cmt`] handle.
    fn cmt(self, config: CmtConfig, sim: &pac::Sim) -> Cmt;
}

impl CmtExt for pac::Cmt {
    fn cmt(self, config: CmtConfig, sim: &pac::Sim) -> Cmt {
        sim.scgc4().modify(|_, w| w.cmt().enabled());
        let mut cmt = Cmt { _private: () };
        cmt.reconfigure(config);
        cmt
    }
}

impl Cmt {
    fn regs() -> &'static pac::cmt::RegisterBlock {
        // SAFETY: PAC Cmt was consumed by CmtExt::cmt.
        unsafe { &*pac::Cmt::PTR }
    }

    /// Stop the modulator and apply a new [`CmtConfig`].
    pub fn reconfigure(&mut self, config: CmtConfig) {
        let cmt = Self::regs();

        // Stop modulator and disable interrupts/DMA before updating non-buffered fields
        cmt.msc().write(|w| unsafe { w.bits(0) });
        cmt.dma().write(|w| w.dma()._0());

        let ppsdiv = config.primary_prescaler.clamp(1, 16) - 1;
        cmt.pps().write(|w| unsafe { w.ppsdiv().bits(ppsdiv) });

        cmt.cgh1().write(|w| unsafe { w.ph().bits(config.carrier_high) });
        cmt.cgl1().write(|w| unsafe { w.pl().bits(config.carrier_low) });
        cmt.cgh2().write(|w| unsafe { w.sh().bits(config.fsk_high) });
        cmt.cgl2().write(|w| unsafe { w.sl().bits(config.fsk_low) });

        cmt.oc().write(|w| {
            w.iropen()
                .bit(config.output_enable)
                .cmtpol()
                .bit(config.active_high)
                .irol()
                .clear_bit()
        });

        let (base, fsk) = match config.mode {
            CmtMode::Time => (false, false),
            CmtMode::Baseband => (true, false),
            CmtMode::Fsk => (false, true),
        };
        cmt.msc().write(|w| unsafe {
            w.cmtdiv()
                .bits(config.secondary_div as u8)
                .exspc()
                .bit(config.extended_space)
                .base()
                .bit(base)
                .fsk()
                .bit(fsk)
                .eocie()
                ._0()
                .mcgen()
                ._0()
        });
    }

    /// Update the primary carrier half-period counts (`CGH1`, `CGL1`).
    pub fn set_carrier_primary(&mut self, high: u8, low: u8) {
        let cmt = Self::regs();
        cmt.cgh1().write(|w| unsafe { w.ph().bits(high) });
        cmt.cgl1().write(|w| unsafe { w.pl().bits(low) });
    }

    /// Update the secondary FSK carrier half-period counts (`CGH2`, `CGL2`).
    pub fn set_carrier_secondary(&mut self, high: u8, low: u8) {
        let cmt = Self::regs();
        cmt.cgh2().write(|w| unsafe { w.sh().bits(high) });
        cmt.cgl2().write(|w| unsafe { w.sl().bits(low) });
    }

    /// Load the 16-bit mark (`CMD1:CMD2`) and space (`CMD3:CMD4`) period counters.
    ///
    /// In Time and Baseband modes, each count equals `8 / CMT_CLK` seconds
    /// (`1 µs` per count when `IF = 8 MHz` and `CMTDIV = Div1`).
    /// Writing `CMD2`/`CMD4` after reading `MSC` also clears `EOCF` per RM §38.6.6.
    pub fn set_mark_space(&mut self, mark: u16, space: u16) {
        let cmt = Self::regs();
        cmt.cmd1().write(|w| unsafe { w.mb().bits((mark >> 8) as u8) });
        cmt.cmd2().write(|w| unsafe { w.mb().bits(mark as u8) });
        cmt.cmd3().write(|w| unsafe { w.sb().bits((space >> 8) as u8) });
        cmt.cmd4().write(|w| unsafe { w.sb().bits(space as u8) });
    }

    /// Enable the modulator and carrier generator (`MSC[MCGEN] = 1`).
    ///
    /// Note per RM §38.6.6: setting `MCGEN` while idle immediately sets `EOCF`
    /// once the initial cycle loads.
    pub fn start(&mut self) {
        Self::regs().msc().modify(|_, w| w.mcgen()._1());
    }

    /// Disable the modulator and carrier generator (`MSC[MCGEN] = 0`).
    pub fn stop(&mut self) {
        Self::regs().msc().modify(|_, w| w.mcgen()._0());
    }

    /// Returns `true` if the modulator is enabled (`MSC[MCGEN] == 1`).
    pub fn is_running(&self) -> bool {
        Self::regs().msc().read().mcgen().is_1()
    }

    /// Returns `true` if the End-of-Cycle flag is set (`MSC[EOCF] == 1`).
    pub fn end_of_cycle(&self) -> bool {
        Self::regs().msc().read().eocf().is_1()
    }

    /// Clear `MSC[EOCF]` by reading `MSC` followed by reading `CMD2` (RM §38.6.6).
    pub fn clear_end_of_cycle(&mut self) {
        let cmt = Self::regs();
        let _ = cmt.msc().read().bits();
        let _ = cmt.cmd2().read().bits();
    }

    /// Enable or disable the `CMT_IRO` output pin (`OC[IROPEN]`).
    pub fn set_output_enabled(&mut self, enabled: bool) {
        Self::regs().oc().modify(|_, w| w.iropen().bit(enabled));
    }

    /// Set the `CMT_IRO` latch level (`OC[IROL]`) when `MCGEN = 0` and `IROPEN = 1`.
    pub fn set_output_latch(&mut self, high: bool) {
        Self::regs().oc().modify(|_, w| w.irol().bit(high));
    }

    /// Enable or disable the End-of-Cycle interrupt (`MSC[EOCIE]`).
    pub fn set_interrupt_enabled(&mut self, enabled: bool) {
        Self::regs().msc().modify(|_, w| w.eocie().bit(enabled));
    }

    /// Enable or disable CMT DMA requests on End-of-Cycle (`DMA[DMA]`, DMAMUX slot 47).
    pub fn set_dma_enabled(&mut self, enabled: bool) {
        Self::regs().dma().write(|w| w.dma().bit(enabled));
    }

    /// Return the base address of `CMD1` (`0x4006_2006`) for 4-byte DMA writes
    /// to `CMD1..CMD4` (mark high/low, space high/low).
    pub fn cmd_dma_addr() -> u32 {
        pac::Cmt::PTR as u32 + 0x06
    }

    /// Transmit a sequence of `(mark, space)` modulation cycles, blocking until
    /// all cycles finish and then stopping the modulator.
    pub fn transmit_cycles_blocking(&mut self, cycles: &[(u16, u16)]) {
        if cycles.is_empty() {
            return;
        }
        self.stop();
        self.set_mark_space(cycles[0].0, cycles[0].1);
        self.start();

        // Wait for initial load EOCF and clear it
        while !self.end_of_cycle() {}
        for &(mark, space) in &cycles[1..] {
            // Writing CMD1..CMD4 after reading MSC clears EOCF and buffers next cycle
            self.set_mark_space(mark, space);
            while !self.end_of_cycle() {}
        }
        // Clear final EOCF, wait for last loaded cycle to complete, then stop
        self.clear_end_of_cycle();
        while !self.end_of_cycle() {}
        self.stop();
        self.clear_end_of_cycle();
    }

    /// Release the CMT peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Cmt {
        pac::Cmt::steal()
    }
}

#[cfg(feature = "async")]
mod async_cmt {
    use super::*;
    use core::future::poll_fn;
    use core::sync::atomic::{AtomicBool, Ordering};
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static CMT_WAKER: AtomicWaker = AtomicWaker::new();
    static CMT_EOC: AtomicBool = AtomicBool::new(false);

    /// Interrupt handler helper for `pac::Interrupt::CMT`.
    ///
    /// Clears `MSC[EOCF]` (read `MSC`, read `CMD2`), disables `MSC[EOCIE]`,
    /// and wakes any awaiting task.
    pub fn on_cmt_interrupt() {
        let cmt = unsafe { &*pac::Cmt::PTR };
        if cmt.msc().read().eocf().is_1() {
            let _ = cmt.cmd2().read().bits();
            cmt.msc().modify(|_, w| w.eocie()._0());
            CMT_EOC.store(true, Ordering::Release);
            CMT_WAKER.wake();
        }
    }

    impl Cmt {
        /// Asynchronously wait for the next End-of-Cycle event (`MSC[EOCF]`).
        ///
        /// Requires `pac::Interrupt::CMT` unmasked in NVIC and wired to
        /// [`on_cmt_interrupt`].
        pub async fn wait_end_of_cycle(&mut self) {
            CMT_EOC.store(false, Ordering::Release);
            self.set_interrupt_enabled(true);
            poll_fn(|cx| {
                CMT_WAKER.register(cx.waker());
                if CMT_EOC.swap(false, Ordering::AcqRel) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await
        }

        /// Asynchronously transmit a sequence of `(mark, space)` modulation cycles,
        /// yielding on each `CMT` End-of-Cycle interrupt.
        pub async fn transmit_cycles_async(&mut self, cycles: &[(u16, u16)]) {
            if cycles.is_empty() {
                return;
            }
            self.stop();
            self.set_mark_space(cycles[0].0, cycles[0].1);
            self.start();

            self.wait_end_of_cycle().await;
            for &(mark, space) in &cycles[1..] {
                self.set_mark_space(mark, space);
                self.wait_end_of_cycle().await;
            }
            self.wait_end_of_cycle().await;
            self.stop();
            self.clear_end_of_cycle();
        }
    }
}

#[cfg(feature = "async")]
pub use async_cmt::on_cmt_interrupt;
