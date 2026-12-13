//! Synchronous Audio Interface (`I2S0` / SAI) driver.
//!
//! Provides independent `I2sTx`, `I2sRx`, and `I2sMclk` handles via
//! [`I2sExt::split`], supporting standard I2S, Left-Justified, and TDM audio
//! framing (8–32 bit words, 1–16 words/frame, 2 data channels with 4-word
//! FIFOs), fractional MCLK generation (`MCR`/`MDR`), blocking/non-blocking I/O,
//! DMA request hooks (DMAMUX slots 14 & 15), and `#[cfg(feature = "async")]`
//! interrupt-driven TX/RX transfers.
//!
//! Reference: K20P64M50SF0RM Chapter 46 (I2S / SAI).

use crate::pac;

/// MCLK fractional divider input clock source (`MCR[MICS]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum MclkSource {
    /// System/core clock (`0b00`).
    SystemClock = 0,
    /// `OSC0ERCLK` external oscillator (`0b01`).
    OscErClk = 1,
    /// `MCGPLLCLK` / `MCGFLLCLK` (`0b11`).
    PllFllClock = 3,
}

/// SAI bit clock source (`TCR2/RCR2[MSEL]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum BitClockSource {
    /// Bus clock (`0b00`).
    BusClock = 0,
    /// Master clock 1 (`MCLK` generator output, `0b01`).
    Mclk1 = 1,
    /// Master clock 2 (`0b10`).
    Mclk2 = 2,
    /// Master clock 3 (`0b11`).
    Mclk3 = 3,
}

/// Synchronization mode (`TCR2/RCR2[SYNC]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum SyncMode {
    /// Asynchronous independent clock/frame-sync (`0b00`).
    Async = 0,
    /// Synchronous with the other SAI half (TX sync to RX, or RX sync to TX, `0b01`).
    SyncWithOther = 1,
    /// Synchronous with another SAI transmitter (`0b10`).
    SyncWithExtTx = 2,
    /// Synchronous with another SAI receiver (`0b11`).
    SyncWithExtRx = 3,
}

/// Audio serial framing preset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum I2sFormat {
    /// Standard Philips I2S: 1-bit early frame sync (`FSE=1`), active-low (`FSP=1`),
    /// sync width = word width, MSB-first (`MF=1`), data clocked out on falling BCLK (`BCP=1`).
    I2s,
    /// Left-Justified: frame sync coincident with MSB (`FSE=0`), active-high (`FSP=0`),
    /// sync width = word width, MSB-first (`MF=1`).
    LeftJustified,
    /// DSP / TDM pulse: 1-bit wide frame sync (`SYWD=0`), active-high (`FSP=0`),
    /// early sync (`FSE=1`), MSB-first (`MF=1`).
    DspTdm,
}

/// Configuration for either `I2sTx` or `I2sRx`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SaiConfig {
    /// Framing format (`I2s`, `LeftJustified`, `DspTdm`).
    pub format: I2sFormat,
    /// Bits per word (`8..=32`, clamped).
    pub word_bits: u8,
    /// Words per frame (`1..=16`, clamped; `2` for stereo I2S).
    pub frame_size: u8,
    /// Bit clock source (`TCR2/RCR2[MSEL]`).
    pub bit_clock_source: BitClockSource,
    /// Bit clock divider (`TCR2/RCR2[DIV]`); divides source by `(bit_clock_div + 1) * 2`.
    pub bit_clock_div: u8,
    /// `true` = master (generates BCLK & frame sync), `false` = slave.
    pub master: bool,
    /// Synchronous vs asynchronous clocking (`TCR2/RCR2[SYNC]`).
    pub sync_mode: SyncMode,
    /// FIFO watermark (`0..=3`, clamped; FIFO depth is 4 words on MK20).
    pub watermark: u8,
    /// Active data channel bitmask (`0b01` = ch0, `0b10` = ch1, `0b11` = both).
    pub channel_mask: u8,
    /// Continue running when CPU is halted in Debug mode (`DBGE`).
    pub debug_enable: bool,
}

impl Default for SaiConfig {
    fn default() -> Self {
        Self {
            format: I2sFormat::I2s,
            word_bits: 16,
            frame_size: 2,
            bit_clock_source: BitClockSource::Mclk1,
            bit_clock_div: 3, // MCLK / 8
            master: true,
            sync_mode: SyncMode::Async,
            watermark: 2,
            channel_mask: 0b01,
            debug_enable: true,
        }
    }
}

/// Split parts returned by [`I2sExt::split`].
pub struct I2sParts {
    /// SAI transmitter half (`I2S0_Tx`).
    pub tx: I2sTx,
    /// SAI receiver half (`I2S0_Rx`).
    pub rx: I2sRx,
    /// SAI master clock fractional divider (`MCR`/`MDR`).
    pub mclk: I2sMclk,
}

/// SAI Master Clock (`MCLK`) generator handle.
pub struct I2sMclk {
    _private: (),
}

/// SAI Transmitter (`I2S0_Tx`) handle.
pub struct I2sTx {
    _private: (),
}

/// SAI Receiver (`I2S0_Rx`) handle.
pub struct I2sRx {
    _private: (),
}

/// Extension trait to initialize `I2S0` (SAI) from `pac::I2s0`.
pub trait I2sExt {
    /// Enable the I2S clock gate (`SIM_SCGC6[I2S]`) and split into TX, RX, and MCLK handles.
    fn split(self, sim: &pac::Sim) -> I2sParts;
}

impl I2sExt for pac::I2s0 {
    fn split(self, sim: &pac::Sim) -> I2sParts {
        sim.scgc6().modify(|_, w| w.i2s().enabled());
        I2sParts {
            tx: I2sTx { _private: () },
            rx: I2sRx { _private: () },
            mclk: I2sMclk { _private: () },
        }
    }
}

fn regs() -> &'static pac::i2s0::RegisterBlock {
    // SAFETY: PAC I2s0 was consumed by I2sExt::split; each sub-handle accesses its
    // disjoint register group (TX 0x00..0x60, RX 0x80..0xE0, MCLK 0x100..0x104).
    unsafe { &*pac::I2s0::PTR }
}

/// Mask of w1c status flags + write-only FIFO reset bit in TCSR/RCSR:
/// FEF (18), SEF (19), WSF (20), FR (25).
const CSR_VOLATILE_MASK: u32 = (1 << 18) | (1 << 19) | (1 << 20) | (1 << 25);

impl I2sMclk {
    /// Configure the fractional MCLK divider:
    /// `MCLK = input_clk * (fract + 1) / (divide + 1)`.
    ///
    /// - `fract`: 8-bit numerator minus 1 (`0..=255`; must satisfy `fract <= divide`).
    /// - `divide`: 12-bit denominator minus 1 (`0..=4095`).
    /// - `output_enable`: `true` enables MCLK divider and drives `I2S0_MCLK` pin (`MCR[MOE]`).
    pub fn configure(
        &mut self,
        source: MclkSource,
        fract: u8,
        divide: u16,
        output_enable: bool,
    ) {
        let i2s = regs();
        // Disable MOE before changing MICS input clock source (RM §46.3.21)
        i2s.mcr().write(|w| unsafe {
            w.moe()._0().mics().bits(source as u8)
        });
        i2s.mdr().write(|w| unsafe {
            w.fract()
                .bits(fract)
                .divide()
                .bits(divide.min(0x0FFF))
        });
        if output_enable {
            i2s.mcr().modify(|_, w| w.moe()._1());
            // DUF clears once the enabled MCLK divider latches the new MDR ratio.
            while self.is_updating() {}
        }
    }

    /// Returns `true` while the MCLK fractional divider is updating (`MCR[DUF]`).
    pub fn is_updating(&self) -> bool {
        regs().mcr().read().duf().is_1()
    }

    /// Disable the MCLK divider output (`MCR[MOE] = 0`).
    pub fn disable(&mut self) {
        regs().mcr().modify(|_, w| w.moe()._0());
    }
}

impl I2sTx {
    fn update_tcsr(&mut self, f: impl FnOnce(u32) -> u32) {
        let cur = regs().tcsr().read().bits() & !CSR_VOLATILE_MASK;
        regs().tcsr().write(|w| unsafe { w.bits(f(cur)) });
    }

    /// Perform a transmitter software reset (`TCSR[SR]`) and FIFO reset (`TCSR[FR]`).
    pub fn software_reset(&mut self) {
        let i2s = regs();
        i2s.tcsr()
            .write(|w| w.sr()._1().fr()._1().fef()._1().sef()._1().wsf()._1());
        i2s.tcsr().write(|w| w.sr()._0());
    }

    /// Reset TX FIFO pointers (`TCSR[FR] = 1`; call while disabled or recovering from error).
    pub fn reset_fifo(&mut self) {
        self.update_tcsr(|v| v | (1 << 25));
    }

    /// Configure the SAI transmitter according to `config` (leaves transmitter disabled
    /// until [`enable`](I2sTx::enable) is called).
    pub fn configure(&mut self, config: SaiConfig) {
        let i2s = regs();
        self.software_reset();

        let word_bits = config.word_bits.clamp(8, 32);
        let frame_size = config.frame_size.clamp(1, 16);
        let wm = config.watermark.min(3);

        let (fse, fsp, sywd, bcp) = match config.format {
            I2sFormat::I2s => (true, true, word_bits - 1, true),
            I2sFormat::LeftJustified => (false, false, word_bits - 1, true),
            I2sFormat::DspTdm => (true, false, 0, true),
        };

        // TCR1: FIFO watermark
        i2s.tcr1().write(|w| unsafe { w.tfw().bits(wm) });

        // TCR2: sync, bit clock polarity, clock source, master/slave, divider
        i2s.tcr2().write(|w| unsafe {
            w.sync()
                .bits(config.sync_mode as u8)
                .bcp()
                .bit(bcp)
                .msel()
                .bits(config.bit_clock_source as u8)
                .bcd()
                .bit(config.master)
                .div()
                .bits(config.bit_clock_div)
        });

        // TCR3: enable active data channel(s)
        i2s.tcr3()
            .write(|w| unsafe { w.tce().bits(config.channel_mask & 0x03).wdfl().bits(0) });

        // TCR4: frame size, sync width, MSB-first, early sync, polarity, master sync
        i2s.tcr4().write(|w| unsafe {
            w.frsz()
                .bits(frame_size - 1)
                .sywd()
                .bits(sywd)
                .mf()
                ._1() // MSB first
                .fse()
                .bit(fse)
                .fsp()
                .bit(fsp)
                .fsd()
                .bit(config.master)
        });

        // TCR5: word widths & first bit shifted (MSB = word_bits - 1)
        i2s.tcr5().write(|w| unsafe {
            w.wnw()
                .bits(word_bits - 1)
                .w0w()
                .bits(word_bits - 1)
                .fbt()
                .bits(word_bits - 1)
        });

        // Unmask all words in frame by default
        i2s.tmr().write(|w| unsafe { w.bits(0) });

        // Set DBGE, keep TE=0 until enable()
        i2s.tcsr()
            .write(|w| w.dbge().bit(config.debug_enable).bce().bit(config.master));
    }

    /// Enable the transmitter (`TCSR[TE] = 1`).
    pub fn enable(&mut self) {
        self.update_tcsr(|v| v | (1 << 31));
    }

    /// Disable the transmitter (`TCSR[TE] = 0`).
    pub fn disable(&mut self) {
        self.update_tcsr(|v| v & !(1 << 31));
    }

    /// Returns `true` if the transmitter is enabled (`TCSR[TE]`).
    pub fn is_enabled(&self) -> bool {
        regs().tcsr().read().te().is_1()
    }

    /// Set the transmit word mask (`TMR`; bit `n = 1` tristates word `n` in the frame).
    pub fn set_word_mask(&mut self, mask: u32) {
        regs().tmr().write(|w| unsafe { w.bits(mask & 0xFFFF) });
    }

    /// Returns `true` if the TX FIFO is at or below watermark (`TCSR[FRF]`).
    pub fn fifo_request(&self) -> bool {
        regs().tcsr().read().frf().is_1()
    }

    /// Returns `true` if the TX FIFO is empty (`TCSR[FWF]`).
    pub fn fifo_warning(&self) -> bool {
        regs().tcsr().read().fwf().is_1()
    }

    /// Returns `true` if a TX FIFO underrun occurred (`TCSR[FEF]`).
    pub fn fifo_error(&self) -> bool {
        regs().tcsr().read().fef().is_1()
    }

    /// Returns `true` if a frame word start occurred (`TCSR[WSF]`).
    pub fn word_start(&self) -> bool {
        regs().tcsr().read().wsf().is_1()
    }

    /// Clear latched w1c status flags (`FEF`, `SEF`, `WSF`).
    pub fn clear_flags(&mut self) {
        self.update_tcsr(|v| v | (1 << 18) | (1 << 19) | (1 << 20));
    }

    /// Read `(read_ptr, write_ptr)` from `TFR[ch]` (`ch` in `0..=1`).
    pub fn fifo_pointers(&self, ch: u8) -> (u8, u8) {
        assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
        let r = regs().tfr(ch as usize).read();
        (r.rfp().bits(), r.wfp().bits())
    }

    /// Write a single word to `TDR[ch]` if space is available (`FRF` or `FWF`),
    /// returning `Err(nb::Error::WouldBlock)` if the FIFO is full.
    pub fn try_write(&mut self, ch: u8, word: u32) -> nb::Result<(), core::convert::Infallible> {
        assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
        let (rfp, wfp) = self.fifo_pointers(ch);
        // 4-word FIFO: full when (wfp ^ rfp) == 0b0100 (or bit 2 differs and bits 1:0 equal)
        if (wfp ^ rfp) == 0x04 {
            return Err(nb::Error::WouldBlock);
        }
        regs()
            .tdr(ch as usize)
            .write(|w| unsafe { w.tdr().bits(word) });
        Ok(())
    }

    /// Write a slice of words to `TDR[ch]`, blocking until every word is queued.
    pub fn write_blocking(&mut self, ch: u8, words: &[u32]) {
        for &word in words {
            while self.try_write(ch, word).is_err() {}
        }
    }

    /// Enable or disable TX FIFO Request DMA (`TCSR[FRDE]`, DMAMUX slot 15).
    pub fn set_dma_enabled(&mut self, enabled: bool) {
        self.update_tcsr(|v| if enabled { v | 1 } else { v & !1 });
    }

    /// Return the `TDR[ch]` register address for DMA destination configuration.
    pub fn tdr_dma_addr(ch: u8) -> u32 {
        assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
        pac::I2s0::PTR as u32 + 0x20 + (ch as u32) * 4
    }

    /// Return the DMAMUX request source for `I2S0_TX` (slot 15).
    pub fn dma_source() -> crate::dma::DmaSource {
        crate::dma::DmaSource::I2S0_TX
    }

    /// Stream 32-bit audio words from `words` into `TDR[ch]` via eDMA (slot 15).
    ///
    /// Clears any stale FIFO error flags and arms `TCSR[FRDE]`. May be called
    /// before [`enable`](Self::enable) so eDMA pre-fills the TX FIFO before
    /// bit clocks begin (preventing initial `TCSR[FEF]` underrun).
    /// Call `.wait()` (or `.wait_async().await`), then `set_dma_enabled(false)`.
    pub fn write_dma<'a, const DMA_CH: u8>(
        &mut self,
        ch: u8,
        words: &'a [u32],
        dma_ch: &'a mut crate::dma::DmaChannel<DMA_CH>,
    ) -> crate::dma::DmaTransfer<'a, DMA_CH> {
        self.clear_flags();
        unsafe {
            dma_ch.configure_peripheral_write(
                words.as_ptr() as *const u8,
                Self::tdr_dma_addr(ch),
                crate::dma::TransferSize::Bits32,
                words.len() as u16,
            );
        }
        dma_ch.set_source(Self::dma_source());
        dma_ch.clear_done();
        dma_ch.clear_error();
        dma_ch.enable_request();
        self.set_dma_enabled(true);
        crate::dma::DmaTransfer { channel: dma_ch }
    }
}

impl I2sRx {
    fn update_rcsr(&mut self, f: impl FnOnce(u32) -> u32) {
        let cur = regs().rcsr().read().bits() & !CSR_VOLATILE_MASK;
        regs().rcsr().write(|w| unsafe { w.bits(f(cur)) });
    }

    /// Perform a receiver software reset (`RCSR[SR]`) and FIFO reset (`RCSR[FR]`).
    pub fn software_reset(&mut self) {
        let i2s = regs();
        i2s.rcsr()
            .write(|w| w.sr()._1().fr()._1().fef()._1().sef()._1().wsf()._1());
        i2s.rcsr().write(|w| w.sr()._0());
    }

    /// Reset RX FIFO pointers (`RCSR[FR] = 1`).
    pub fn reset_fifo(&mut self) {
        self.update_rcsr(|v| v | (1 << 25));
    }

    /// Configure the SAI receiver according to `config` (leaves receiver disabled
    /// until [`enable`](I2sRx::enable) is called).
    pub fn configure(&mut self, config: SaiConfig) {
        let i2s = regs();
        self.software_reset();

        let word_bits = config.word_bits.clamp(8, 32);
        let frame_size = config.frame_size.clamp(1, 16);
        let wm = config.watermark.min(3);

        let (fse, fsp, sywd, bcp) = match config.format {
            I2sFormat::I2s => (true, true, word_bits - 1, true),
            I2sFormat::LeftJustified => (false, false, word_bits - 1, true),
            I2sFormat::DspTdm => (true, false, 0, true),
        };

        i2s.rcr1().write(|w| unsafe { w.rfw().bits(wm) });

        i2s.rcr2().write(|w| unsafe {
            w.sync()
                .bits(config.sync_mode as u8)
                .bcp()
                .bit(bcp)
                .msel()
                .bits(config.bit_clock_source as u8)
                .bcd()
                .bit(config.master)
                .div()
                .bits(config.bit_clock_div)
        });

        i2s.rcr3()
            .write(|w| unsafe { w.rce().bits(config.channel_mask & 0x03).wdfl().bits(0) });

        i2s.rcr4().write(|w| unsafe {
            w.frsz()
                .bits(frame_size - 1)
                .sywd()
                .bits(sywd)
                .mf()
                ._1()
                .fse()
                .bit(fse)
                .fsp()
                .bit(fsp)
                .fsd()
                .bit(config.master)
        });

        i2s.rcr5().write(|w| unsafe {
            w.wnw()
                .bits(word_bits - 1)
                .w0w()
                .bits(word_bits - 1)
                .fbt()
                .bits(word_bits - 1)
        });

        i2s.rmr().write(|w| unsafe { w.bits(0) });

        i2s.rcsr()
            .write(|w| w.dbge().bit(config.debug_enable).bce().bit(config.master));
    }

    /// Enable the receiver (`RCSR[RE] = 1`).
    pub fn enable(&mut self) {
        self.update_rcsr(|v| v | (1 << 31));
    }

    /// Disable the receiver (`RCSR[RE] = 0`).
    pub fn disable(&mut self) {
        self.update_rcsr(|v| v & !(1 << 31));
    }

    /// Returns `true` if the receiver is enabled (`RCSR[RE]`).
    pub fn is_enabled(&self) -> bool {
        regs().rcsr().read().re().is_1()
    }

    /// Set the receive word mask (`RMR`).
    pub fn set_word_mask(&mut self, mask: u32) {
        regs().rmr().write(|w| unsafe { w.bits(mask & 0xFFFF) });
    }

    /// Returns `true` if the RX FIFO exceeds watermark (`RCSR[FRF]`).
    pub fn fifo_request(&self) -> bool {
        regs().rcsr().read().frf().is_1()
    }

    /// Returns `true` if the RX FIFO is full (`RCSR[FWF]`).
    pub fn fifo_warning(&self) -> bool {
        regs().rcsr().read().fwf().is_1()
    }

    /// Returns `true` if an RX FIFO overflow occurred (`RCSR[FEF]`).
    pub fn fifo_error(&self) -> bool {
        regs().rcsr().read().fef().is_1()
    }

    /// Returns `true` if a frame word start occurred (`RCSR[WSF]`).
    pub fn word_start(&self) -> bool {
        regs().rcsr().read().wsf().is_1()
    }

    /// Clear latched w1c status flags (`FEF`, `SEF`, `WSF`).
    pub fn clear_flags(&mut self) {
        self.update_rcsr(|v| v | (1 << 18) | (1 << 19) | (1 << 20));
    }

    /// Read `(read_ptr, write_ptr)` from `RFR[ch]` (`ch` in `0..=1`).
    pub fn fifo_pointers(&self, ch: u8) -> (u8, u8) {
        assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
        let r = regs().rfr(ch as usize).read();
        (r.rfp().bits(), r.wfp().bits())
    }

    /// Read a single word from `RDR[ch]` if available, returning `WouldBlock` if empty.
    pub fn try_read(&mut self, ch: u8) -> nb::Result<u32, core::convert::Infallible> {
        assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
        let (rfp, wfp) = self.fifo_pointers(ch);
        if rfp == wfp {
            return Err(nb::Error::WouldBlock);
        }
        Ok(regs().rdr(ch as usize).read().rdr().bits())
    }

    /// Fill `buf` with words from `RDR[ch]`, blocking until complete.
    pub fn read_blocking(&mut self, ch: u8, buf: &mut [u32]) {
        for slot in buf.iter_mut() {
            loop {
                if let Ok(word) = self.try_read(ch) {
                    *slot = word;
                    break;
                }
            }
        }
    }

    /// Enable or disable RX FIFO Request DMA (`RCSR[FRDE]`, DMAMUX slot 14).
    pub fn set_dma_enabled(&mut self, enabled: bool) {
        self.update_rcsr(|v| if enabled { v | 1 } else { v & !1 });
    }

    /// Return the `RDR[ch]` register address for DMA source configuration.
    pub fn rdr_dma_addr(ch: u8) -> u32 {
        assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
        pac::I2s0::PTR as u32 + 0xA0 + (ch as u32) * 4
    }

    /// Return the DMAMUX request source for `I2S0_RX` (slot 14).
    pub fn dma_source() -> crate::dma::DmaSource {
        crate::dma::DmaSource::I2S0_RX
    }

    /// Receive 32-bit audio words from `RDR[ch]` into `buf` via eDMA (slot 14).
    ///
    /// Clears any stale FIFO error flags and arms `RCSR[FRDE]`. May be called
    /// before [`enable`](Self::enable). Call `.wait()` (or `.wait_async().await`),
    /// then `set_dma_enabled(false)`.
    pub fn read_dma<'a, const DMA_CH: u8>(
        &mut self,
        ch: u8,
        buf: &'a mut [u32],
        dma_ch: &'a mut crate::dma::DmaChannel<DMA_CH>,
    ) -> crate::dma::DmaTransfer<'a, DMA_CH> {
        self.clear_flags();
        unsafe {
            dma_ch.configure_peripheral_read(
                Self::rdr_dma_addr(ch),
                buf.as_mut_ptr() as *mut u8,
                crate::dma::TransferSize::Bits32,
                buf.len() as u16,
            );
        }
        dma_ch.set_source(Self::dma_source());
        dma_ch.clear_done();
        dma_ch.clear_error();
        dma_ch.enable_request();
        self.set_dma_enabled(true);
        crate::dma::DmaTransfer { channel: dma_ch }
    }
}

#[cfg(feature = "async")]
mod async_i2s {
    use super::*;
    use core::future::poll_fn;
    use core::task::Poll;
    use embassy_sync::waitqueue::AtomicWaker;

    static TX_WAKER: AtomicWaker = AtomicWaker::new();
    static RX_WAKER: AtomicWaker = AtomicWaker::new();

    /// Interrupt handler helper for `pac::Interrupt::I2S0_Tx`.
    ///
    /// Disables `TCSR[FRIE]` to prevent interrupt re-entry and wakes any awaiting TX task.
    pub fn on_i2s0_tx_interrupt() {
        let i2s = regs();
        let cur = i2s.tcsr().read().bits() & !CSR_VOLATILE_MASK;
        // Disable FRIE (bit 8)
        i2s.tcsr().write(|w| unsafe { w.bits(cur & !(1 << 8)) });
        TX_WAKER.wake();
    }

    /// Interrupt handler helper for `pac::Interrupt::I2S0_Rx`.
    ///
    /// Disables `RCSR[FRIE]` to prevent interrupt re-entry and wakes any awaiting RX task.
    pub fn on_i2s0_rx_interrupt() {
        let i2s = regs();
        let cur = i2s.rcsr().read().bits() & !CSR_VOLATILE_MASK;
        // Disable FRIE (bit 8)
        i2s.rcsr().write(|w| unsafe { w.bits(cur & !(1 << 8)) });
        RX_WAKER.wake();
    }

    impl I2sTx {
        /// Asynchronously write all words in `words` to `TDR[ch]`, yielding on
        /// `I2S0_Tx` FIFO request interrupts when the FIFO is full.
        ///
        /// Requires `pac::Interrupt::I2S0_Tx` unmasked and wired to [`on_i2s0_tx_interrupt`].
        pub async fn write_async(&mut self, ch: u8, words: &[u32]) {
            assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
            let mut idx = 0;
            while idx < words.len() {
                poll_fn(|cx| {
                    TX_WAKER.register(cx.waker());
                    while idx < words.len() {
                        if self.try_write(ch, words[idx]).is_ok() {
                            idx += 1;
                        } else {
                            // Enable FRIE (bit 8) and yield
                            self.update_tcsr(|v| v | (1 << 8));
                            return Poll::Pending;
                        }
                    }
                    Poll::Ready(())
                })
                .await;
            }
        }
    }

    impl I2sRx {
        /// Asynchronously read words from `RDR[ch]` into `buf`, yielding on
        /// `I2S0_Rx` FIFO request interrupts while waiting for data.
        ///
        /// Requires `pac::Interrupt::I2S0_Rx` unmasked and wired to [`on_i2s0_rx_interrupt`].
        pub async fn read_async(&mut self, ch: u8, buf: &mut [u32]) {
            assert!(ch < 2, "I2S0 has 2 channels (0..=1)");
            let mut idx = 0;
            while idx < buf.len() {
                poll_fn(|cx| {
                    RX_WAKER.register(cx.waker());
                    while idx < buf.len() {
                        if let Ok(word) = self.try_read(ch) {
                            buf[idx] = word;
                            idx += 1;
                        } else {
                            // Enable FRIE (bit 8) and yield
                            self.update_rcsr(|v| v | (1 << 8));
                            return Poll::Pending;
                        }
                    }
                    Poll::Ready(())
                })
                .await;
            }
        }
    }
}

#[cfg(feature = "async")]
pub use async_i2s::{on_i2s0_rx_interrupt, on_i2s0_tx_interrupt};
