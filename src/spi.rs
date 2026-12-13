use core::marker::PhantomData;

use crate::clocks::Clocks;
use crate::gpio::{Spi0SckPin, Spi0MosiPin, Spi0MisoPin};
#[cfg(feature = "mk20d7")]
use crate::gpio::{Spi1SckPin, Spi1MosiPin, Spi1MisoPin};
use crate::pac;
use crate::time::Hertz;

use embedded_hal::spi::{Phase, Polarity};

pub use embedded_hal::spi::Mode;
pub use embedded_hal::spi::{MODE_0, MODE_1, MODE_2, MODE_3};

// ----- Configuration -----

/// SPI bit transfer order (`CTAR[LSBFE]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitOrder {
    /// Most-significant bit transferred first (`LSBFE = 0`, default).
    MsbFirst,
    /// Least-significant bit transferred first (`LSBFE = 1`).
    LsbFirst,
}

/// DSPI Clock and Transfer Attributes Register selector (`PUSHR[CTAS]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Ctar {
    /// `CTAR0` (default for `SpiBus` operations).
    Ctar0 = 0,
    /// `CTAR1` (secondary transfer profile).
    Ctar1 = 1,
}

/// SPI bus configuration.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub baudrate: Hertz,
    pub mode: Mode,
    /// Frame size in bits (`4..=16`, default `8`). Maps to `CTAR[FMSZ] = frame_bits - 1`.
    pub frame_bits: u8,
    /// Bit order (`MsbFirst` or `LsbFirst`, default `MsbFirst`). Maps to `CTAR[LSBFE]`.
    pub bit_order: BitOrder,
}

impl Config {
    /// Create a new configuration with the given baud rate, defaulting to `MODE_0`,
    /// 8-bit frames, and MSB-first order.
    pub fn new(baudrate: Hertz) -> Self {
        Config {
            baudrate,
            mode: MODE_0,
            frame_bits: 8,
            bit_order: BitOrder::MsbFirst,
        }
    }

    /// Set the SPI mode (polarity and phase).
    pub fn mode(mut self, mode: Mode) -> Self {
        self.mode = mode;
        self
    }

    /// Set the frame size in bits (`4..=16`, clamped).
    pub fn frame_bits(mut self, bits: u8) -> Self {
        self.frame_bits = bits.clamp(4, 16);
        self
    }

    /// Set the bit order (`MsbFirst` or `LsbFirst`).
    pub fn bit_order(mut self, order: BitOrder) -> Self {
        self.bit_order = order;
        self
    }
}

/// SPI slave configuration (`CTAR0_SLAVE`, K20 RM §45.3.4).
#[derive(Clone, Copy, Debug)]
pub struct SlaveConfig {
    pub mode: Mode,
    /// Frame size in bits (`4..=16`, default `8`).
    pub frame_bits: u8,
}

impl SlaveConfig {
    /// Create a slave configuration with `MODE_0` and 8-bit frames.
    pub fn new() -> Self {
        Self {
            mode: MODE_0,
            frame_bits: 8,
        }
    }

    /// Set clock polarity and phase.
    pub fn mode(mut self, mode: Mode) -> Self {
        self.mode = mode;
        self
    }

    /// Set the slave frame size in bits (`4..=16`, clamped).
    pub fn frame_bits(mut self, bits: u8) -> Self {
        self.frame_bits = bits.clamp(4, 16);
        self
    }
}

impl Default for SlaveConfig {
    fn default() -> Self {
        Self::new()
    }
}

// ----- Error -----

/// SPI communication error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    Overrun,
}

impl embedded_hal::spi::Error for Error {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Overrun
    }
}

// ----- Instance Markers -----

mod sealed {
    pub trait SpiInstance {}
}

/// Marker type for SPI0.
pub struct Spi0;

impl sealed::SpiInstance for Spi0 {}

/// Marker type for SPI1 (mk20d7 only).
#[cfg(feature = "mk20d7")]
pub struct Spi1;

#[cfg(feature = "mk20d7")]
impl sealed::SpiInstance for Spi1 {}

// ----- Driver Type -----

/// SPI master driver.
pub struct Spi<SPI> {
    _spi: PhantomData<SPI>,
}

/// SPI slave driver (`MCR[MSTR] = 0`).
pub struct SpiSlave<SPI> {
    _spi: PhantomData<SPI>,
}

// ----- Baud Rate Calculation -----

/// DSPI baud rate scaler values (BR field, K20 ref manual Table 48-42).
pub const BR_SCALERS: [u16; 16] = [
    2, 4, 6, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768,
];
/// DSPI baud rate prescaler values (PBR field, K20 ref manual Table 48-42).
pub const PBR_PRESCALERS: [u16; 4] = [2, 3, 5, 7];

/// Calculate BR scaler index, PBR prescaler index, and DBR flag for target baud rate.
///
/// Returns the combination that produces the closest baud rate not exceeding the target.
pub fn calc_baud(bus_clk: u32, target: u32) -> (u8, u8, bool) {
    let mut best_br: u8 = 0;
    let mut best_pbr: u8 = 0;
    let mut best_dbr = false;
    let mut best_baud: u32 = 0;

    for (pbr_idx, &pbr) in PBR_PRESCALERS.iter().enumerate() {
        for (br_idx, &br) in BR_SCALERS.iter().enumerate() {
            for dbr in [false, true] {
                // bus_clk * 2 / (PBR * BR) == bus_clk / (PBR * BR / 2): every
                // BR scaler is even. 32-bit math, no 64-bit divide, no overflow.
                let div = pbr as u32 * br as u32 / if dbr { 2 } else { 1 };
                let baud = bus_clk / div;
                if baud <= target && baud > best_baud {
                    best_baud = baud;
                    best_br = br_idx as u8;
                    best_pbr = pbr_idx as u8;
                    best_dbr = dbr;
                }
            }
        }
    }

    (best_br, best_pbr, best_dbr)
}

/// The CTAR0 baud fields (BR, PBR, DBR) for one SCK rate, from [`calc_baud`]:
/// the fastest rate not above the target. For [`Spi::set_baud`], when the
/// devices on one bus need different rates. With DBR set and PBR not /2 the
/// SCK duty cycle is not 50/50 (K20 RM Table 45-38): check the device's
/// clock high and low times for such a rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Baud {
    br: u8,
    pbr: u8,
    dbr: bool,
}

impl Baud {
    /// The fields for `target` at the bus clock of `clocks`.
    pub fn new(clocks: &Clocks, target: Hertz) -> Self {
        Self::from_bus_clk(clocks.bus_clk().to_Hz(), target.to_raw())
    }

    /// The fields for `target` Hz at a bus clock of `bus_clk` Hz.
    pub fn from_bus_clk(bus_clk: u32, target: u32) -> Self {
        let (br, pbr, dbr) = calc_baud(bus_clk, target);
        Baud { br, pbr, dbr }
    }

    /// The SCK rate in Hz these fields give at a bus clock of `bus_clk` Hz.
    pub fn rate(&self, bus_clk: u32) -> u32 {
        // As in calc_baud: BR is even, so halving the divisor is exact. The
        // masks keep the fields in range (they always are) without a bounds check.
        let div = PBR_PRESCALERS[self.pbr as usize & 3] as u32 * BR_SCALERS[self.br as usize & 15] as u32
            / if self.dbr { 2 } else { 1 };
        bus_clk / div
    }
}

// ----- PUSHR Packing -----

/// The bus cycles of one frame with the CTAR fields given: the frame's bits
/// at the SCK period, plus the PCS-to-SCK, after-SCK and after-transfer
/// delays (K20 RM 45.4.2: each is PRESCALER x 2^(SCALER + 1) bus cycles).
pub fn frame_bus_cycles(bits: u32, br: u8, pbr: u8, dbr: bool, delays: [(u8, u8); 3]) -> u32 {
    const PRE: [u32; 4] = [1, 3, 5, 7];
    let period = PBR_PRESCALERS[pbr as usize] as u32 * BR_SCALERS[br as usize] as u32 / if dbr { 2 } else { 1 };
    let delay: u32 = delays.iter().map(|&(pre, scale)| PRE[pre as usize] << (scale as u32 + 1)).sum();
    bits * period + delay
}

/// Build a PUSHR command word from TX data and control fields.
///
/// PUSHR layout:
///
/// ```text
/// [31]    CONT   — Keep PCS asserted between transfers
/// [30:28] CTAS   — CTAR select (hardcoded to 000 = CTAR0)
/// [27]    EOQ    — End of Queue
/// [26]    CTCNT  — Clear transfer counter (hardcoded to 0)
/// [21:16] PCS    — Peripheral chip select bitmask
/// [15:0]  TXDATA — Transmit data
/// ```
pub const fn pack_pushr(data: u16, pcs: u8, cont: bool, eoq: bool) -> u32 {
    pack_pushr_ctar(data, Ctar::Ctar0, pcs, cont, eoq)
}

/// Build a PUSHR command word selecting either `CTAR0` or `CTAR1` (`PUSHR[CTAS]`).
pub const fn pack_pushr_ctar(data: u16, ctar: Ctar, pcs: u8, cont: bool, eoq: bool) -> u32 {
    let mut word = data as u32;
    word |= ((pcs & 0x3F) as u32) << 16;
    word |= ((ctar as u8 & 0x07) as u32) << 28;
    if cont { word |= 1 << 31; }
    if eoq { word |= 1 << 27; }
    word
}

/// Extension trait for creating SPI slave drivers (`MCR[MSTR] = 0`).
///
/// Configure the hardware `PCS0/SS` pin separately (typically ALT2) so the
/// external master can select this slave.
pub trait SpiSlaveExt<SCK, MOSI, MISO>: Sized {
    type Instance: sealed::SpiInstance;

    fn spi_slave(
        self,
        _sck: SCK,
        _mosi: MOSI,
        _miso: MISO,
        config: SlaveConfig,
        sim: &pac::Sim,
    ) -> SpiSlave<Self::Instance>;
}

// ----- Extension Trait -----

/// Extension trait for creating SPI drivers from PAC SPI peripherals.
///
/// Pin types are constrained by marker traits (e.g., [`Spi0SckPin`]) to
/// ensure only valid pin assignments compile.
pub trait SpiExt<SCK, MOSI, MISO>: Sized {
    type Instance: sealed::SpiInstance;

    fn spi(
        self,
        _sck: SCK,
        _mosi: MOSI,
        _miso: MISO,
        config: Config,
        clocks: &Clocks,
        sim: &pac::Sim,
    ) -> Spi<Self::Instance>;
}

// ----- Per-instance macro -----

macro_rules! spi_impl {
    ($PacType:ty, $Instance:ty, $ctar_fn:ident, $ctar_slave_fn:ident, $pushr_fn:ident, $pushr_slave_fn:ident, $scgc_field:ident,
     $SckPin:path, $MosiPin:path, $MisoPin:path,
     $tx_source:expr, $rx_source:expr) => {
        impl Spi<$Instance> {
            fn regs() -> &'static <$PacType as core::ops::Deref>::Target {
                // SAFETY: PTR is a valid pointer to the SPI register block.
                unsafe { &*<$PacType>::PTR }
            }

            fn write_ctar(ctar_idx: usize, config: &Config, bus_clk: u32) {
                let spi = Self::regs();
                let (br, pbr, dbr) = calc_baud(bus_clk, config.baudrate.to_raw());
                let fmsz = config.frame_bits.clamp(4, 16) - 1;
                spi.$ctar_fn(ctar_idx).write(|w| {
                    let w = match config.mode.polarity {
                        Polarity::IdleHigh => w.cpol().idle_high(),
                        Polarity::IdleLow => w.cpol().idle_low(),
                    };
                    let w = match config.mode.phase {
                        Phase::CaptureOnSecondTransition => w.cpha().capture_following(),
                        Phase::CaptureOnFirstTransition => w.cpha().capture_leading(),
                    };
                    let w = match pbr {
                        0 => w.pbr().div2(),
                        1 => w.pbr().div3(),
                        2 => w.pbr().div5(),
                        _ => w.pbr().div7(),
                    };
                    let w = if dbr { w.dbr().double() } else { w.dbr().normal() };
                    let w = match config.bit_order {
                        BitOrder::MsbFirst => w.lsbfe().msb_first(),
                        BitOrder::LsbFirst => w.lsbfe().lsb_first(),
                    };
                    let w = w.pcssck().scale1()
                              .pasc().scale1()
                              .pdt().scale1();
                    // SAFETY: fmsz is 3..=15 (4-bit), br is 0..=15 (4-bit),
                    // cssck/asc/dt are 4-bit fields.
                    unsafe {
                        w.fmsz().bits(fmsz)
                         .br().bits(br)
                         .cssck().bits(0)
                         .asc().bits(0)
                         .dt().bits(0)
                    }
                });
            }

            fn init(config: Config, bus_clk: u32) -> Self {
                let spi = Self::regs();

                // 1. Halt + Master mode + Enable module clocks, all PCS inactive high.
                // PCSIS is a per-line bitmask: bit x sets the inactive state of PCSx.
                // PCSIS = 0x3F matches the Teensy SPI library: SPI_MCR_PCSIS(0x3F).
                spi.mcr().write(|w| {
                    w.mstr().master()
                     .halt().halted()
                     .mdis().enabled()
                     .pcsis().set(0x3F)
                });

                // 2. Flush FIFOs (CLR_TXF/CLR_RXF are self-clearing)
                spi.mcr().modify(|_, w| w.clr_txf().clear().clr_rxf().clear());

                // 3. Clear all status flags (w1c — use write, not modify)
                spi.sr().write(|w| {
                    w.tcf().complete()
                     .eoqf().set_()
                     .tfuf().underflow()
                     .rfof().overflow()
                     .tfff().not_full()
                     .rfdf().not_empty()
                });

                // 4. Configure CTAR0 according to config
                Self::write_ctar(0, &config, bus_clk);

                // 5. Start transfers
                spi.mcr().modify(|_, w| w.halt().running());

                Spi { _spi: PhantomData }
            }

            /// Configure `CTAR0` or `CTAR1` (baud rate, mode, frame size, bit order).
            ///
            /// Halts the module at a frame boundary during the write per RM §45.4.1.
            pub fn configure_ctar(&mut self, ctar: Ctar, config: &Config, clocks: &Clocks) {
                let spi = Self::regs();
                spi.mcr().modify(|_, w| w.halt().halted());
                while spi.sr().read().txrxs().bit_is_set() {}
                Self::write_ctar(ctar as usize, config, clocks.bus_clk().to_raw());
                spi.mcr().modify(|_, w| w.halt().running());
            }

            /// Set the frame size (`4..=16` bits) for `CTAR0` or `CTAR1`.
            pub fn set_frame_bits(&mut self, ctar: Ctar, bits: u8) {
                let spi = Self::regs();
                let fmsz = bits.clamp(4, 16) - 1;
                spi.mcr().modify(|_, w| w.halt().halted());
                while spi.sr().read().txrxs().bit_is_set() {}
                spi.$ctar_fn(ctar as usize).modify(|_, w| unsafe { w.fmsz().bits(fmsz) });
                spi.mcr().modify(|_, w| w.halt().running());
            }

            /// Read the configured frame size in bits (`4..=16`) for `CTAR0` or `CTAR1`.
            pub fn frame_bits(&self, ctar: Ctar) -> u8 {
                Self::regs().$ctar_fn(ctar as usize).read().fmsz().bits() + 1
            }

            /// Set bit order (`MsbFirst` or `LsbFirst`) for `CTAR0` or `CTAR1`.
            pub fn set_bit_order(&mut self, ctar: Ctar, order: BitOrder) {
                let spi = Self::regs();
                spi.mcr().modify(|_, w| w.halt().halted());
                while spi.sr().read().txrxs().bit_is_set() {}
                spi.$ctar_fn(ctar as usize).modify(|_, w| match order {
                    BitOrder::MsbFirst => w.lsbfe().msb_first(),
                    BitOrder::LsbFirst => w.lsbfe().lsb_first(),
                });
                spi.mcr().modify(|_, w| w.halt().running());
            }

            /// Read the configured bit order for `CTAR0` or `CTAR1`.
            pub fn bit_order(&self, ctar: Ctar) -> BitOrder {
                if Self::regs().$ctar_fn(ctar as usize).read().lsbfe().bit_is_set() {
                    BitOrder::LsbFirst
                } else {
                    BitOrder::MsbFirst
                }
            }

            /// Transfer a single 4–16 bit frame using the specified `CTAR0`/`CTAR1` profile.
            pub fn transfer_word(&mut self, word: u16, ctar: Ctar) -> Result<u16, Error> {
                let spi = Self::regs();
                Self::drop_stale_rx();
                while spi.sr().read().tfff().is_full() {}
                spi.sr().write(|w| w.tfff().not_full());
                let cmd = pack_pushr_ctar(word, ctar, 0, false, false);
                spi.$pushr_fn().write(|w| unsafe { w.bits(cmd) });
                while spi.sr().read().rfdf().is_empty() {}
                if spi.sr().read().rfof().is_overflow() {
                    spi.sr().write(|w| w.rfof().overflow());
                    spi.sr().write(|w| w.rfdf().not_empty());
                    let _ = spi.popr().read();
                    return Err(Error::Overrun);
                }
                let data = spi.popr().read().rxdata().bits() as u16;
                spi.sr().write(|w| w.rfdf().not_empty());
                Ok(data)
            }

            /// Transfer a single byte (blocking). Assumes the SPI hardware is
            /// functioning correctly — busy-waits with no timeout.
            fn transfer_byte(byte: u8) -> Result<u8, Error> {
                let spi = Self::regs();

                // A byte left in the RX FIFO (a frame that ended after the
                // last flush) would be read as this transfer's byte.
                Self::drop_stale_rx();

                // Wait for TX FIFO space (no timeout — assumes responsive hardware)
                while spi.sr().read().tfff().is_full() {}
                // Clear TFFF (w1c)
                spi.sr().write(|w| w.tfff().not_full());

                // Push data with no hardware PCS assertion (GPIO CS is used instead).
                // Matching the Teensy SPI library: `PUSHR = data` with PCS=0.
                // SAFETY: txdata is a 16-bit field; u8 as u16 fits.
                spi.$pushr_fn().write(|w| unsafe {
                    w.txdata().bits(byte as u16)
                });

                // Wait for RX FIFO data
                while spi.sr().read().rfdf().is_empty() {}

                // Check for RX overflow
                if spi.sr().read().rfof().is_overflow() {
                    spi.sr().write(|w| w.rfof().overflow());
                    spi.sr().write(|w| w.rfdf().not_empty());
                    let _ = spi.popr().read();
                    return Err(Error::Overrun);
                }

                // Pop received byte, then clear RFDF.
                // Order matters: clearing RFDF before reading POPR causes
                // the flag to re-assert immediately (FIFO still non-empty),
                // making the next call see a stale RFDF and skip the wait.
                let data = spi.popr().read().rxdata().bits() as u8;
                spi.sr().write(|w| w.rfdf().not_empty());
                Ok(data)
            }

            /// Empty the RX FIFO and clear RFDF and RFOF when it holds a byte.
            fn drop_stale_rx() {
                let spi = Self::regs();
                if spi.sr().read().rxctr().bits() != 0 {
                    spi.mcr().modify(|_, w| w.clr_rxf().clear());
                    spi.sr().write(|w| w.rfdf().not_empty().rfof().overflow());
                }
            }

            /// Return the TX (PUSHR) register address for DMA configuration.
            ///
            /// Use with [`DmaChannel::configure_peripheral_write`](crate::dma::DmaChannel::configure_peripheral_write) and
            /// the appropriate `DmaSource` (e.g., `DmaSource::SPI0_TX`).
            pub fn tx_dma_addr() -> u32 {
                <$PacType>::PTR as u32 + 0x34 // PUSHR offset
            }

            /// Return the RX (POPR) register address for DMA configuration.
            ///
            /// Use with [`DmaChannel::configure_peripheral_read`](crate::dma::DmaChannel::configure_peripheral_read) and
            /// the appropriate `DmaSource` (e.g., `DmaSource::SPI0_RX`).
            pub fn rx_dma_addr() -> u32 {
                <$PacType>::PTR as u32 + 0x38 // POPR offset
            }

            /// Flush both TX and RX FIFOs (CLR_TXF/CLR_RXF are self-clearing).
            pub fn flush_fifos(&mut self) {
                Self::regs().mcr().modify(|_, w| w.clr_txf().clear().clr_rxf().clear());
            }

            /// Enable or disable the RX FIFO.
            /// Disable for TX-only DMA to prevent overflow when ignoring RX data.
            pub fn set_rx_fifo(&mut self, enabled: bool) {
                Self::regs().mcr().modify(|_, w| if enabled { w.dis_rxf().enabled() } else { w.dis_rxf().disabled() });
            }

            /// Enable or disable Receive FIFO Overflow Overwrite (ROOE).
            /// When enabled, incoming data shifts in even when the FIFO is full.
            pub fn set_rooe(&mut self, enabled: bool) {
                Self::regs().mcr().modify(|_, w| if enabled { w.rooe().shift_in() } else { w.rooe().ignore() });
            }

            /// The CTAR0 baud fields now in use.
            pub fn baud(&self) -> Baud {
                let r = Self::regs().$ctar_fn(0).read();
                Baud { br: r.br().bits(), pbr: r.pbr().bits(), dbr: r.dbr().bit_is_set() }
            }

            /// Change the SCK rate of CTAR0 to `baud`, for the next frame on.
            /// The caller holds the bus with no frame queued (as after a
            /// `flush`). The module goes to the Stopped state for the write
            /// (K20 RM 45.4.1: the safe state for configuration writes; it
            /// stops at the next frame boundary) and runs again after it.
            /// The same fields again cost one register read.
            pub fn set_baud(&mut self, baud: Baud) {
                if self.baud() == baud {
                    return;
                }
                let spi = Self::regs();
                spi.mcr().modify(|_, w| w.halt().halted());
                while spi.sr().read().txrxs().bit_is_set() {}
                spi.$ctar_fn(0).modify(|_, w| {
                    let w = match baud.pbr {
                        0 => w.pbr().div2(),
                        1 => w.pbr().div3(),
                        2 => w.pbr().div5(),
                        _ => w.pbr().div7(),
                    };
                    let w = if baud.dbr { w.dbr().double() } else { w.dbr().normal() };
                    // SAFETY: br is a 4-bit field and calc_baud returns an
                    // index below 16.
                    unsafe { w.br().bits(baud.br) }
                });
                spi.mcr().modify(|_, w| w.halt().running());
            }

            /// Clear all W1C status flags (TCF, EOQF, TFUF, RFOF, TFFF, RFDF).
            pub fn clear_status(&mut self) {
                Self::regs().sr().write(|w| {
                    w.tcf().complete().eoqf().set_().tfuf().underflow()
                     .rfof().overflow().tfff().not_full().rfdf().not_empty()
                });
            }

            /// Disable all SPI DMA and interrupt requests (clears RSER to 0).
            /// Call after DMA transfer completes to prevent spurious activations.
            pub fn disable_dma_requests(&mut self) {
                Self::regs().rser().write(|w| w); // RSER reset value is 0
            }

            /// Wait for TX FIFO to drain and last frame to shift out.
            /// Call after DMA to ensure data is on the wire before deasserting CS.
            ///
            /// TCF is set by every frame, so the one an earlier frame left
            /// set is cleared once the FIFO is empty (the last frame is then
            /// in the shifter), and the wait is for the TCF of that last
            /// frame. Without the clear the wait ended while the last frame
            /// still shifted: its RX byte then landed in the RX FIFO after
            /// the caller's flush, and the next byte transfer read it.
            /// The wait is bounded for the case where the last frame ended
            /// before the clear: at a fast SCK the frame is often over by
            /// then, and no TCF follows. The bound is two frames at CTAR0's
            /// timing, counted in SR reads, each of which takes at least one
            /// bus cycle; a fixed bound sized for 1 MHz cost about 440 us of
            /// every such wait at 15-30 MHz.
            pub fn wait_tx_complete(&self) {
                let spi = Self::regs();
                while spi.sr().read().txctr().bits() != 0 {}
                spi.sr().write(|w| w.tcf().complete());
                let bound = Self::last_frame_spins();
                let mut spins = 0u32;
                while !spi.sr().read().tcf().is_complete() && spins < bound {
                    spins += 1;
                }
                spi.sr().write(|w| w.tcf().complete());
            }

            /// Two frames at CTAR0's timing, in bus cycles: the bound of
            /// `wait_tx_complete`'s TCF wait in SR reads.
            fn last_frame_spins() -> u32 {
                let r = Self::regs().$ctar_fn(0).read();
                let frame = frame_bus_cycles(
                    r.fmsz().bits() as u32 + 1,
                    r.br().bits(),
                    r.pbr().bits(),
                    r.dbr().bit_is_set(),
                    [
                        (r.pcssck().bits(), r.cssck().bits()),
                        (r.pasc().bits(), r.asc().bits()),
                        (r.pdt().bits(), r.dt().bits()),
                    ],
                );
                2 * frame
            }

            /// Start a DMA-backed write transfer.
            ///
            /// Configures the DMA channel to write `buf.len()` bytes from `buf`
            /// to the SPI TX register, then enables hardware DMA requests.
            /// The SPI TFFF_RE bit is set to trigger DMA when the TX FIFO has space.
            ///
            /// Returns a [`DmaTransfer`](crate::dma::DmaTransfer) handle. The transfer runs in the background;
            /// call [`DmaTransfer::wait`](crate::dma::DmaTransfer::wait) to block until complete.
            ///
            /// # Safety
            ///
            /// The caller must ensure `buf` remains valid for the duration of the
            /// transfer (enforced by the lifetime on `DmaTransfer`).
            pub fn write_dma<'a, const CH: u8>(
                &'a mut self,
                buf: &'a [u8],
                ch: &'a mut crate::dma::DmaChannel<CH>,
            ) -> crate::dma::DmaTransfer<'a, CH> {
                let spi = Self::regs();

                // Configure DMA channel: memory → SPI PUSHR
                unsafe {
                    ch.configure_peripheral_write(
                        buf.as_ptr(),
                        Self::tx_dma_addr(),
                        crate::dma::TransferSize::Bits8,
                        buf.len() as u16,
                    );
                }

                // Set DMAMUX source for SPI TX
                ch.set_source($tx_source);

                // Enable SPI DMA TX request (RSER.TFFF_RE)
                spi.rser().modify(|_, w| w.tfff_re().enabled().tfff_dirs().dma());

                // Enable DMA requests
                ch.enable_request();

                crate::dma::DmaTransfer { channel: ch }
            }

            /// Start a 32-bit DMA write to PUSHR using pre-packed command words.
            ///
            /// Each `u32` in `buf` is a complete PUSHR word (use [`pack_pushr()`] to build).
            /// After [`DmaTransfer::wait()`](crate::dma::DmaTransfer::wait), call [`disable_dma_requests()`](Self::disable_dma_requests)
            /// to clean up.
            ///
            /// # Safety
            ///
            /// The caller must ensure `buf` remains valid for the duration of the
            /// transfer (enforced by the lifetime on `DmaTransfer`).
            pub fn write_dma_pushr<'a, const CH: u8>(
                &'a mut self,
                buf: &'a [u32],
                ch: &'a mut crate::dma::DmaChannel<CH>,
            ) -> crate::dma::DmaTransfer<'a, CH> {
                let spi = Self::regs();

                unsafe {
                    ch.configure_peripheral_write(
                        buf.as_ptr() as *const u8,
                        Self::tx_dma_addr(),
                        crate::dma::TransferSize::Bits32,
                        buf.len() as u16,
                    );
                }

                ch.set_source($tx_source);
                spi.rser().modify(|_, w| w.tfff_re().enabled().tfff_dirs().dma());
                ch.enable_request();

                crate::dma::DmaTransfer { channel: ch }
            }

            /// Start a dual-channel DMA read transfer (full-duplex: TX sends dummy
            /// bytes to generate clocks, RX captures received data).
            ///
            /// `dummy_pushr` must point to a pre-packed PUSHR word with 0x00 data
            /// (e.g., `pack_pushr(0x00, 0, false, false)`). The TX DMA reads from
            /// this single word repeatedly (SOFF=0).
            ///
            /// After [`DmaReadTransfer::wait()`](crate::dma::DmaReadTransfer::wait), call [`disable_dma_requests()`](Self::disable_dma_requests)
            /// and [`flush_fifos()`](Self::flush_fifos) to clean up.
            ///
            /// # Safety
            ///
            /// The caller must ensure all buffers remain valid for the duration of
            /// the transfer (enforced by the lifetime on `DmaReadTransfer`).
            pub fn read_dma<'a, const TX_CH: u8, const RX_CH: u8>(
                &'a mut self,
                buf: &'a mut [u8],
                tx_ch: &'a mut crate::dma::DmaChannel<TX_CH>,
                rx_ch: &'a mut crate::dma::DmaChannel<RX_CH>,
                dummy_pushr: &'a u32,
            ) -> crate::dma::DmaReadTransfer<'a, TX_CH, RX_CH> {
                let spi = Self::regs();
                // BITER/CITER are 15-bit fields. A longer buffer wraps silently,
                // and 65536 truncates to 0, which breaks DmaChannel::configure's
                // "major_loop_count is at least 1" contract.
                debug_assert!(buf.len() <= 32767, "read_dma buffer exceeds the DMA major loop count");
                let count = buf.len() as u16;

                // Enable RX FIFO, flush both FIFOs, clear status
                self.set_rx_fifo(true);
                self.flush_fifos();
                self.clear_status();

                // TX channel: read single dummy_pushr word (SOFF=0), write to PUSHR as 32-bit
                unsafe {
                    tx_ch.configure(&crate::dma::TransferConfig {
                        source_addr: dummy_pushr as *const u32 as u32,
                        dest_addr: Self::tx_dma_addr(),
                        source_size: crate::dma::TransferSize::Bits32,
                        dest_size: crate::dma::TransferSize::Bits32,
                        source_offset: 0,   // Same word every time
                        dest_offset: 0,     // Fixed PUSHR register
                        minor_loop_bytes: 4, // One PUSHR word per activation
                        major_loop_count: count,
                        source_last_adjust: 0,
                        dest_last_adjust: 0,
                        dest_modulo: 0,
                        auto_disable: true,
                    });
                }
                tx_ch.set_source($tx_source);

                // RX channel: read POPR as 8-bit into buf
                // K20 DSPI POPR: RXDATA in bits [15:0]. For 8-bit frames, data in [7:0].
                // Little-endian Cortex-M4: Bits8 DMA from POPR address reads bits [7:0].
                unsafe {
                    rx_ch.configure_peripheral_read(
                        Self::rx_dma_addr(),
                        buf.as_mut_ptr(),
                        crate::dma::TransferSize::Bits8,
                        count,
                    );
                }
                rx_ch.set_source($rx_source);

                // Enable both DMA requests: TFFF_RE for TX, RFDF_RE for RX
                spi.rser().write(|w| {
                    w.tfff_re().enabled().tfff_dirs().dma()
                     .rfdf_re().enabled().rfdf_dirs().dma()
                });

                // Enable both channels — RX first so it's ready when data arrives
                rx_ch.enable_request();
                tx_ch.enable_request();

                crate::dma::DmaReadTransfer { tx_channel: tx_ch, rx_channel: rx_ch }
            }

            /// Release the SPI peripheral, returning the PAC type.
            ///
            /// Halts transfers and disables the module before releasing.
            /// Pins are not returned since they were consumed during construction.
            ///
            /// # Safety
            ///
            /// The caller must ensure no other code holds a reference to this
            /// peripheral's registers.
            pub unsafe fn release(self) -> $PacType {
                let spi = Self::regs();
                // Halt transfers and disable module
                spi.mcr().modify(|_, w| w.halt().halted().mdis().disabled());
                <$PacType>::steal()
            }
        }

        impl embedded_hal::spi::ErrorType for Spi<$Instance> {
            type Error = Error;
        }

        impl embedded_hal::spi::SpiBus<u8> for Spi<$Instance> {
            fn read(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
                for slot in buf.iter_mut() {
                    *slot = Spi::<$Instance>::transfer_byte(0x00)?;
                }
                Ok(())
            }

            fn write(&mut self, buf: &[u8]) -> Result<(), Self::Error> {
                for &byte in buf {
                    let _ = Spi::<$Instance>::transfer_byte(byte)?;
                }
                Ok(())
            }

            fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
                let len = read.len().max(write.len());
                for i in 0..len {
                    let tx = write.get(i).copied().unwrap_or(0x00);
                    let rx = Spi::<$Instance>::transfer_byte(tx)?;
                    if let Some(slot) = read.get_mut(i) {
                        *slot = rx;
                    }
                }
                Ok(())
            }

            fn transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
                for slot in buf.iter_mut() {
                    *slot = Spi::<$Instance>::transfer_byte(*slot)?;
                }
                Ok(())
            }

            fn flush(&mut self) -> Result<(), Self::Error> {
                let spi = Spi::<$Instance>::regs();
                // Busy-wait for TX FIFO to drain (no timeout).
                while spi.sr().read().txctr().bits() != 0 {}
                Ok(())
            }
        }

        impl SpiSlave<$Instance> {
            fn regs() -> &'static <$PacType as core::ops::Deref>::Target {
                unsafe { &*<$PacType>::PTR }
            }

            fn init(config: SlaveConfig) -> Self {
                let spi = Self::regs();
                let fmsz = config.frame_bits.clamp(4, 16) - 1;
                spi.mcr().write(|w| {
                    w.mstr().slave()
                     .halt().halted()
                     .mdis().enabled()
                     .clr_txf().clear()
                     .clr_rxf().clear()
                });
                spi.sr().write(|w| {
                    w.tcf().complete()
                     .eoqf().set_()
                     .tfuf().underflow()
                     .rfof().overflow()
                     .tfff().not_full()
                     .rfdf().not_empty()
                });
                spi.$ctar_slave_fn().write(|w| {
                    let w = w
                        .cpol()
                        .bit(matches!(config.mode.polarity, Polarity::IdleHigh))
                        .cpha()
                        .bit(matches!(config.mode.phase, Phase::CaptureOnSecondTransition));
                    unsafe { w.fmsz().bits(fmsz) }
                });
                spi.mcr().modify(|_, w| w.halt().running());
                SpiSlave { _spi: PhantomData }
            }

            /// Queue a 4–16 bit word into `PUSHR_SLAVE` for the next master clock burst.
            pub fn try_write(&mut self, word: u16) -> nb::Result<(), Error> {
                let spi = Self::regs();
                if spi.sr().read().tfff().is_full() {
                    return Err(nb::Error::WouldBlock);
                }
                spi.sr().write(|w| w.tfff().not_full());
                spi.$pushr_slave_fn().write(|w| unsafe { w.txdata().bits(word as u32) });
                Ok(())
            }

            /// Read a received 4–16 bit word from `POPR`, returning `WouldBlock` if empty.
            pub fn try_read(&mut self) -> nb::Result<u16, Error> {
                let spi = Self::regs();
                if spi.sr().read().rfdf().is_empty() {
                    return Err(nb::Error::WouldBlock);
                }
                if spi.sr().read().rfof().is_overflow() {
                    spi.sr().write(|w| w.rfof().overflow().rfdf().not_empty());
                    let _ = spi.popr().read();
                    return Err(nb::Error::Other(Error::Overrun));
                }
                let data = spi.popr().read().rxdata().bits() as u16;
                spi.sr().write(|w| w.rfdf().not_empty());
                Ok(data)
            }

            /// Number of entries currently queued in the TX FIFO (`SR[TXCTR]`).
            pub fn tx_fifo_count(&self) -> u8 {
                Self::regs().sr().read().txctr().bits()
            }

            /// Number of entries currently waiting in the RX FIFO (`SR[RXCTR]`).
            pub fn rx_fifo_count(&self) -> u8 {
                Self::regs().sr().read().rxctr().bits()
            }

            /// Read the configured slave frame size (`CTAR0_SLAVE[FMSZ] + 1`).
            pub fn frame_bits(&self) -> u8 {
                Self::regs().$ctar_slave_fn().read().fmsz().bits() + 1
            }

            /// Flush both TX and RX FIFOs.
            pub fn flush_fifos(&mut self) {
                Self::regs().mcr().modify(|_, w| w.clr_txf().clear().clr_rxf().clear());
            }

            /// Clear all w1c status flags.
            pub fn clear_status(&mut self) {
                Self::regs().sr().write(|w| {
                    w.tcf().complete().eoqf().set_().tfuf().underflow()
                     .rfof().overflow().tfff().not_full().rfdf().not_empty()
                });
            }

            /// `PUSHR_SLAVE` address for TX DMA (`SPI_BASE + 0x34`).
            pub fn tx_dma_addr() -> u32 {
                <$PacType>::PTR as u32 + 0x34
            }

            /// `POPR` address for RX DMA (`SPI_BASE + 0x38`).
            pub fn rx_dma_addr() -> u32 {
                <$PacType>::PTR as u32 + 0x38
            }

            /// Enable TX FIFO Fill DMA requests (`RSER[TFFF_RE=1, TFFF_DIRS=1]`).
            pub fn enable_dma_tx(&mut self) {
                Self::regs().rser().modify(|_, w| w.tfff_re().enabled().tfff_dirs().dma());
            }

            /// Enable RX FIFO Drain DMA requests (`RSER[RFDF_RE=1, RFDF_DIRS=1]`).
            pub fn enable_dma_rx(&mut self) {
                Self::regs().rser().modify(|_, w| w.rfdf_re().enabled().rfdf_dirs().dma());
            }

            /// Disable all SPI DMA and interrupt requests.
            pub fn disable_dma_requests(&mut self) {
                Self::regs().rser().write(|w| w);
            }

            /// Release the SPI peripheral, halting and disabling the module.
            pub unsafe fn release(self) -> $PacType {
                Self::regs().mcr().modify(|_, w| w.halt().halted().mdis().disabled());
                <$PacType>::steal()
            }
        }

        impl<SCK: $SckPin, MOSI: $MosiPin, MISO: $MisoPin> SpiSlaveExt<SCK, MOSI, MISO> for $PacType {
            type Instance = $Instance;

            fn spi_slave(
                self,
                _sck: SCK,
                _mosi: MOSI,
                _miso: MISO,
                config: SlaveConfig,
                sim: &pac::Sim,
            ) -> SpiSlave<$Instance> {
                sim.scgc6().modify(|_, w| w.$scgc_field().enabled());
                SpiSlave::<$Instance>::init(config)
            }
        }

        impl<SCK: $SckPin, MOSI: $MosiPin, MISO: $MisoPin> SpiExt<SCK, MOSI, MISO> for $PacType {
            type Instance = $Instance;

            fn spi(
                self,
                _sck: SCK,
                _mosi: MOSI,
                _miso: MISO,
                config: Config,
                clocks: &Clocks,
                sim: &pac::Sim,
            ) -> Spi<$Instance> {
                sim.scgc6().modify(|_, w| w.$scgc_field().enabled());
                Spi::<$Instance>::init(config, clocks.bus_clk().to_raw())
            }
        }
    };
}

// Both variants have SPI0
spi_impl!(pac::Spi0, Spi0, spi0_ctar, spi0_ctar_slave, spi0_pushr, spi0_pushr_slave, spi0,
          Spi0SckPin, Spi0MosiPin, Spi0MisoPin,
          crate::dma::DmaSource::SPI0_TX, crate::dma::DmaSource::SPI0_RX);

// Only mk20d7 has SPI1
#[cfg(feature = "mk20d7")]
spi_impl!(pac::Spi1, Spi1, spi1_ctar, spi1_ctar_slave, spi1_pushr, spi1_pushr_slave, spi1,
          Spi1SckPin, Spi1MosiPin, Spi1MisoPin,
          crate::dma::DmaSource::SPI1_TX, crate::dma::DmaSource::SPI1_RX);

// ----- Async support -----

#[cfg(feature = "async")]
mod async_impl {
    //! Async support assumes a single-executor, single-core environment.
    //! Each SPI instance has one waker — only one task may use a given
    //! SPI instance at a time.

    use super::*;
    use embassy_sync::waitqueue::AtomicWaker;

    static SPI0_WAKER: AtomicWaker = AtomicWaker::new();
    #[cfg(feature = "mk20d7")]
    static SPI1_WAKER: AtomicWaker = AtomicWaker::new();

    fn on_spi_interrupt(
        spi: &pac::spi0::RegisterBlock,
        waker: &AtomicWaker,
    ) {
        let sr = spi.sr().read();
        if sr.tcf().is_complete() {
            // Clear TCF (w1c)
            spi.sr().write(|w| w.tcf().complete());
            // Disable TCF interrupt
            spi.rser().modify(|_, w| w.tcf_re().disabled());
            waker.wake();
        }
    }

    /// Call from the `SPI0` interrupt handler.
    pub fn on_spi0_interrupt() {
        // SAFETY: PTR is a valid pointer to the SPI0 register block.
        on_spi_interrupt(unsafe { &*pac::Spi0::PTR }, &SPI0_WAKER);
    }

    /// Call from the `SPI1` interrupt handler (mk20d7 only).
    #[cfg(feature = "mk20d7")]
    pub fn on_spi1_interrupt() {
        // SAFETY: SPI1 has identical register layout to SPI0; the cast is valid.
        on_spi_interrupt(
            unsafe { &*(pac::Spi1::PTR as *const pac::spi0::RegisterBlock) },
            &SPI1_WAKER,
        );
    }

    macro_rules! spi_async_impl {
        ($Instance:ty, $PacType:ty, $pushr_fn:ident, $waker:expr, $irq:expr) => {
            impl Spi<$Instance> {
                async fn transfer_byte_async(byte: u8) -> Result<u8, Error> {
                    let spi = Self::regs();

                    // As in `transfer_byte`: no stale RX byte before the push.
                    Self::drop_stale_rx();

                    // Wait for TX FIFO space
                    while spi.sr().read().tfff().is_full() {}
                    spi.sr().write(|w| w.tfff().not_full());

                    // Clear stale TCF and pending SPI0 IRQ before pushing new data.
                    // Prevents the ISR from firing for a previous transfer's TCF.
                    spi.sr().write(|w| w.tcf().complete());
                    cortex_m::peripheral::NVIC::unpend($irq);

                    // Push data with no hardware PCS assertion (GPIO CS is used instead).
                    // SAFETY: txdata is a 16-bit field; u8 as u16 fits.
                    spi.$pushr_fn().write(|w| unsafe {
                        w.txdata().bits(byte as u16)
                    });

                    // Await transfer complete via TCF interrupt.
                    // TCF_RE is enabled INSIDE poll_fn, AFTER waker registration,
                    // so the ISR always has a valid waker to wake.
                    let mut tcf_re_enabled = false;
                    core::future::poll_fn(|cx| {
                        $waker.register(cx.waker());

                        if !tcf_re_enabled {
                            spi.rser().modify(|_, w| w.tcf_re().enabled());
                            tcf_re_enabled = true;
                            // DSB ensures RSER write reaches the peripheral before
                            // we read SR — prevents reordering that could miss TCF.
                            cortex_m::asm::dsb();
                        }

                        if spi.sr().read().tcf().is_complete() {
                            // Transfer done — handle inline
                            spi.sr().write(|w| w.tcf().complete());
                            spi.rser().modify(|_, w| w.tcf_re().disabled());
                            core::task::Poll::Ready(())
                        } else if spi.rser().read().tcf_re().is_disabled() {
                            // ISR already fired (cleared TCF and disabled TCF_RE)
                            core::task::Poll::Ready(())
                        } else {
                            core::task::Poll::Pending
                        }
                    })
                    .await;

                    // Check for RX overflow
                    if spi.sr().read().rfof().is_overflow() {
                        spi.sr().write(|w| w.rfof().overflow());
                        let _ = spi.popr().read();
                        spi.sr().write(|w| w.rfdf().not_empty());
                        return Err(Error::Overrun);
                    }

                    // TCF can be seen before the received byte is in the RX
                    // FIFO; wait for it.
                    while spi.sr().read().rfdf().is_empty() {}

                    // Read POPR BEFORE clearing RFDF — order matters.
                    // Clearing RFDF first causes re-assertion (FIFO non-empty),
                    // leaving stale state for the next transfer.
                    let data = spi.popr().read().rxdata().bits() as u8;
                    spi.sr().write(|w| w.rfdf().not_empty());
                    Ok(data)
                }
            }

            #[cfg(feature = "async")]
            impl embedded_hal_async::spi::SpiBus<u8> for Spi<$Instance> {
                async fn read(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
                    for slot in buf.iter_mut() {
                        *slot = Spi::<$Instance>::transfer_byte_async(0x00).await?;
                    }
                    Ok(())
                }

                async fn write(&mut self, buf: &[u8]) -> Result<(), Self::Error> {
                    for &byte in buf {
                        let _ = Spi::<$Instance>::transfer_byte_async(byte).await?;
                    }
                    Ok(())
                }

                async fn transfer(
                    &mut self,
                    read: &mut [u8],
                    write: &[u8],
                ) -> Result<(), Self::Error> {
                    let len = read.len().max(write.len());
                    for i in 0..len {
                        let tx = write.get(i).copied().unwrap_or(0x00);
                        let rx = Spi::<$Instance>::transfer_byte_async(tx).await?;
                        if let Some(slot) = read.get_mut(i) {
                            *slot = rx;
                        }
                    }
                    Ok(())
                }

                async fn transfer_in_place(&mut self, buf: &mut [u8]) -> Result<(), Self::Error> {
                    for slot in buf.iter_mut() {
                        *slot = Spi::<$Instance>::transfer_byte_async(*slot).await?;
                    }
                    Ok(())
                }

                async fn flush(&mut self) -> Result<(), Self::Error> {
                    let spi = Spi::<$Instance>::regs();
                    while spi.sr().read().txctr().bits() != 0 {}
                    Ok(())
                }
            }
        };
    }

    spi_async_impl!(Spi0, pac::Spi0, spi0_pushr, SPI0_WAKER, pac::Interrupt::SPI0);
    #[cfg(feature = "mk20d7")]
    spi_async_impl!(Spi1, pac::Spi1, spi1_pushr, SPI1_WAKER, pac::Interrupt::SPI1);
}

#[cfg(feature = "async")]
pub use async_impl::on_spi0_interrupt;
#[cfg(all(feature = "async", feature = "mk20d7"))]
pub use async_impl::on_spi1_interrupt;
