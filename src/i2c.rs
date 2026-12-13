use core::marker::PhantomData;

use crate::clocks::Clocks;
use crate::gpio::{I2c0SclPin, I2c0SdaPin};
#[cfg(feature = "mk20d7")]
use crate::gpio::{I2c1SclPin, I2c1SdaPin};
use crate::pac;
use crate::time::Hertz;

use embedded_hal::i2c::{ErrorKind, ErrorType, NoAcknowledgeSource, Operation, SevenBitAddress};

// ----- Configuration -----

/// I2C bus configuration.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub frequency: Hertz,
    /// Programmable input glitch filter width in bus clock cycles (`0..=31`, default `2`).
    pub glitch_filter: u8,
}

impl Config {
    /// Create a new configuration with the given SCL frequency and 2-cycle glitch filter.
    pub fn new(frequency: Hertz) -> Self {
        Config {
            frequency,
            glitch_filter: 2,
        }
    }

    /// Set the `I2Cx_FLT[FLT]` glitch filter width (`0..=31` bus clock cycles; `0` disables).
    pub fn glitch_filter(mut self, cycles: u8) -> Self {
        self.glitch_filter = cycles.min(31);
        self
    }
}

/// SMBus timeout counter clock source (`I2Cx_SMB[TCKSEL]`, RM §44.3.9).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SmbusClock {
    /// Bus clock divided by 64 (`TCKSEL = 0`, reset default).
    BusDiv64,
    /// Bus clock (`TCKSEL = 1`).
    BusClock,
}

/// SMBus timeout and alert configuration (`I2Cx_SMB`, `SLTH`, `SLTL`, `A2`).
#[derive(Clone, Copy, Debug)]
pub struct SmbusConfig {
    /// 16-bit SCL low timeout counter value (`SLTH:SLTL`; `0` disables timeout).
    pub timeout: u16,
    /// Timeout counter clock source (`TCKSEL`).
    pub clock: SmbusClock,
    /// Fast NACK/ACK enable (`SMB[FACK]`).
    pub fast_ack: bool,
    /// SMBus alert response address (`0x0C`) matching enable (`SMB[ALERTEN]`).
    pub alert_response: bool,
    /// Optional 7-bit secondary I2C address (`A2` + `SMB[SIICAEN]`).
    pub secondary_addr: Option<u8>,
}

impl SmbusConfig {
    /// Create a basic SMBus configuration with the given 16-bit timeout value.
    pub fn new(timeout: u16) -> Self {
        Self {
            timeout,
            clock: SmbusClock::BusDiv64,
            fast_ack: false,
            alert_response: false,
            secondary_addr: None,
        }
    }
}

/// I2C slave address format (7-bit or 10-bit via `C2[ADEXT]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SlaveAddress {
    /// Standard 7-bit address (`0x00..=0x7F`, written to `A1[AD]`).
    Bits7(u8),
    /// Extended 10-bit address (`0x000..=0x3FF`, split across `C2[AD]` and `A1[AD]` with `C2[ADEXT]=1`).
    Bits10(u16),
}

/// Configuration for [`I2cSlave`].
#[derive(Clone, Copy, Debug)]
pub struct SlaveConfig {
    pub address: SlaveAddress,
    /// Enable General Call (`0x00`) address matching (`C2[GCAEN]`).
    pub general_call: bool,
    /// Optional upper 7-bit address for hardware range matching (`C2[RMEN]` + `RA`).
    pub range_address: Option<u8>,
    /// Input glitch filter width in bus cycles (`0..=31`, default `2`).
    pub glitch_filter: u8,
    /// High drive select (`C2[HDRS]`, default `true`).
    pub high_drive: bool,
}

impl SlaveConfig {
    /// Create a slave configuration for a 7-bit or 10-bit address.
    pub fn new(address: SlaveAddress) -> Self {
        Self {
            address,
            general_call: false,
            range_address: None,
            glitch_filter: 2,
            high_drive: true,
        }
    }
}

/// Event returned by [`I2cSlave::poll_event`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SlaveEvent {
    /// Master addressed this slave for a read (slave should call [`I2cSlave::send_byte`]).
    AddressMatchRead,
    /// Master addressed this slave for a write (slave is now receiving bytes).
    AddressMatchWrite,
    /// Slave received a data byte from the master.
    RxData(u8),
    /// Master ACKed the previous transmitted byte; slave may call [`I2cSlave::send_byte`].
    TxReady,
    /// Master NACKed the last transmitted byte; slave switched back to RX idle.
    TxNack,
}

// ----- Error -----

/// I2C communication error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Arbitration was lost during communication.
    ArbitrationLoss,
    /// Slave did not acknowledge its address.
    AddressNack,
    /// Slave did not acknowledge a data byte.
    DataNack,
}

impl embedded_hal::i2c::Error for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::ArbitrationLoss => ErrorKind::ArbitrationLoss,
            Error::AddressNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Error::DataNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
        }
    }
}

// ----- Instance Abstraction -----

mod sealed {
    pub trait I2cInstance {
        type Pac;
        fn ptr() -> *const crate::pac::i2c0::RegisterBlock;
        fn enable_clock(sim: &crate::pac::Sim);
        /// Reconstruct the PAC peripheral (unsound if aliased).
        unsafe fn steal_pac() -> Self::Pac;
    }
}

/// Marker type for I2C0.
pub struct I2c0;

impl sealed::I2cInstance for I2c0 {
    type Pac = pac::I2c0;
    fn ptr() -> *const pac::i2c0::RegisterBlock {
        pac::I2c0::PTR
    }
    fn enable_clock(sim: &pac::Sim) {
        sim.scgc4().modify(|_, w| w.i2c0().enabled());
    }
    unsafe fn steal_pac() -> pac::I2c0 {
        pac::I2c0::steal()
    }
}

/// Marker type for I2C1 (mk20d7 only).
#[cfg(feature = "mk20d7")]
pub struct I2c1;

#[cfg(feature = "mk20d7")]
impl sealed::I2cInstance for I2c1 {
    type Pac = pac::I2c1;
    fn ptr() -> *const pac::i2c0::RegisterBlock {
        // SAFETY: I2C1 and I2C0 have identical register layouts. The HAL
        // only accesses registers defined in the i2c0 RegisterBlock.
        pac::I2c1::PTR as *const pac::i2c0::RegisterBlock
    }
    fn enable_clock(sim: &pac::Sim) {
        sim.scgc4().modify(|_, w| w.i2c1().enabled());
    }
    unsafe fn steal_pac() -> pac::I2c1 {
        pac::I2c1::steal()
    }
}

fn regs<I2C: sealed::I2cInstance>() -> &'static pac::i2c0::RegisterBlock {
    // SAFETY: I2cInstance::ptr() returns a valid register block pointer.
    unsafe { &*I2C::ptr() }
}

// ----- Driver Type -----

/// I2C master driver.
pub struct I2c<I2C> {
    _i2c: PhantomData<I2C>,
}

/// I2C slave driver (`A1`, `C2[ADEXT/GCAEN/RMEN]`, `RA`, `S[IAAS/SRW]`).
pub struct I2cSlave<I2C> {
    _i2c: PhantomData<I2C>,
}

// ----- Baud Rate Calculation -----

/// ICR divider table (K20 ref manual Table 46-41 / K20P64M72SF1RM).
/// Index = ICR field value (0-63), value = SCL clock divider.
pub const ICR_DIVIDERS: [u16; 64] = [
    20, 22, 24, 26, 28, 30, 34, 40,
    28, 32, 36, 40, 44, 48, 56, 68,
    48, 56, 64, 72, 80, 88, 104, 128,
    80, 96, 112, 128, 144, 160, 192, 240,
    160, 192, 224, 256, 288, 320, 384, 480,
    320, 384, 448, 512, 576, 640, 768, 960,
    640, 768, 896, 1024, 1152, 1280, 1536, 1920,
    1280, 1536, 1792, 2048, 2304, 2560, 3072, 3840,
];

pub const MULT_VALUES: [u16; 3] = [1, 2, 4];

/// Select ICR and MULT for the closest SCL frequency not exceeding `target`.
///
/// `SCL_freq = bus_clk / (MULT × ICR_divider[ICR])`
pub fn calc_frequency(bus_clk: u32, target: u32) -> (u8, u8) {
    let mut best_icr: u8 = 0;
    let mut best_mult: u8 = 0;
    let mut best_freq: u32 = 0;

    for (mult_idx, &mult) in MULT_VALUES.iter().enumerate() {
        for (icr_idx, &divider) in ICR_DIVIDERS.iter().enumerate() {
            let freq = bus_clk / (mult as u32 * divider as u32);
            if freq <= target && freq > best_freq {
                best_freq = freq;
                best_icr = icr_idx as u8;
                best_mult = mult_idx as u8;
            }
        }
    }

    (best_icr, best_mult)
}

// ----- Initialization -----

impl<I2C: sealed::I2cInstance> I2c<I2C> {
    fn init(config: Config, bus_clk: u32) -> Self {
        let i2c = regs::<I2C>();
        let (icr, mult) = calc_frequency(bus_clk, config.frequency.to_raw());

        // Disable I2C during configuration
        i2c.c1().write(|w| w.iicen()._0());

        // Set frequency divider
        i2c.f().write(|w| {
            // SAFETY: icr is a 6-bit field (0-63); calc_frequency returns valid indices.
            let w = unsafe { w.icr().bits(icr) };
            match mult {
                0 => w.mult()._00(),
                1 => w.mult()._01(),
                _ => w.mult()._10(),
            }
        });

        // Configurable bus-clock glitch filter and high drive for open-drain pins.
        i2c.flt().write(|w| unsafe { w.flt().bits(config.glitch_filter & 0x1F) });
        i2c.c2().modify(|_, w| w.hdrs().set_bit());
        // Clear pending status flags (w1c — use write, not modify)
        i2c.s().write(|w| w.iicif()._1().arbl()._1());

        // Enable I2C (slave mode initially; master mode set on START)
        i2c.c1().write(|w| w.iicen()._1());

        I2c { _i2c: PhantomData }
    }
}

// ----- Protocol Helpers -----

impl<I2C: sealed::I2cInstance> I2c<I2C> {
    /// Poll for transfer complete and check for arbitration loss.
    ///
    /// Busy-waits with no timeout — assumes the I2C hardware completes
    /// each byte transfer. Use the async variant for non-blocking operation.
    fn wait_transfer(&self) -> Result<(), Error> {
        let i2c = regs::<I2C>();
        loop {
            let s = i2c.s().read();
            if s.iicif().is_1() {
                if s.arbl().is_1() {
                    i2c.s().write(|w| w.arbl()._1().iicif()._1());
                    return Err(Error::ArbitrationLoss);
                }
                i2c.s().write(|w| w.iicif()._1());
                return Ok(());
            }
        }
    }

    /// Generate START condition and send address byte.
    fn start(&self, addr: u8, read: bool) -> Result<(), Error> {
        let i2c = regs::<I2C>();

        // Wait for bus idle (no timeout — bus should be free after STOP).
        while i2c.s().read().busy().is_1() {}

        // MST 0→1 generates START; set TX for address byte
        i2c.c1().write(|w| w.iicen()._1().mst()._1().tx()._1());

        // Send address byte (7-bit address + R/W bit)
        let addr_byte = (addr << 1) | if read { 1 } else { 0 };
        // SAFETY: data is an 8-bit field; addr_byte is u8. This same rationale
        // applies to all I2C data register writes in this module.
        i2c.d().write(|w| unsafe { w.data().bits(addr_byte) });

        self.wait_transfer()?;

        if i2c.s().read().rxak().is_1() {
            return Err(Error::AddressNack);
        }
        Ok(())
    }

    /// Generate REPEATED START condition and send address byte.
    fn repeated_start(&self, addr: u8, read: bool) -> Result<(), Error> {
        let i2c = regs::<I2C>();

        // RSTA generates repeated START; keep IICEN, MST, TX
        i2c.c1().write(|w| {
            w.iicen()._1().mst()._1().tx()._1().rsta().set_bit()
        });

        let addr_byte = (addr << 1) | if read { 1 } else { 0 };
        i2c.d().write(|w| unsafe { w.data().bits(addr_byte) });

        self.wait_transfer()?;

        if i2c.s().read().rxak().is_1() {
            return Err(Error::AddressNack);
        }
        Ok(())
    }

    // --- Glitch filter, SMBus, and 10-bit addressing ---

    /// Set the programmable input glitch filter (`FLT[FLT]`, `0..=31` bus clock cycles).
    pub fn set_glitch_filter(&mut self, cycles: u8) {
        regs::<I2C>()
            .flt()
            .modify(|_, w| unsafe { w.flt().bits(cycles & 0x1F) });
    }

    /// Read the configured glitch filter width (`FLT[FLT]`).
    pub fn glitch_filter(&self) -> u8 {
        regs::<I2C>().flt().read().flt().bits()
    }

    /// Configure SMBus timeout (`SLTH`/`SLTL`), clock source (`TCKSEL`), fast ACK (`FACK`),
    /// alert response (`ALERTEN`), and optional secondary slave address (`A2`/`SIICAEN`).
    pub fn configure_smbus(&mut self, cfg: SmbusConfig) {
        let i2c = regs::<I2C>();
        i2c.slth()
            .write(|w| unsafe { w.sslt().bits((cfg.timeout >> 8) as u8) });
        i2c.sltl()
            .write(|w| unsafe { w.sslt().bits((cfg.timeout & 0xFF) as u8) });
        if let Some(addr2) = cfg.secondary_addr {
            i2c.a2().write(|w| unsafe { w.sad().bits(addr2 & 0x7F) });
        }
        // Clear w1c flags (SLTF, SHTF2) by writing 1 while setting config bits.
        i2c.smb().write(|w| {
            w.fack()
                .bit(cfg.fast_ack)
                .alerten()
                .bit(cfg.alert_response)
                .siicaen()
                .bit(cfg.secondary_addr.is_some())
                .tcksel()
                .bit(matches!(cfg.clock, SmbusClock::BusClock))
                .sltf()
                .set_bit()
                .shtf2()
                .set_bit()
        });
    }

    /// Read the 16-bit SMBus SCL low timeout threshold (`SLTH:SLTL`).
    pub fn smbus_timeout(&self) -> u16 {
        let i2c = regs::<I2C>();
        ((i2c.slth().read().sslt().bits() as u16) << 8)
            | (i2c.sltl().read().sslt().bits() as u16)
    }

    /// Returns `true` if the SMBus SCL low timeout flag (`SMB[SLTF]`) is set.
    pub fn smbus_scl_low_timeout(&self) -> bool {
        regs::<I2C>().smb().read().sltf().bit_is_set()
    }

    /// Clear `SMB[SLTF]` (w1c) without clearing `SHTF2`.
    pub fn clear_smbus_scl_low_timeout(&mut self) {
        let i2c = regs::<I2C>();
        let cur = i2c.smb().read().bits();
        // Bit 3 = SLTF (w1c), Bit 1 = SHTF2 (w1c): preserve config bits, write 1 only to SLTF
        i2c.smb()
            .write(|w| unsafe { w.bits((cur & !0x0A) | (1 << 3)) });
    }

    /// Returns `true` if the SMBus SDA low timeout flag (`SMB[SHTF2]`) is set.
    pub fn smbus_sda_low_timeout(&self) -> bool {
        regs::<I2C>().smb().read().shtf2().bit_is_set()
    }

    /// Clear `SMB[SHTF2]` (w1c) without clearing `SLTF`.
    pub fn clear_smbus_sda_low_timeout(&mut self) {
        let i2c = regs::<I2C>();
        let cur = i2c.smb().read().bits();
        i2c.smb()
            .write(|w| unsafe { w.bits((cur & !0x0A) | (1 << 1)) });
    }

    /// Enable or disable the SMBus SDA low timeout interrupt (`SMB[SHTF2IE]`).
    pub fn set_smbus_sda_low_interrupt(&mut self, enabled: bool) {
        let i2c = regs::<I2C>();
        let cur = i2c.smb().read().bits() & !0x0A;
        let next = if enabled { cur | 1 } else { cur & !1 };
        i2c.smb().write(|w| unsafe { w.bits(next) });
    }

    /// Send START + 10-bit header byte (`11110xx0`) + lower 8-bit address byte.
    fn start_10bit_write(&self, addr: u16) -> Result<(), Error> {
        let i2c = regs::<I2C>();
        while i2c.s().read().busy().is_1() {}
        i2c.c1().write(|w| w.iicen()._1().mst()._1().tx()._1());
        let hdr = 0xF0u8 | (((addr >> 7) & 0x06) as u8);
        i2c.d().write(|w| unsafe { w.data().bits(hdr) });
        self.wait_transfer()?;
        if i2c.s().read().rxak().is_1() {
            return Err(Error::AddressNack);
        }
        i2c.d().write(|w| unsafe { w.data().bits((addr & 0xFF) as u8) });
        self.wait_transfer()?;
        if i2c.s().read().rxak().is_1() {
            return Err(Error::AddressNack);
        }
        Ok(())
    }

    /// Write `bytes` to a 10-bit addressed I2C slave (`addr` in `0..=0x3FF`).
    pub fn write_10bit(&mut self, addr: u16, bytes: &[u8]) -> Result<(), Error> {
        let res = (|| {
            self.start_10bit_write(addr)?;
            self.write_bytes(bytes)
        })();
        self.stop();
        res
    }

    /// Read `buf.len()` bytes from a 10-bit addressed I2C slave (`addr` in `0..=0x3FF`).
    pub fn read_10bit(&mut self, addr: u16, buf: &mut [u8]) -> Result<(), Error> {
        let res = (|| {
            self.start_10bit_write(addr)?;
            let i2c = regs::<I2C>();
            i2c.c1()
                .write(|w| w.iicen()._1().mst()._1().tx()._1().rsta().set_bit());
            let hdr_r = 0xF1u8 | (((addr >> 7) & 0x06) as u8);
            i2c.d().write(|w| unsafe { w.data().bits(hdr_r) });
            self.wait_transfer()?;
            if i2c.s().read().rxak().is_1() {
                return Err(Error::AddressNack);
            }
            if buf.is_empty() {
                return Ok(());
            }
            let len = buf.len();
            if len == 1 {
                i2c.c1()
                    .write(|w| w.iicen()._1().mst()._1().tx()._0().txak()._1());
            } else {
                i2c.c1()
                    .write(|w| w.iicen()._1().mst()._1().tx()._0().txak()._0());
            }
            let _ = i2c.d().read(); // dummy read starts clocking byte 0
            for i in 0..len {
                self.wait_transfer()?;
                if i + 2 == len {
                    i2c.c1()
                        .write(|w| w.iicen()._1().mst()._1().tx()._0().txak()._1());
                } else if i + 1 == len {
                    i2c.c1().write(|w| w.iicen()._1().mst()._0().tx()._0());
                }
                buf[i] = i2c.d().read().data().bits();
            }
            Ok(())
        })();
        if res.is_err() || buf.is_empty() {
            self.stop();
        }
        res
    }

    /// Write `tx` then repeated-START read `rx` from a 10-bit addressed I2C slave.
    pub fn write_read_10bit(
        &mut self,
        addr: u16,
        tx: &[u8],
        rx: &mut [u8],
    ) -> Result<(), Error> {
        let res = (|| {
            self.start_10bit_write(addr)?;
            self.write_bytes(tx)?;
            if rx.is_empty() {
                return Ok(());
            }
            let i2c = regs::<I2C>();
            i2c.c1()
                .write(|w| w.iicen()._1().mst()._1().tx()._1().rsta().set_bit());
            let hdr_r = 0xF1u8 | (((addr >> 7) & 0x06) as u8);
            i2c.d().write(|w| unsafe { w.data().bits(hdr_r) });
            self.wait_transfer()?;
            if i2c.s().read().rxak().is_1() {
                return Err(Error::AddressNack);
            }
            let len = rx.len();
            if len == 1 {
                i2c.c1()
                    .write(|w| w.iicen()._1().mst()._1().tx()._0().txak()._1());
            } else {
                i2c.c1()
                    .write(|w| w.iicen()._1().mst()._1().tx()._0().txak()._0());
            }
            let _ = i2c.d().read();
            for i in 0..len {
                self.wait_transfer()?;
                if i + 2 == len {
                    i2c.c1()
                        .write(|w| w.iicen()._1().mst()._1().tx()._0().txak()._1());
                } else if i + 1 == len {
                    i2c.c1().write(|w| w.iicen()._1().mst()._0().tx()._0());
                }
                rx[i] = i2c.d().read().data().bits();
            }
            Ok(())
        })();
        if res.is_err() || rx.is_empty() {
            self.stop();
        }
        res
    }

    /// Generate STOP condition (MST 1→0).
    fn stop(&self) {
        let i2c = regs::<I2C>();
        i2c.c1().write(|w| w.iicen()._1());
    }

    /// Write data bytes in master transmit mode.
    fn write_bytes(&self, bytes: &[u8]) -> Result<(), Error> {
        let i2c = regs::<I2C>();

        for &byte in bytes {
            i2c.d().write(|w| unsafe { w.data().bits(byte) });
            self.wait_transfer()?;
            if i2c.s().read().rxak().is_1() {
                return Err(Error::DataNack);
            }
        }

        Ok(())
    }

    /// Read bytes across consecutive Read operations in master receive mode.
    ///
    /// Handles ACK/NACK sequencing per the Kinetis I2C protocol:
    /// - ACK all bytes except the last in the group
    /// - NACK the last byte to tell the slave to release SDA
    /// - If `generate_stop`: clear MST before reading last byte (STOP)
    /// - If not: switch to TX before reading last byte (for upcoming RSTA)
    fn read_group(&self, ops: &mut [Operation<'_>], generate_stop: bool) -> Result<(), Error> {
        let i2c = regs::<I2C>();

        // Count total bytes across all Read operations in this group
        let total: usize = ops
            .iter()
            .map(|op| match op {
                Operation::Read(buf) => buf.len(),
                _ => 0,
            })
            .sum();

        if total == 0 {
            if generate_stop {
                self.stop();
            }
            return Ok(());
        }

        // Switch to RX mode with initial ACK/NACK setting
        if total == 1 {
            // Single byte: NACK immediately
            i2c.c1()
                .write(|w| w.iicen()._1().mst()._1().txak()._1());
        } else {
            // Multiple bytes: ACK first
            i2c.c1().write(|w| w.iicen()._1().mst()._1());
        }

        // Dummy read to trigger first receive
        let _ = i2c.d().read();

        let mut global = 0usize;
        for op in ops.iter_mut() {
            if let Operation::Read(buf) = op {
                for byte in buf.iter_mut() {
                    self.wait_transfer()?;

                    // Set NACK for the upcoming last byte's receive
                    if total > 1 && global == total - 2 {
                        i2c.c1()
                            .write(|w| w.iicen()._1().mst()._1().txak()._1());
                    }

                    // For the last byte: prevent another receive after reading D
                    if global == total - 1 {
                        if generate_stop {
                            // Clear MST → STOP; reading D won't trigger another receive
                            self.stop();
                        } else {
                            // Switch to TX → reading D won't trigger another receive;
                            // stays in master mode for upcoming RSTA
                            i2c.c1()
                                .write(|w| w.iicen()._1().mst()._1().tx()._1());
                        }
                    }

                    *byte = i2c.d().read().data().bits();
                    global += 1;
                }
            }
        }

        Ok(())
    }
}

// ----- Transaction Implementation -----

impl<I2C: sealed::I2cInstance> I2c<I2C> {
    /// Execute a transaction, grouping consecutive same-direction operations.
    ///
    /// Per the embedded-hal contract:
    /// - Adjacent operations of the same type are sent without SR or SP between them
    /// - Adjacent operations of different types get SR + SAD+R/W between them
    /// - SP is sent after the last operation
    fn do_transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Error> {
        let mut i = 0;

        while i < operations.len() {
            let is_read = matches!(operations[i], Operation::Read(_));

            // Find end of consecutive same-direction operations
            let mut group_end = i + 1;
            while group_end < operations.len()
                && matches!(operations[group_end], Operation::Read(_)) == is_read
            {
                group_end += 1;
            }

            let is_last_group = group_end == operations.len();

            // START or REPEATED START + address
            if i == 0 {
                self.start(address, is_read)?;
            } else {
                self.repeated_start(address, is_read)?;
            }

            if is_read {
                self.read_group(&mut operations[i..group_end], is_last_group)?;
            } else {
                for op in &operations[i..group_end] {
                    if let Operation::Write(bytes) = op {
                        self.write_bytes(bytes)?;
                    }
                }
                if is_last_group {
                    self.stop();
                }
            }

            i = group_end;
        }

        Ok(())
    }
}

// ----- embedded_hal::i2c impls -----

impl<I2C: sealed::I2cInstance> ErrorType for I2c<I2C> {
    type Error = Error;
}

impl<I2C: sealed::I2cInstance> embedded_hal::i2c::I2c<SevenBitAddress> for I2c<I2C> {
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        if operations.is_empty() {
            return Ok(());
        }

        let result = self.do_transaction(address, operations);

        if result.is_err() {
            // Ensure bus is released on error
            self.stop();
        }

        result
    }
}

impl<I2C: sealed::I2cInstance> I2c<I2C> {
    /// Release the I2C peripheral, returning the PAC type.
    ///
    /// Disables the I2C module before releasing.
    /// Pins are not returned since they were consumed during construction.
    ///
    /// # Safety
    ///
    /// The caller must ensure no other code holds a reference to this
    /// peripheral's registers.
    pub unsafe fn release(self) -> I2C::Pac {
        let i2c = regs::<I2C>();
        // Disable I2C
        i2c.c1().write(|w| w.iicen()._0());
        I2C::steal_pac()
    }
}

// ----- Extension Trait -----

/// Extension trait for creating I2C drivers from PAC I2C peripherals.
///
/// Pin types are constrained by marker traits (e.g., [`I2c0SclPin`]) to
/// ensure only valid pin assignments compile.
pub trait I2cExt<SCL, SDA>: Sized {
    type Instance: sealed::I2cInstance;

    fn i2c(
        self,
        _scl: SCL,
        _sda: SDA,
        config: Config,
        clocks: &Clocks,
        sim: &pac::Sim,
    ) -> I2c<Self::Instance>;
}

impl<SCL: I2c0SclPin, SDA: I2c0SdaPin> I2cExt<SCL, SDA> for pac::I2c0 {
    type Instance = I2c0;

    fn i2c(
        self,
        _scl: SCL,
        _sda: SDA,
        config: Config,
        clocks: &Clocks,
        sim: &pac::Sim,
    ) -> I2c<I2c0> {
        <I2c0 as sealed::I2cInstance>::enable_clock(sim);
        I2c::<I2c0>::init(config, clocks.bus_clk().to_raw())
    }
}

#[cfg(feature = "mk20d7")]
impl<SCL: I2c1SclPin, SDA: I2c1SdaPin> I2cExt<SCL, SDA> for pac::I2c1 {
    type Instance = I2c1;

    fn i2c(
        self,
        _scl: SCL,
        _sda: SDA,
        config: Config,
        clocks: &Clocks,
        sim: &pac::Sim,
    ) -> I2c<I2c1> {
        <I2c1 as sealed::I2cInstance>::enable_clock(sim);
        I2c::<I2c1>::init(config, clocks.bus_clk().to_raw())
    }
}

// ----- I2C Slave Mode -----

impl<I2C: sealed::I2cInstance> I2cSlave<I2C> {
    fn init(config: SlaveConfig) -> Self {
        let i2c = regs::<I2C>();
        i2c.c1().write(|w| w.iicen()._0());

        let (ad_low, ad_high, adext) = match config.address {
            SlaveAddress::Bits7(a) => (a & 0x7F, 0u8, false),
            SlaveAddress::Bits10(a) => ((a & 0x7F) as u8, ((a >> 7) & 0x07) as u8, true),
        };
        i2c.a1().write(|w| unsafe { w.ad().bits(ad_low) });
        if let Some(ra) = config.range_address {
            i2c.ra().write(|w| unsafe { w.rad().bits(ra & 0x7F) });
        }
        i2c.c2().write(|w| unsafe {
            w.gcaen()
                .bit(config.general_call)
                .adext()
                .bit(adext)
                .hdrs()
                .bit(config.high_drive)
                .rmen()
                .bit(config.range_address.is_some())
                .ad()
                .bits(ad_high)
        });
        i2c.flt()
            .write(|w| unsafe { w.flt().bits(config.glitch_filter & 0x1F) });
        i2c.s().write(|w| w.iicif()._1().arbl()._1());
        i2c.c1().write(|w| w.iicen()._1());
        I2cSlave { _i2c: PhantomData }
    }

    /// Read back the configured 7-bit or 10-bit slave address (`A1[AD]` + `C2[ADEXT/AD]`).
    pub fn configured_address(&self) -> SlaveAddress {
        let i2c = regs::<I2C>();
        let low = i2c.a1().read().ad().bits();
        let c2 = i2c.c2().read();
        if c2.adext().bit_is_set() {
            SlaveAddress::Bits10(((c2.ad().bits() as u16) << 7) | (low as u16))
        } else {
            SlaveAddress::Bits7(low)
        }
    }

    /// Enable or disable General Call (`0x00`) address matching (`C2[GCAEN]`).
    pub fn set_general_call(&mut self, enabled: bool) {
        regs::<I2C>().c2().modify(|_, w| w.gcaen().bit(enabled));
    }

    /// Configure or disable hardware range address matching (`C2[RMEN]`, `RA[RAD]`).
    pub fn set_range_address(&mut self, upper: Option<u8>) {
        let i2c = regs::<I2C>();
        if let Some(ra) = upper {
            i2c.ra().write(|w| unsafe { w.rad().bits(ra & 0x7F) });
        }
        i2c.c2().modify(|_, w| w.rmen().bit(upper.is_some()));
    }

    /// Enable or disable the I2C slave interrupt (`C1[IICIE]`).
    pub fn set_interrupt_enabled(&mut self, enabled: bool) {
        regs::<I2C>().c1().modify(|_, w| w.iicie().bit(enabled));
    }

    /// Control whether the slave ACKs (`true`) or NACKs (`false`) the next received byte (`C1[TXAK]`).
    pub fn set_ack(&mut self, ack: bool) {
        regs::<I2C>().c1().modify(|_, w| w.txak().bit(!ack));
    }

    /// Load a byte into `D` to transmit to the master (call in response to `AddressMatchRead` or `TxReady`).
    pub fn send_byte(&mut self, byte: u8) {
        regs::<I2C>().d().write(|w| unsafe { w.data().bits(byte) });
    }

    /// Poll `S[IICIF]` and process the next slave bus event (per K20 RM §44.4.4).
    pub fn poll_event(&mut self) -> Option<SlaveEvent> {
        let i2c = regs::<I2C>();
        let s = i2c.s().read();
        if s.iicif().is_0() {
            return None;
        }
        // Clear IICIF (and ARBL if set)
        i2c.s().write(|w| w.iicif()._1().arbl()._1());

        if s.iaas().bit_is_set() {
            if s.srw().bit_is_set() {
                // Master wants to read from us -> switch to TX
                i2c.c1().modify(|_, w| w.tx()._1());
                return Some(SlaveEvent::AddressMatchRead);
            } else {
                // Master wants to write to us -> switch to RX + dummy read D
                i2c.c1().modify(|_, w| w.tx()._0().txak()._0());
                let _ = i2c.d().read();
                return Some(SlaveEvent::AddressMatchWrite);
            }
        }

        if i2c.c1().read().tx().bit_is_set() {
            if s.rxak().is_1() {
                // Master NACKed last byte -> return to RX idle and dummy read D
                i2c.c1().modify(|_, w| w.tx()._0());
                let _ = i2c.d().read();
                Some(SlaveEvent::TxNack)
            } else {
                Some(SlaveEvent::TxReady)
            }
        } else {
            let b = i2c.d().read().data().bits();
            Some(SlaveEvent::RxData(b))
        }
    }

    /// Release the I2C peripheral, disabling the module.
    pub unsafe fn release(self) -> I2C::Pac {
        regs::<I2C>().c1().write(|w| w.iicen()._0());
        I2C::steal_pac()
    }
}

/// Extension trait for configuring an I2C peripheral in slave mode.
pub trait I2cSlaveExt<SCL, SDA>: Sized {
    type Instance: sealed::I2cInstance;

    fn i2c_slave(
        self,
        scl: SCL,
        sda: SDA,
        config: SlaveConfig,
        sim: &pac::Sim,
    ) -> I2cSlave<Self::Instance>;
}

impl<SCL: I2c0SclPin, SDA: I2c0SdaPin> I2cSlaveExt<SCL, SDA> for pac::I2c0 {
    type Instance = I2c0;

    fn i2c_slave(
        self,
        _scl: SCL,
        _sda: SDA,
        config: SlaveConfig,
        sim: &pac::Sim,
    ) -> I2cSlave<I2c0> {
        _scl.configure();
        _sda.configure();
        <I2c0 as sealed::I2cInstance>::enable_clock(sim);
        I2cSlave::<I2c0>::init(config)
    }
}

#[cfg(feature = "mk20d7")]
impl<SCL: I2c1SclPin, SDA: I2c1SdaPin> I2cSlaveExt<SCL, SDA> for pac::I2c1 {
    type Instance = I2c1;

    fn i2c_slave(
        self,
        _scl: SCL,
        _sda: SDA,
        config: SlaveConfig,
        sim: &pac::Sim,
    ) -> I2cSlave<I2c1> {
        _scl.configure();
        _sda.configure();
        <I2c1 as sealed::I2cInstance>::enable_clock(sim);
        I2cSlave::<I2c1>::init(config)
    }
}

// ----- Async support -----

#[cfg(feature = "async")]
mod async_impl {
    //! Async support assumes a single-executor, single-core environment.
    //! Each I2C instance has one waker — only one task may use a given
    //! I2C instance at a time.

    use super::*;
    use embassy_sync::waitqueue::AtomicWaker;

    static I2C0_WAKER: AtomicWaker = AtomicWaker::new();
    #[cfg(feature = "mk20d7")]
    static I2C1_WAKER: AtomicWaker = AtomicWaker::new();

    fn waker_for(ptr: *const pac::i2c0::RegisterBlock) -> &'static AtomicWaker {
        if core::ptr::eq(ptr, pac::I2c0::PTR) {
            &I2C0_WAKER
        } else {
            #[cfg(feature = "mk20d7")]
            {
                &I2C1_WAKER
            }
            #[cfg(not(feature = "mk20d7"))]
            {
                unreachable!("unknown I2C peripheral address")
            }
        }
    }

    fn on_i2c_interrupt(
        i2c: &pac::i2c0::RegisterBlock,
        waker: &AtomicWaker,
    ) {
        if i2c.s().read().iicif().is_1() {
            // Disable interrupt to prevent re-triggering.
            // Driver will read status and clear IICIF.
            i2c.c1().modify(|_, w| w.iicie()._0());
            waker.wake();
        }
    }

    /// Call from the `I2C0` interrupt handler.
    pub fn on_i2c0_interrupt() {
        // SAFETY: PTR is a valid pointer to the I2C0 register block.
        on_i2c_interrupt(unsafe { &*pac::I2c0::PTR }, &I2C0_WAKER);
    }

    /// Call from the `I2C1` interrupt handler (mk20d7 only).
    #[cfg(feature = "mk20d7")]
    pub fn on_i2c1_interrupt() {
        // SAFETY: I2C1 has identical register layout to I2C0; the cast is valid.
        on_i2c_interrupt(
            unsafe { &*(pac::I2c1::PTR as *const pac::i2c0::RegisterBlock) },
            &I2C1_WAKER,
        );
    }

    // --- Async protocol helpers ---

    impl<I2C: sealed::I2cInstance> I2c<I2C> {
        /// Async version of wait_transfer: enables IICIE, awaits IICIF, checks ARBL.
        async fn wait_transfer_async(&self) -> Result<(), Error> {
            let i2c = regs::<I2C>();
            let waker = waker_for(I2C::ptr());

            // Enable I2C interrupt
            i2c.c1().modify(|_, w| w.iicie()._1());

            core::future::poll_fn(|cx| {
                waker.register(cx.waker());
                let s = i2c.s().read();
                if s.iicif().is_1() {
                    if s.arbl().is_1() {
                        i2c.s().write(|w| w.arbl()._1().iicif()._1());
                        core::task::Poll::Ready(Err(Error::ArbitrationLoss))
                    } else {
                        i2c.s().write(|w| w.iicif()._1());
                        core::task::Poll::Ready(Ok(()))
                    }
                } else {
                    // Re-enable interrupt (ISR disabled it on spurious wake)
                    i2c.c1().modify(|_, w| w.iicie()._1());
                    core::task::Poll::Pending
                }
            })
            .await
        }

        async fn start_async(&self, addr: u8, read: bool) -> Result<(), Error> {
            let i2c = regs::<I2C>();
            // Spin-wait for bus idle (no interrupt for this, transitions are fast)
            while i2c.s().read().busy().is_1() {}
            i2c.c1().write(|w| w.iicen()._1().mst()._1().tx()._1());
            let addr_byte = (addr << 1) | if read { 1 } else { 0 };
            i2c.d().write(|w| unsafe { w.data().bits(addr_byte) });
            self.wait_transfer_async().await?;
            if i2c.s().read().rxak().is_1() {
                return Err(Error::AddressNack);
            }
            Ok(())
        }

        async fn repeated_start_async(&self, addr: u8, read: bool) -> Result<(), Error> {
            let i2c = regs::<I2C>();
            i2c.c1().write(|w| {
                w.iicen()._1().mst()._1().tx()._1().rsta().set_bit()
            });
            let addr_byte = (addr << 1) | if read { 1 } else { 0 };
            i2c.d().write(|w| unsafe { w.data().bits(addr_byte) });
            self.wait_transfer_async().await?;
            if i2c.s().read().rxak().is_1() {
                return Err(Error::AddressNack);
            }
            Ok(())
        }

        async fn write_bytes_async(&self, bytes: &[u8]) -> Result<(), Error> {
            let i2c = regs::<I2C>();
            for &byte in bytes {
                i2c.d().write(|w| unsafe { w.data().bits(byte) });
                self.wait_transfer_async().await?;
                if i2c.s().read().rxak().is_1() {
                    return Err(Error::DataNack);
                }
            }
            Ok(())
        }

        async fn read_group_async(
            &self,
            ops: &mut [Operation<'_>],
            generate_stop: bool,
        ) -> Result<(), Error> {
            let i2c = regs::<I2C>();

            let total: usize = ops
                .iter()
                .map(|op| match op {
                    Operation::Read(buf) => buf.len(),
                    _ => 0,
                })
                .sum();

            if total == 0 {
                if generate_stop {
                    self.stop();
                }
                return Ok(());
            }

            if total == 1 {
                i2c.c1().write(|w| w.iicen()._1().mst()._1().txak()._1());
            } else {
                i2c.c1().write(|w| w.iicen()._1().mst()._1());
            }

            // Dummy read to trigger first receive
            let _ = i2c.d().read();

            let mut global = 0usize;
            for op in ops.iter_mut() {
                if let Operation::Read(buf) = op {
                    for byte in buf.iter_mut() {
                        self.wait_transfer_async().await?;

                        if total > 1 && global == total - 2 {
                            i2c.c1()
                                .write(|w| w.iicen()._1().mst()._1().txak()._1());
                        }

                        if global == total - 1 {
                            if generate_stop {
                                self.stop();
                            } else {
                                i2c.c1()
                                    .write(|w| w.iicen()._1().mst()._1().tx()._1());
                            }
                        }

                        *byte = i2c.d().read().data().bits();
                        global += 1;
                    }
                }
            }

            Ok(())
        }

        async fn do_transaction_async(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Error> {
            let mut i = 0;

            while i < operations.len() {
                let is_read = matches!(operations[i], Operation::Read(_));

                let mut group_end = i + 1;
                while group_end < operations.len()
                    && matches!(operations[group_end], Operation::Read(_)) == is_read
                {
                    group_end += 1;
                }

                let is_last_group = group_end == operations.len();

                if i == 0 {
                    self.start_async(address, is_read).await?;
                } else {
                    self.repeated_start_async(address, is_read).await?;
                }

                if is_read {
                    self.read_group_async(&mut operations[i..group_end], is_last_group)
                        .await?;
                } else {
                    for op in &operations[i..group_end] {
                        if let Operation::Write(bytes) = op {
                            self.write_bytes_async(bytes).await?;
                        }
                    }
                    if is_last_group {
                        self.stop();
                    }
                }

                i = group_end;
            }

            Ok(())
        }
    }

    // --- embedded_hal_async::i2c::I2c ---

    impl<I2C: sealed::I2cInstance> embedded_hal_async::i2c::I2c<SevenBitAddress> for I2c<I2C> {
        async fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            if operations.is_empty() {
                return Ok(());
            }

            let result = self.do_transaction_async(address, operations).await;

            if result.is_err() {
                self.stop();
            }

            result
        }
    }
}

#[cfg(feature = "async")]
pub use async_impl::on_i2c0_interrupt;
#[cfg(all(feature = "async", feature = "mk20d7"))]
pub use async_impl::on_i2c1_interrupt;
