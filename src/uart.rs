use core::marker::PhantomData;

use crate::clocks::Clocks;
use crate::gpio::{Uart0TxPin, Uart0RxPin, Uart1TxPin, Uart1RxPin, Uart2TxPin, Uart2RxPin};
use crate::pac;
use crate::time::Hertz;

// ----- Configuration -----

/// UART serial port configuration.
pub struct Config {
    pub baudrate: Hertz,
    pub parity: Parity,
    pub word_length: WordLength,
}

impl Config {
    /// Create a new configuration with the given baud rate and 8-N-1 defaults.
    pub fn new(baudrate: Hertz) -> Self {
        Config {
            baudrate,
            parity: Parity::None,
            word_length: WordLength::Bits8,
        }
    }

    /// Set parity mode.
    pub fn parity(mut self, parity: Parity) -> Self {
        self.parity = parity;
        self
    }

    /// Set word length.
    pub fn word_length(mut self, word_length: WordLength) -> Self {
        self.word_length = word_length;
        self
    }
}

/// Parity setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parity {
    None,
    Even,
    Odd,
}

/// Word length setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WordLength {
    Bits8,
    Bits9,
}

/// Hardware flow control / RS-485 transceiver mode (`UARTx_MODEM`, RM §43.3.14).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FlowControl {
    /// No hardware flow control.
    None,
    /// Standard RTS/CTS hardware flow control (`TXCTSE=1, RXRTSE=1`).
    RtsCts,
    /// RS-485 Driver Enable on RTS (`TXRTSE=1, TXRTSPOL=active_high`).
    Rs485 { active_high: bool },
}

/// IrDA transmitter narrow pulse width (`UARTx_IR[TNP]`, RM §43.3.15).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum IrdaPulseWidth {
    /// 3/16 of a bit period (`TNP = 0b00`).
    Div3_16 = 0,
    /// 1/16 of a bit period (`TNP = 0b01`).
    Div1_16 = 1,
    /// 1/32 of a bit period (`TNP = 0b10`).
    Div1_32 = 2,
    /// 1/4 of a bit period (`TNP = 0b11`).
    Div1_4 = 3,
}

/// ISO-7816 SmartCard transfer protocol (`UART0_C7816[TTYPE]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Iso7816Protocol {
    /// Character-oriented protocol `T=0`.
    T0,
    /// Block-oriented protocol `T=1`.
    T1,
}

/// ISO-7816 SmartCard configuration (`UART0` only, RM §43.3.23).
#[derive(Clone, Copy, Debug)]
pub struct Iso7816Config {
    pub protocol: Iso7816Protocol,
    /// Detect initial character / ATR (`C7816[INIT]`).
    pub init_detect: bool,
    /// Automatically generate NACK on parity/error in T=0 (`C7816[ANACK]`).
    pub auto_nack: bool,
    /// Generate NACK on overrun (`C7816[ONACK]`).
    pub overrun_nack: bool,
    /// Wait Parameter (`WP7816T0` / `WP7816T1`).
    pub wait_param: u8,
    /// Wait-and-guard-time (`WN7816`).
    pub guard_band: u8,
}

impl Iso7816Config {
    /// Default ISO-7816 T=0 configuration with ATR detection and auto-NACK.
    pub fn t0() -> Self {
        Self {
            protocol: Iso7816Protocol::T0,
            init_detect: true,
            auto_nack: true,
            overrun_nack: true,
            wait_param: 10,
            guard_band: 0,
        }
    }
}

// ----- Error -----

/// UART communication error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    Overrun,
    Framing,
    Parity,
    Noise,
}

impl embedded_hal_nb::serial::Error for Error {
    fn kind(&self) -> embedded_hal_nb::serial::ErrorKind {
        match self {
            Error::Overrun => embedded_hal_nb::serial::ErrorKind::Overrun,
            Error::Framing => embedded_hal_nb::serial::ErrorKind::FrameFormat,
            Error::Parity => embedded_hal_nb::serial::ErrorKind::Parity,
            Error::Noise => embedded_hal_nb::serial::ErrorKind::Noise,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Overrun => write!(f, "overrun"),
            Error::Framing => write!(f, "framing error"),
            Error::Parity => write!(f, "parity error"),
            Error::Noise => write!(f, "noise detected"),
        }
    }
}

impl core::error::Error for Error {}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

// ----- Instance Abstraction -----

mod sealed {
    pub trait UartInstance {
        type Pac;
        fn ptr() -> *const crate::pac::uart0::RegisterBlock;
        fn enable_clock(sim: &crate::pac::Sim);
        /// Reconstruct the PAC peripheral (unsound if aliased).
        unsafe fn steal_pac() -> Self::Pac;
        /// DMAMUX source for UART TX.
        fn dma_source_tx() -> crate::dma::DmaSource;
        /// DMAMUX source for UART RX.
        fn dma_source_rx() -> crate::dma::DmaSource;
    }
}

/// Marker type for UART0.
pub struct Uart0;
/// Marker type for UART1.
pub struct Uart1;
/// Marker type for UART2.
pub struct Uart2;

impl sealed::UartInstance for Uart0 {
    type Pac = pac::Uart0;
    fn ptr() -> *const pac::uart0::RegisterBlock {
        pac::Uart0::PTR
    }
    fn enable_clock(sim: &pac::Sim) {
        sim.scgc4().modify(|_, w| w.uart0().enabled());
    }
    unsafe fn steal_pac() -> pac::Uart0 {
        pac::Uart0::steal()
    }
    fn dma_source_tx() -> crate::dma::DmaSource {
        crate::dma::DmaSource::UART0_TX
    }
    fn dma_source_rx() -> crate::dma::DmaSource {
        crate::dma::DmaSource::UART0_RX
    }
}

impl sealed::UartInstance for Uart1 {
    type Pac = pac::Uart1;
    fn ptr() -> *const pac::uart0::RegisterBlock {
        // Safety: UART1 and UART0 have identical register layouts through offset
        // 0x16 (rcfifo). The HAL only accesses registers within this range.
        pac::Uart1::PTR as *const pac::uart0::RegisterBlock
    }
    fn enable_clock(sim: &pac::Sim) {
        sim.scgc4().modify(|_, w| w.uart1().enabled());
    }
    unsafe fn steal_pac() -> pac::Uart1 {
        pac::Uart1::steal()
    }
    fn dma_source_tx() -> crate::dma::DmaSource {
        crate::dma::DmaSource::UART1_TX
    }
    fn dma_source_rx() -> crate::dma::DmaSource {
        crate::dma::DmaSource::UART1_RX
    }
}

impl sealed::UartInstance for Uart2 {
    type Pac = pac::Uart2;
    fn ptr() -> *const pac::uart0::RegisterBlock {
        // Safety: UART2 and UART0 have identical register layouts through offset
        // 0x16 (rcfifo). The HAL only accesses registers within this range.
        pac::Uart2::PTR as *const pac::uart0::RegisterBlock
    }
    fn enable_clock(sim: &pac::Sim) {
        sim.scgc4().modify(|_, w| w.uart2().enabled());
    }
    unsafe fn steal_pac() -> pac::Uart2 {
        pac::Uart2::steal()
    }
    fn dma_source_tx() -> crate::dma::DmaSource {
        crate::dma::DmaSource::UART2_TX
    }
    fn dma_source_rx() -> crate::dma::DmaSource {
        crate::dma::DmaSource::UART2_RX
    }
}

fn regs<UART: sealed::UartInstance>() -> &'static pac::uart0::RegisterBlock {
    // SAFETY: UartInstance::ptr() returns a valid register block pointer.
    unsafe { &*UART::ptr() }
}

// ----- Driver Types -----

/// UART serial driver (combined TX + RX).
pub struct Serial<UART> {
    _uart: PhantomData<UART>,
}

/// UART transmit half.
pub struct Tx<UART> {
    _uart: PhantomData<UART>,
}

/// UART receive half.
pub struct Rx<UART> {
    _uart: PhantomData<UART>,
}

// ----- Baud Rate Calculation -----

/// Calculate SBR and BRFA for the target baud rate.
///
/// `baud = module_clk / (16 * (SBR + BRFA/32))`
pub fn calc_baud(module_clk: u32, baudrate: u32) -> (u16, u8) {
    // sbr32 = (2 * module_clk + baudrate / 2) / baudrate, the rounded
    // module_clk * 2 / baudrate. With module_clk = q * baudrate + r that is
    // 2q + (2r + baudrate / 2) / baudrate: 32-bit math, no 64-bit divide, and
    // no overflow for any module_clk.
    let q = module_clk / baudrate;
    let r = module_clk % baudrate;
    let sbr32 = 2 * q + (2 * r + baudrate / 2) / baudrate;
    let sbr = (sbr32 / 32).clamp(1, 0x1FFF) as u16;
    let brfa = (sbr32 % 32) as u8;
    (sbr, brfa)
}

// ----- Initialization -----

impl<UART: sealed::UartInstance> Serial<UART> {
    fn init(config: Config, module_clk: u32) -> Self {
        let uart = regs::<UART>();
        let (sbr, brfa) = calc_baud(module_clk, config.baudrate.to_raw());

        // Disable TX and RX during configuration
        // SAFETY: Writing 0 disables all C2 features (TX, RX, interrupts).
        uart.c2().write(|w| unsafe { w.bits(0) });

        // Baud rate fine adjust
        // SAFETY: brfa is a 5-bit field; calc_baud returns a value mod 32.
        uart.c4().write(|w| unsafe { w.brfa().bits(brfa) });

        // Word length and parity
        uart.c1().write(|w| {
            let w = match config.word_length {
                WordLength::Bits8 if config.parity != Parity::None => w.m().data9(),
                WordLength::Bits8 => w.m().data8(),
                WordLength::Bits9 => w.m().data9(),
            };
            match config.parity {
                Parity::None => w.pe().disabled(),
                Parity::Even => w.pe().enabled().pt().even(),
                Parity::Odd => w.pe().enabled().pt().odd(),
            }
        });

        // Baud rate divisor (BDL write latches the pair)
        // SAFETY: sbr is clamped to 0x1FFF by calc_baud. BDH.SBR is 5-bit
        // (high bits), BDL.SBR is 8-bit (low bits).
        uart.bdh().write(|w| unsafe { w.sbr().bits((sbr >> 8) as u8) });
        uart.bdl().write(|w| unsafe { w.sbr().bits(sbr as u8) });

        // Enable FIFO (harmless on depth-1 UARTs)
        uart.pfifo().modify(|_, w| w.txfe().enabled().rxfe().enabled());

        // Flush FIFOs
        uart.cfifo().write(|w| w.txflush().flush().rxflush().flush());

        // TX watermark = 0, RX watermark = 1
        // SAFETY: TWFIFO/RWFIFO are 8-bit registers accepting any u8 value.
        uart.twfifo().write(|w| unsafe { w.bits(0) });
        uart.rwfifo().write(|w| unsafe { w.bits(1) });

        // Enable TX and RX
        uart.c2().write(|w| w.te().enabled().re().enabled());

        Serial { _uart: PhantomData }
    }

    /// Split into independent TX and RX halves.
    pub fn split(self) -> (Tx<UART>, Rx<UART>) {
        (Tx { _uart: PhantomData }, Rx { _uart: PhantomData })
    }

    /// Recombine TX and RX halves.
    pub fn join(_tx: Tx<UART>, _rx: Rx<UART>) -> Self {
        Serial { _uart: PhantomData }
    }

    /// Return the data register address for DMA configuration.
    pub fn data_dma_addr() -> u32 {
        UART::ptr() as u32 + 0x07 // D register offset
    }

    /// Start a DMA-backed write transfer.
    ///
    /// Configures the DMA channel to transmit `buf.len()` bytes via DMA.
    /// The UART's TDMAS bit enables hardware DMA TX requests.
    ///
    /// Returns a [`DmaTransfer`](crate::dma::DmaTransfer) handle. Call
    /// [`wait()`](crate::dma::DmaTransfer::wait) to block until complete.
    pub fn write_dma<'a, const CH: u8>(
        &'a mut self,
        buf: &'a [u8],
        ch: &'a mut crate::dma::DmaChannel<CH>,
    ) -> crate::dma::DmaTransfer<'a, CH> {
        let uart = regs::<UART>();

        // Configure DMA: memory → UART D register
        unsafe {
            ch.configure_peripheral_write(
                buf.as_ptr(),
                Self::data_dma_addr(),
                crate::dma::TransferSize::Bits8,
                buf.len() as u16,
            );
        }

        ch.set_source(UART::dma_source_tx());

        // Enable DMA TX requests: C5.TDMAS=1, C2.TIE=1
        uart.c5().modify(|_, w| w.tdmas().dma());
        uart.c2().modify(|_, w| w.tie().enabled());

        ch.enable_request();

        crate::dma::DmaTransfer { channel: ch }
    }

    /// Start a DMA-backed read transfer.
    ///
    /// Configures the DMA channel to receive `buf.len()` bytes via DMA.
    /// The UART's RDMAS bit enables hardware DMA RX requests.
    ///
    /// Returns a [`DmaTransfer`](crate::dma::DmaTransfer) handle. Call
    /// [`wait()`](crate::dma::DmaTransfer::wait) to block until complete.
    pub fn read_dma<'a, const CH: u8>(
        &'a mut self,
        buf: &'a mut [u8],
        ch: &'a mut crate::dma::DmaChannel<CH>,
    ) -> crate::dma::DmaTransfer<'a, CH> {
        let uart = regs::<UART>();

        // Configure DMA: UART D register → memory
        unsafe {
            ch.configure_peripheral_read(
                Self::data_dma_addr(),
                buf.as_mut_ptr(),
                crate::dma::TransferSize::Bits8,
                buf.len() as u16,
            );
        }

        ch.set_source(UART::dma_source_rx());

        // Enable DMA RX requests: C5.RDMAS=1, C2.RIE=1
        uart.c5().modify(|_, w| w.rdmas().dma());
        uart.c2().modify(|_, w| w.rie().enabled());

        ch.enable_request();

        crate::dma::DmaTransfer { channel: ch }
    }

    /// Disable UART DMA requests (clears C5.TDMAS/RDMAS and C2.TIE/RIE).
    /// Call after DMA transfer completes to prevent spurious activations.
    pub fn disable_dma_requests(&mut self) {
        let uart = regs::<UART>();
        uart.c5().modify(|_, w| w.tdmas().interrupt().rdmas().interrupt());
        uart.c2().modify(|_, w| w.tie().disabled().rie().disabled());
    }

    /// Wait for transmitter to finish shifting out the last byte.
    /// Call after DMA write to ensure data is fully on the wire.
    pub fn wait_tx_complete(&self) {
        let uart = regs::<UART>();
        while uart.s1().read().tc().is_active() {}
    }

    // --- Hardware flow control, RS-485, 9-bit, LIN/Break, IrDA, Loopback ---

    /// Configure RTS/CTS flow control or RS-485 driver-enable mode (`MODEM`).
    pub fn set_flow_control(&mut self, fc: FlowControl) {
        let uart = regs::<UART>();
        match fc {
            FlowControl::None => {
                uart.modem().write(|w| {
                    w.txctse()
                        .clear_bit()
                        .rxrtse()
                        .clear_bit()
                        .txrtse()
                        .clear_bit()
                        .txrtspol()
                        .clear_bit()
                });
            }
            FlowControl::RtsCts => {
                uart.modem().write(|w| {
                    w.txctse()
                        .set_bit()
                        .rxrtse()
                        .set_bit()
                        .txrtse()
                        .clear_bit()
                        .txrtspol()
                        .clear_bit()
                });
            }
            FlowControl::Rs485 { active_high } => {
                uart.modem().write(|w| {
                    w.txctse()
                        .clear_bit()
                        .rxrtse()
                        .clear_bit()
                        .txrtse()
                        .set_bit()
                        .txrtspol()
                        .bit(active_high)
                });
            }
        }
    }

    /// Read current flow-control / RS-485 mode (`MODEM`).
    pub fn flow_control(&self) -> FlowControl {
        let m = regs::<UART>().modem().read();
        if m.txrtse().bit_is_set() {
            FlowControl::Rs485 {
                active_high: m.txrtspol().bit_is_set(),
            }
        } else if m.txctse().bit_is_set() || m.rxrtse().bit_is_set() {
            FlowControl::RtsCts
        } else {
            FlowControl::None
        }
    }

    /// Enable or disable internal TX→RX loopback (`C1[LOOPS]=1, C1[RSRC]=0`).
    ///
    /// Useful for self-testing UART frames, 9-bit mode, and break detection
    /// without external wiring.
    pub fn set_loopback(&mut self, enabled: bool) {
        regs::<UART>()
            .c1()
            .modify(|_, w| w.loops().bit(enabled).rsrc().clear_bit());
    }

    /// Configure TX and RX signal polarity inversion (`C3[TXINV]`, `S2[RXINV]`).
    pub fn set_polarity(&mut self, tx_invert: bool, rx_invert: bool) {
        let uart = regs::<UART>();
        uart.c3().modify(|_, w| w.txinv().bit(tx_invert));
        // Preserve S2 config bits while clearing w1c flags safely (bits 7,6 are w1c)
        let cur = uart.s2().read().bits() & !0xC0;
        let next = if rx_invert { cur | (1 << 4) } else { cur & !(1 << 4) };
        uart.s2().write(|w| unsafe { w.bits(next) });
    }

    /// Queue a single break character (`C2[SBK]` 1 → 0 pulse).
    pub fn send_break(&mut self) {
        let uart = regs::<UART>();
        uart.c2().modify(|_, w| w.sbk().set_bit());
        uart.c2().modify(|_, w| w.sbk().clear_bit());
    }

    /// Configure LIN break detection (`S2[LBKDE]`) and 13-bit break transmit length (`S2[BRK13]`).
    pub fn configure_lin_break(&mut self, detect_11bit: bool, tx_13bit: bool) {
        let uart = regs::<UART>();
        let mut val = uart.s2().read().bits() & !0xC6;
        if detect_11bit {
            val |= 1 << 1;
        }
        if tx_13bit {
            val |= 1 << 2;
        }
        // Also clear LBKDIF (bit 7, w1c)
        uart.s2().write(|w| unsafe { w.bits(val | (1 << 7)) });
    }

    /// Returns `true` if a LIN break was detected (`S2[LBKDIF]`).
    pub fn lin_break_detected(&self) -> bool {
        regs::<UART>().s2().read().lbkdif().bit_is_set()
    }

    /// Clear the LIN break detection flag (`S2[LBKDIF]`, w1c).
    pub fn clear_lin_break(&mut self) {
        let uart = regs::<UART>();
        let cur = uart.s2().read().bits() & !0xC0;
        uart.s2().write(|w| unsafe { w.bits(cur | (1 << 7)) });
    }

    /// Returns `true` if the receiver detected an idle line (`S1[IDLE]`).
    pub fn idle_detected(&self) -> bool {
        regs::<UART>().s1().read().idle().bit_is_set()
    }

    /// Clear `S1[IDLE]` (and any pending RX status flags) by reading `S1` then `D`.
    pub fn clear_idle(&mut self) {
        let uart = regs::<UART>();
        let _ = uart.s1().read();
        let _ = uart.d().read();
    }

    /// Write a 9-bit word (`0..=0x1FF`, requires `WordLength::Bits9` with `Parity::None`).
    pub fn write_9bit(&mut self, word: u16) -> nb::Result<(), Error> {
        let uart = regs::<UART>();
        if uart.s1().read().tdre().is_full() {
            return Err(nb::Error::WouldBlock);
        }
        uart.c3().modify(|_, w| w.t8().bit((word & 0x100) != 0));
        uart.d().write(|w| unsafe { w.bits((word & 0xFF) as u8) });
        Ok(())
    }

    /// Read a 9-bit word (`0..=0x1FF`, reading `C3[R8]` before `D`).
    pub fn read_9bit(&mut self) -> nb::Result<u16, Error> {
        let uart = regs::<UART>();
        let s1 = uart.s1().read();
        if let Some(error) = rx_error_from_status(&s1) {
            let _ = uart.d().read();
            return Err(nb::Error::Other(error));
        }
        if s1.rdrf().is_empty() {
            return Err(nb::Error::WouldBlock);
        }
        let bit8 = if uart.c3().read().r8().bit_is_set() {
            0x100u16
        } else {
            0
        };
        let low = uart.d().read().rt().bits() as u16;
        Ok(bit8 | low)
    }

    /// Configure IrDA infrared pulse modulation (`UARTx_IR`).
    pub fn configure_irda(&mut self, enabled: bool, pulse: IrdaPulseWidth) {
        regs::<UART>()
            .ir()
            .write(|w| unsafe { w.iren().bit(enabled).tnp().bits(pulse as u8) });
    }

    /// Returns `true` if IrDA modulation (`IR[IREN]`) is enabled.
    pub fn irda_enabled(&self) -> bool {
        regs::<UART>().ir().read().iren().bit_is_set()
    }

    /// Enable or disable individual `UARTx_ERR` interrupt sources (`C3[ORIE/NEIE/FEIE/PEIE]`).
    pub fn set_error_interrupts(
        &mut self,
        overrun: bool,
        noise: bool,
        framing: bool,
        parity: bool,
    ) {
        regs::<UART>().c3().modify(|_, w| {
            w.orie()
                .bit(overrun)
                .neie()
                .bit(noise)
                .feie()
                .bit(framing)
                .peie()
                .bit(parity)
        });
    }

    /// Release the UART peripheral, returning the PAC type.
    ///
    /// Disables the transmitter and receiver before releasing.
    /// Pins are not returned since they were consumed during construction;
    /// reconfigure them via the GPIO port after release.
    ///
    /// # Safety
    ///
    /// The caller must ensure no other code holds a reference to this
    /// peripheral's registers (e.g., via split TX/RX halves).
    pub unsafe fn release(self) -> UART::Pac {
        let uart = regs::<UART>();
        // Disable TX and RX
        uart.c2().write(|w| w.te().disabled().re().disabled());
        UART::steal_pac()
    }
}

impl Serial<Uart0> {
    /// Configure ISO-7816 SmartCard mode on `UART0` (RM §43.3.23).
    pub fn configure_iso7816(&mut self, cfg: Iso7816Config) {
        let u0 = unsafe { &*pac::Uart0::PTR };
        // Disable TX/RX while changing ISO-7816 mode
        let c2_saved = u0.c2().read().bits();
        u0.c2().write(|w| unsafe { w.bits(0) });

        u0.wn7816().write(|w| unsafe { w.bits(cfg.guard_band) });
        match cfg.protocol {
            Iso7816Protocol::T0 => {
                u0.uart0_wp7816t0().write(|w| unsafe { w.bits(cfg.wait_param) });
            }
            Iso7816Protocol::T1 => {
                u0.uart0_wp7816t1().write(|w| unsafe { w.bits(cfg.wait_param) });
            }
        }
        u0.c7816().write(|w| {
            w.iso_7816e()
                .set_bit()
                .ttype()
                .bit(matches!(cfg.protocol, Iso7816Protocol::T1))
                .init()
                .bit(cfg.init_detect)
                .anack()
                .bit(cfg.auto_nack)
                .onack()
                .bit(cfg.overrun_nack)
        });
        u0.c2().write(|w| unsafe { w.bits(c2_saved) });
    }

    /// Disable ISO-7816 SmartCard mode on `UART0`.
    pub fn disable_iso7816(&mut self) {
        let u0 = unsafe { &*pac::Uart0::PTR };
        u0.c7816().write(|w| unsafe { w.bits(0) });
    }

    /// Returns `true` if ISO-7816 mode (`C7816[ISO_7816E]`) is enabled on `UART0`.
    pub fn iso7816_enabled(&self) -> bool {
        unsafe { &*pac::Uart0::PTR }
            .c7816()
            .read()
            .iso_7816e()
            .bit_is_set()
    }

    /// Read raw `UART0_IS7816` status flags.
    pub fn iso7816_status(&self) -> u8 {
        unsafe { &*pac::Uart0::PTR }.is7816().read().bits()
    }

    /// Clear `UART0_IS7816` status flags (w1c).
    pub fn clear_iso7816_status(&mut self, mask: u8) {
        unsafe { &*pac::Uart0::PTR }
            .is7816()
            .write(|w| unsafe { w.bits(mask) });
    }

    /// Configure CEA709.1-B / LON mode on `UART0` (`UART0_C6`, `mk20d5` only, RM §43.3.31).
    #[cfg(feature = "mk20d5")]
    pub fn configure_lon(
        &mut self,
        enabled: bool,
        tx_mode: bool,
        collision_enable: bool,
        collision_polarity_high: bool,
    ) {
        let u0 = unsafe { &*pac::Uart0::PTR };
        u0.c6().write(|w| {
            w.en709()
                .bit(enabled)
                .tx709()
                .bit(tx_mode)
                .ce()
                .bit(collision_enable)
                .cp()
                .bit(collision_polarity_high)
        });
    }

    /// Returns `true` if CEA709.1-B / LON mode (`C6[EN709]`) is enabled on `UART0` (`mk20d5` only).
    #[cfg(feature = "mk20d5")]
    pub fn lon_enabled(&self) -> bool {
        unsafe { &*pac::Uart0::PTR }
            .c6()
            .read()
            .en709()
            .bit_is_set()
    }
}

impl<UART: sealed::UartInstance> Tx<UART> {
    /// Write a 9-bit word (`0..=0x1FF`, requires `WordLength::Bits9` with `Parity::None`).
    pub fn write_9bit(&mut self, word: u16) -> nb::Result<(), Error> {
        let uart = regs::<UART>();
        if uart.s1().read().tdre().is_full() {
            return Err(nb::Error::WouldBlock);
        }
        uart.c3().modify(|_, w| w.t8().bit((word & 0x100) != 0));
        uart.d().write(|w| unsafe { w.bits((word & 0xFF) as u8) });
        Ok(())
    }
}

impl<UART: sealed::UartInstance> Rx<UART> {
    /// Read a 9-bit word (`0..=0x1FF`, reading `C3[R8]` before `D`).
    pub fn read_9bit(&mut self) -> nb::Result<u16, Error> {
        let uart = regs::<UART>();
        let s1 = uart.s1().read();
        if let Some(error) = rx_error_from_status(&s1) {
            let _ = uart.d().read();
            return Err(nb::Error::Other(error));
        }
        if s1.rdrf().is_empty() {
            return Err(nb::Error::WouldBlock);
        }
        let bit8 = if uart.c3().read().r8().bit_is_set() {
            0x100u16
        } else {
            0
        };
        let low = uart.d().read().rt().bits() as u16;
        Ok(bit8 | low)
    }
}

// ----- Non-blocking helpers -----

fn rx_error_from_status(s1: &pac::uart0::s1::R) -> Option<Error> {
    if s1.or().is_overrun() {
        Some(Error::Overrun)
    } else if s1.fe().is_error() {
        Some(Error::Framing)
    } else if s1.nf().is_noise() {
        Some(Error::Noise)
    } else if s1.pf().is_error() {
        Some(Error::Parity)
    } else {
        None
    }
}

fn nb_read<UART: sealed::UartInstance>() -> nb::Result<u8, Error> {
    let uart = regs::<UART>();
    let s1 = uart.s1().read();

    // Check error flags (reading S1 then D clears them)
    if let Some(err) = rx_error_from_status(&s1) {
        let _ = uart.d().read();
        return Err(nb::Error::Other(err));
    }

    if s1.rdrf().is_empty() {
        return Err(nb::Error::WouldBlock);
    }

    Ok(uart.d().read().rt().bits())
}

fn nb_write<UART: sealed::UartInstance>(byte: u8) -> nb::Result<(), Error> {
    let uart = regs::<UART>();
    if uart.s1().read().tdre().is_full() {
        return Err(nb::Error::WouldBlock);
    }
    // SAFETY: D is an 8-bit data register; byte is u8.
    uart.d().write(|w| unsafe { w.bits(byte) });
    Ok(())
}

fn nb_flush<UART: sealed::UartInstance>() -> nb::Result<(), Error> {
    let uart = regs::<UART>();
    if uart.s1().read().tc().is_active() {
        return Err(nb::Error::WouldBlock);
    }
    Ok(())
}

// ----- embedded_hal_nb::serial impls -----

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::ErrorType for Serial<UART> {
    type Error = Error;
}

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::Read<u8> for Serial<UART> {
    fn read(&mut self) -> nb::Result<u8, Self::Error> {
        nb_read::<UART>()
    }
}

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::Write<u8> for Serial<UART> {
    fn write(&mut self, byte: u8) -> nb::Result<(), Self::Error> {
        nb_write::<UART>(byte)
    }
    fn flush(&mut self) -> nb::Result<(), Self::Error> {
        nb_flush::<UART>()
    }
}

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::ErrorType for Tx<UART> {
    type Error = Error;
}

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::Write<u8> for Tx<UART> {
    fn write(&mut self, byte: u8) -> nb::Result<(), Self::Error> {
        nb_write::<UART>(byte)
    }
    fn flush(&mut self) -> nb::Result<(), Self::Error> {
        nb_flush::<UART>()
    }
}

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::ErrorType for Rx<UART> {
    type Error = Error;
}

impl<UART: sealed::UartInstance> embedded_hal_nb::serial::Read<u8> for Rx<UART> {
    fn read(&mut self) -> nb::Result<u8, Self::Error> {
        nb_read::<UART>()
    }
}

// ----- embedded_io impls -----

impl<UART: sealed::UartInstance> embedded_io::ErrorType for Serial<UART> {
    type Error = Error;
}

impl<UART: sealed::UartInstance> embedded_io::Read for Serial<UART> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        buf[0] = nb::block!(nb_read::<UART>())?;
        let mut count = 1;
        while count < buf.len() {
            match nb_read::<UART>() {
                Ok(byte) => {
                    buf[count] = byte;
                    count += 1;
                }
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => return Err(e),
            }
        }
        Ok(count)
    }
}

impl<UART: sealed::UartInstance> embedded_io::Write for Serial<UART> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        nb::block!(nb_write::<UART>(buf[0]))?;
        let mut count = 1;
        while count < buf.len() {
            match nb_write::<UART>(buf[count]) {
                Ok(()) => count += 1,
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => return Err(e),
            }
        }
        Ok(count)
    }
    fn flush(&mut self) -> Result<(), Self::Error> {
        nb::block!(nb_flush::<UART>())?;
        Ok(())
    }
}

impl<UART: sealed::UartInstance> embedded_io::ErrorType for Tx<UART> {
    type Error = Error;
}

impl<UART: sealed::UartInstance> embedded_io::Write for Tx<UART> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        nb::block!(nb_write::<UART>(buf[0]))?;
        let mut count = 1;
        while count < buf.len() {
            match nb_write::<UART>(buf[count]) {
                Ok(()) => count += 1,
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => return Err(e),
            }
        }
        Ok(count)
    }
    fn flush(&mut self) -> Result<(), Self::Error> {
        nb::block!(nb_flush::<UART>())?;
        Ok(())
    }
}

impl<UART: sealed::UartInstance> embedded_io::ErrorType for Rx<UART> {
    type Error = Error;
}

impl<UART: sealed::UartInstance> embedded_io::Read for Rx<UART> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        buf[0] = nb::block!(nb_read::<UART>())?;
        let mut count = 1;
        while count < buf.len() {
            match nb_read::<UART>() {
                Ok(byte) => {
                    buf[count] = byte;
                    count += 1;
                }
                Err(nb::Error::WouldBlock) => break,
                Err(nb::Error::Other(e)) => return Err(e),
            }
        }
        Ok(count)
    }
}

// ----- Extension Trait -----

/// Extension trait for creating UART serial ports from PAC peripherals.
///
/// Pin types are constrained by marker traits (e.g., [`Uart0TxPin`]) to
/// ensure only valid pin assignments compile. See `gpio.rs` for the
/// complete pin-peripheral mapping.
pub trait UartExt<TX, RX>: Sized {
    type Instance: sealed::UartInstance;

    fn serial(
        self,
        _tx: TX,
        _rx: RX,
        config: Config,
        clocks: &Clocks,
        sim: &pac::Sim,
    ) -> Serial<Self::Instance>;
}

macro_rules! uart_ext_impl {
    ($PacType:ty, $Instance:ty, $TxPin:ident, $RxPin:ident, $clock_method:ident) => {
        impl<TX: $TxPin, RX: $RxPin> UartExt<TX, RX> for $PacType {
            type Instance = $Instance;

            fn serial(
                self,
                _tx: TX,
                _rx: RX,
                config: Config,
                clocks: &Clocks,
                sim: &pac::Sim,
            ) -> Serial<$Instance> {
                <$Instance as sealed::UartInstance>::enable_clock(sim);
                Serial::<$Instance>::init(config, clocks.$clock_method().to_raw())
            }
        }
    };
}

uart_ext_impl!(pac::Uart0, Uart0, Uart0TxPin, Uart0RxPin, core_clk);
uart_ext_impl!(pac::Uart1, Uart1, Uart1TxPin, Uart1RxPin, core_clk);
uart_ext_impl!(pac::Uart2, Uart2, Uart2TxPin, Uart2RxPin, bus_clk);

// ----- Async support -----

#[cfg(feature = "async")]
mod async_impl {
    //! Async support assumes a single-executor, single-core environment.
    //! Each UART instance has separate TX and RX wakers — one task may
    //! read and one task may write concurrently on the same UART.

    use super::*;
    use embassy_sync::waitqueue::AtomicWaker;

    struct UartWakers {
        rx: AtomicWaker,
        tx: AtomicWaker,
    }

    static UART0_WAKERS: UartWakers = UartWakers {
        rx: AtomicWaker::new(),
        tx: AtomicWaker::new(),
    };
    static UART1_WAKERS: UartWakers = UartWakers {
        rx: AtomicWaker::new(),
        tx: AtomicWaker::new(),
    };
    static UART2_WAKERS: UartWakers = UartWakers {
        rx: AtomicWaker::new(),
        tx: AtomicWaker::new(),
    };

    fn wakers_for(ptr: *const pac::uart0::RegisterBlock) -> &'static UartWakers {
        let addr = ptr as usize;
        if addr == pac::Uart0::PTR as usize {
            &UART0_WAKERS
        } else if addr == pac::Uart1::PTR as usize {
            &UART1_WAKERS
        } else {
            &UART2_WAKERS
        }
    }

    fn on_uart_rx_tx_interrupt<UART: sealed::UartInstance>() {
        let uart = regs::<UART>();
        let s1 = uart.s1().read();
        let wakers = wakers_for(UART::ptr());

        // Wake RX task if data available or error (when not in RX DMA mode).
        // Disable RIE to prevent a level-triggered IRQ storm before the task reads D.
        if (s1.rdrf().is_full()
            || s1.or().is_overrun()
            || s1.fe().is_error()
            || s1.nf().is_noise()
            || s1.pf().is_error())
            && !uart.c5().read().rdmas().bit_is_set()
        {
            uart.c2().modify(|_, w| w.rie().disabled());
            wakers.rx.wake();
        }
        // Wake TX task if transmit buffer empty
        if s1.tdre().is_empty() {
            // Disable TIE to prevent repeated firing until re-enabled
            uart.c2().modify(|_, w| w.tie().disabled());
            wakers.tx.wake();
        }
        // Wake TX task if transmit complete (for flush)
        if s1.tc().is_complete() {
            uart.c2().modify(|_, w| w.tcie().disabled());
            wakers.tx.wake();
        }
    }

    /// Call from the `UART0_RX_TX` interrupt handler.
    pub fn on_uart0_rx_tx_interrupt() {
        on_uart_rx_tx_interrupt::<Uart0>();
    }

    /// Call from the `UART1_RX_TX` interrupt handler.
    pub fn on_uart1_rx_tx_interrupt() {
        on_uart_rx_tx_interrupt::<Uart1>();
    }

    /// Call from the `UART2_RX_TX` interrupt handler.
    pub fn on_uart2_rx_tx_interrupt() {
        on_uart_rx_tx_interrupt::<Uart2>();
    }

    fn on_uart_err_interrupt<UART: sealed::UartInstance>() {
        let uart = regs::<UART>();
        // Disable error interrupts to prevent IRQ storm while waking the RX task
        // to read S1+D and observe the Error variant.
        uart.c3().modify(|_, w| {
            w.orie()
                .clear_bit()
                .neie()
                .clear_bit()
                .feie()
                .clear_bit()
                .peie()
                .clear_bit()
        });
        wakers_for(UART::ptr()).rx.wake();
    }

    /// Call from the `UART0_ERR` interrupt handler.
    pub fn on_uart0_err_interrupt() {
        on_uart_err_interrupt::<Uart0>();
    }

    /// Call from the `UART1_ERR` interrupt handler.
    pub fn on_uart1_err_interrupt() {
        on_uart_err_interrupt::<Uart1>();
    }

    /// Call from the `UART2_ERR` interrupt handler.
    pub fn on_uart2_err_interrupt() {
        on_uart_err_interrupt::<Uart2>();
    }

    // Note: embedded_io_async re-exports embedded_io::ErrorType,
    // so the existing impls (outside this module) already satisfy the requirement.

    // --- embedded_io_async::Read for Rx ---

    impl<UART: sealed::UartInstance> embedded_io_async::Read for Rx<UART> {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            if buf.is_empty() {
                return Ok::<usize, Error>(0);
            }
            let wakers = wakers_for(UART::ptr());
            let uart = regs::<UART>();
            let result = core::future::poll_fn(|cx| {
                wakers.rx.register(cx.waker());
                match nb_read::<UART>() {
                    Ok(byte) => core::task::Poll::Ready(Ok(byte)),
                    Err(nb::Error::WouldBlock) => {
                        uart.c2().modify(|_, w| w.rie().enabled());
                        core::task::Poll::Pending
                    }
                    Err(nb::Error::Other(e)) => core::task::Poll::Ready(Err(e)),
                }
            })
            .await;
            uart.c2().modify(|_, w| w.rie().disabled());
            match result {
                Ok(byte) => {
                    buf[0] = byte;
                    // Drain any additional available bytes without blocking
                    let mut count = 1;
                    while count < buf.len() {
                        match nb_read::<UART>() {
                            Ok(byte) => {
                                buf[count] = byte;
                                count += 1;
                            }
                            Err(_) => break,
                        }
                    }
                    Ok(count)
                }
                Err(e) => Err(e),
            }
        }
    }

    // --- embedded_io_async::Write for Tx ---

    impl<UART: sealed::UartInstance> embedded_io_async::Write for Tx<UART> {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            if buf.is_empty() {
                return Ok::<usize, Error>(0);
            }
            let wakers = wakers_for(UART::ptr());
            let uart = regs::<UART>();
            // Write first byte (may need to wait for TDRE)
            core::future::poll_fn(|cx| {
                wakers.tx.register(cx.waker());
                match nb_write::<UART>(buf[0]) {
                    Ok(()) => core::task::Poll::Ready(Ok(())),
                    Err(nb::Error::WouldBlock) => {
                        uart.c2().modify(|_, w| w.tie().enabled());
                        core::task::Poll::Pending
                    }
                    Err(nb::Error::Other(e)) => core::task::Poll::Ready(Err(e)),
                }
            })
            .await?;
            // Try to write remaining bytes without blocking
            let mut count = 1;
            while count < buf.len() {
                match nb_write::<UART>(buf[count]) {
                    Ok(()) => count += 1,
                    Err(_) => break,
                }
            }
            Ok(count)
        }

        async fn flush(&mut self) -> Result<(), Self::Error> {
            let wakers = wakers_for(UART::ptr());
            let uart = regs::<UART>();
            core::future::poll_fn(|cx| {
                wakers.tx.register(cx.waker());
                match nb_flush::<UART>() {
                    Ok(()) => core::task::Poll::Ready(Ok(())),
                    Err(nb::Error::WouldBlock) => {
                        uart.c2().modify(|_, w| w.tcie().enabled());
                        core::task::Poll::Pending
                    }
                    Err(nb::Error::Other(e)) => core::task::Poll::Ready(Err(e)),
                }
            })
            .await
        }
    }

    // --- embedded_io_async::Read/Write for Serial ---

    impl<UART: sealed::UartInstance> embedded_io_async::Read for Serial<UART> {
        async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
            if buf.is_empty() {
                return Ok::<usize, Error>(0);
            }
            let wakers = wakers_for(UART::ptr());
            let uart = regs::<UART>();
            let result = core::future::poll_fn(|cx| {
                wakers.rx.register(cx.waker());
                match nb_read::<UART>() {
                    Ok(byte) => core::task::Poll::Ready(Ok(byte)),
                    Err(nb::Error::WouldBlock) => {
                        uart.c2().modify(|_, w| w.rie().enabled());
                        core::task::Poll::Pending
                    }
                    Err(nb::Error::Other(e)) => core::task::Poll::Ready(Err(e)),
                }
            })
            .await;
            uart.c2().modify(|_, w| w.rie().disabled());
            match result {
                Ok(byte) => {
                    buf[0] = byte;
                    let mut count = 1;
                    while count < buf.len() {
                        match nb_read::<UART>() {
                            Ok(byte) => {
                                buf[count] = byte;
                                count += 1;
                            }
                            Err(_) => break,
                        }
                    }
                    Ok(count)
                }
                Err(e) => Err(e),
            }
        }
    }

    impl<UART: sealed::UartInstance> embedded_io_async::Write for Serial<UART> {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            if buf.is_empty() {
                return Ok(0);
            }
            let wakers = wakers_for(UART::ptr());
            let uart = regs::<UART>();
            core::future::poll_fn(|cx| {
                wakers.tx.register(cx.waker());
                match nb_write::<UART>(buf[0]) {
                    Ok(()) => core::task::Poll::Ready(Ok(())),
                    Err(nb::Error::WouldBlock) => {
                        uart.c2().modify(|_, w| w.tie().enabled());
                        core::task::Poll::Pending
                    }
                    Err(nb::Error::Other(e)) => core::task::Poll::Ready(Err(e)),
                }
            })
            .await?;
            let mut count = 1;
            while count < buf.len() {
                match nb_write::<UART>(buf[count]) {
                    Ok(()) => count += 1,
                    Err(_) => break,
                }
            }
            Ok(count)
        }

        async fn flush(&mut self) -> Result<(), Self::Error> {
            let wakers = wakers_for(UART::ptr());
            let uart = regs::<UART>();
            core::future::poll_fn(|cx| {
                wakers.tx.register(cx.waker());
                match nb_flush::<UART>() {
                    Ok(()) => core::task::Poll::Ready(Ok(())),
                    Err(nb::Error::WouldBlock) => {
                        uart.c2().modify(|_, w| w.tcie().enabled());
                        core::task::Poll::Pending
                    }
                    Err(nb::Error::Other(e)) => core::task::Poll::Ready(Err(e)),
                }
            })
            .await
        }
    }
}

#[cfg(feature = "async")]
pub use async_impl::{
    on_uart0_err_interrupt, on_uart0_rx_tx_interrupt, on_uart1_err_interrupt,
    on_uart1_rx_tx_interrupt, on_uart2_err_interrupt, on_uart2_rx_tx_interrupt,
};
