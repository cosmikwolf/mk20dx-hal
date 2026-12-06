//! Embassy full-speed USB device driver for USB0.
//!
//! Install [`on_interrupt`] in the USB0 vector. The driver owns USB0 for the
//! lifetime of the firmware. Use 64-byte EP0 packets and the default 16
//! endpoint numbers for RMK composite devices.

use super::*;
use core::{cell::RefCell, future::poll_fn, task::Poll};
use cortex_m::{interrupt, peripheral::NVIC};
use driver::{Direction, EndpointAllocError, EndpointError, EndpointInfo, Event, Unsupported};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver as driver;

fn ep0_in() -> EndpointAddress {
    EndpointAddress::from_parts(0, UsbDirection::In)
}

fn ep0_out() -> EndpointAddress {
    EndpointAddress::from_parts(0, UsbDirection::Out)
}

static USB: interrupt::Mutex<RefCell<Option<State>>> = interrupt::Mutex::new(RefCell::new(None));
static BUS_WAKER: AtomicWaker = AtomicWaker::new();
static CONTROL_WAKER: AtomicWaker = AtomicWaker::new();
static ENDPOINT_WAKERS: [AtomicWaker; NUM_ENDPOINTS] =
    [const { AtomicWaker::new() }; NUM_ENDPOINTS];

fn with_state<R>(f: impl FnOnce(&mut State) -> R) -> R {
    interrupt::free(|cs| f(USB.borrow(cs).borrow_mut().as_mut().unwrap()))
}

struct State {
    usb: UsbBus,
    enabled: u16,
    epoch: [u32; NUM_ENDPOINTS],
    setup: Option<[u8; 8]>,
    control_in_pending: bool,
    pending_address: Option<u8>,
    power: bool,
    reset: bool,
    suspended: bool,
    reported_suspend: bool,
    active: bool,
}

impl State {
    fn invalidate_control(&mut self) {
        self.epoch[0] = self.epoch[0].wrapping_add(1);
        self.setup = None;
        self.control_in_pending = false;
        self.pending_address = None;
        CONTROL_WAKER.wake();
    }

    fn invalidate_endpoints(&mut self) {
        self.enabled = 0;
        for (ep, waker) in ENDPOINT_WAKERS.iter().enumerate().skip(1) {
            self.epoch[ep] = self.epoch[ep].wrapping_add(1);
            waker.wake();
        }
    }

    fn service(&mut self) {
        if !self.active {
            return;
        }
        let usb = usb_regs();
        match self.usb.poll() {
            PollResult::None => {}
            PollResult::Reset => {
                self.usb.reset();
                self.invalidate_endpoints();
                self.invalidate_control();
                self.reset = true;
                self.suspended = false;
                BUS_WAKER.wake();
            }
            PollResult::Suspend => {
                self.usb.suspend();
                self.suspended = true;
                self.invalidate_control();
                BUS_WAKER.wake();
            }
            PollResult::Resume => {
                self.usb.resume();
                self.suspended = false;
                BUS_WAKER.wake();
                CONTROL_WAKER.wake();
            }
            PollResult::Data {
                ep_out,
                ep_in_complete,
                ep_setup,
            } => {
                if ep_in_complete & 1 != 0 {
                    self.control_in_pending = false;
                    if let Some(addr) = self.pending_address.take() {
                        self.usb.set_device_address(addr);
                    }
                    CONTROL_WAKER.wake();
                }
                if ep_setup & 1 != 0 {
                    self.invalidate_control();
                    let mut packet = [0; EP_BUF_SIZE];
                    let length = self.usb.read(ep0_out(), &mut packet);
                    let ep = &mut self.usb.inner_mut().endpoints[0];
                    ep.tx_odd = ep.tx_hardware_odd;
                    ep.rx_even_data1 = !ep.rx_hardware_odd;
                    ep.stalled_in = false;
                    ep.stalled_out = false;
                    self.usb.arm_rx_both_embassy(0);
                    usb.endpt(0).modify(|_, w| w.epstall().clear_bit());
                    usb.ctl().write(|w| w.usbensofen()._1());
                    if length == Ok(8) {
                        self.setup = Some(packet[..8].try_into().unwrap());
                    }
                }
                if ep_out & 1 != 0 {
                    CONTROL_WAKER.wake();
                }
                let mut pending = (ep_out | ep_in_complete) & !1;
                while pending != 0 {
                    let ep = pending.trailing_zeros() as usize;
                    pending &= pending - 1;
                    ENDPOINT_WAKERS[ep].wake();
                }
            }
        }
    }

    fn allocated(&self, addr: EndpointAddress) -> bool {
        self.usb
            .inner()
            .endpoints
            .get(addr.index())
            .is_some_and(|state| {
                if addr.is_in() {
                    state.tx_buf != NO_BUF
                } else {
                    state.rx_buf != NO_BUF
                }
            })
    }

    fn set_endpoint_enabled(&mut self, addr: EndpointAddress, enabled: bool) {
        let ep = addr.index();
        if !self.allocated(addr) {
            return;
        }
        let mask = 1 << ep;
        if !self.active || ep == 0 || (self.enabled & mask != 0) == enabled {
            return;
        }
        let register = usb_regs().endpt(ep);
        register.write(|w| w);
        // Service a token accepted before ENDPTn was disabled.
        self.service();
        if enabled {
            self.enabled |= mask;
            self.reinitialize(addr);
            register.write(|w| {
                w.epctldis()
                    .set_bit()
                    .ephshk()
                    .set_bit()
                    .eptxen()
                    .bit(addr.is_in())
                    .eprxen()
                    .bit(addr.is_out())
            });
        } else {
            self.enabled &= !mask;
            self.epoch[ep] = self.epoch[ep].wrapping_add(1);
        }
        ENDPOINT_WAKERS[ep].wake();
    }

    fn reinitialize(&self, addr: EndpointAddress) {
        let ep = addr.index();
        let state = &mut self.usb.inner_mut().endpoints[ep];
        if addr.is_in() {
            bdt_write(bdt_index(ep, true, false), 0, 0);
            bdt_write(bdt_index(ep, true, true), 0, 0);
            state.tx_data_toggle = false;
            state.tx_odd = state.tx_hardware_odd;
            state.stalled_in = false;
        } else {
            state.rx_ready = false;
            state.rx_queued = None;
            state.rx_even_data1 = state.rx_hardware_odd;
            state.stalled_out = false;
            self.usb.arm_rx_both_embassy(ep);
        }
    }
}

impl UsbBus {
    fn arm_rx_both_embassy(&self, ep: usize) {
        let even_data1 = self.inner().endpoints[ep].rx_even_data1;
        self.arm_rx(ep, false, even_data1);
        self.arm_rx(ep, true, !even_data1);
    }
}

/// Service the USB0 vector for the Embassy driver.
pub fn on_interrupt() {
    interrupt::free(|cs| {
        if let Some(state) = USB.borrow(cs).borrow_mut().as_mut() {
            state.service();
        }
    });
}

/// Allocates USB device endpoints for Embassy.
pub struct Driver {
    usb: UsbBus,
    // Reserve both EP0 buffers before allocating class endpoints.
    used: u16,
}

impl Driver {
    /// Create the driver with the HAL packet buffer pool.
    ///
    /// # Safety
    ///
    /// The USB0 interrupt vector must call [`on_interrupt`] before this
    /// driver is passed to an Embassy USB builder.
    pub unsafe fn new(usb: pac::Usb0, sim: &pac::Sim, clocks: &Clocks) -> Self {
        Self::from_bus(usb.usb_bus(sim, clocks))
    }

    /// Create the driver with application-provided packet buffers.
    ///
    /// Supply two buffers per direction plus four for EP0, less the
    /// buffers already in [`UsbBus::TAIL_BUFFERS`].
    ///
    /// # Safety
    ///
    /// The USB0 interrupt vector must call [`on_interrupt`].
    pub unsafe fn with_buffers(
        usb: pac::Usb0,
        sim: &pac::Sim,
        clocks: &Clocks,
        buffers: &'static mut [UsbBuffer],
    ) -> Self {
        Self::from_bus(UsbBus::with_buffers(usb, sim, clocks, buffers))
    }

    fn from_bus(mut usb: UsbBus) -> Self {
        usb.embassy_mode = true;
        usb.alloc_ep(
            UsbDirection::Out,
            Some(ep0_out()),
            EndpointType::Control,
            64,
            0,
        )
        .expect("USB requires two OUT buffers for endpoint zero");
        usb.alloc_ep(
            UsbDirection::In,
            Some(ep0_in()),
            EndpointType::Control,
            64,
            0,
        )
        .expect("USB requires two IN buffers for endpoint zero");
        Self { usb, used: 1 }
    }

    fn alloc(
        &mut self,
        direction: Direction,
        ty: driver::EndpointType,
        requested: Option<driver::EndpointAddress>,
        size: u16,
        interval: u8,
    ) -> Result<EndpointInfo, EndpointAllocError> {
        let hardware_type = match ty {
            driver::EndpointType::Bulk => EndpointType::Bulk,
            driver::EndpointType::Interrupt => EndpointType::Interrupt,
            _ => return Err(EndpointAllocError),
        };
        if size == 0 || size > EP_BUF_SIZE as u16 {
            return Err(EndpointAllocError);
        }
        let index = match requested {
            Some(addr) if addr.direction() == direction => addr.index(),
            Some(_) => return Err(EndpointAllocError),
            None => (1..NUM_ENDPOINTS)
                .find(|i| self.used & (1 << i) == 0)
                .ok_or(EndpointAllocError)?,
        };
        // ENDPTn has a single STALL bit. Give each direction its own number
        // so Embassy can halt and re-enable one without affecting another.
        if index >= NUM_ENDPOINTS || self.used & (1 << index) != 0 {
            return Err(EndpointAllocError);
        }
        let addr = driver::EndpointAddress::from_parts(index, direction);
        let local = local_address(addr);
        self.usb
            .alloc_ep(
                local.direction(),
                Some(local),
                hardware_type,
                size,
                interval,
            )
            .map_err(|_| EndpointAllocError)?;
        self.used |= 1 << index;
        Ok(EndpointInfo {
            addr,
            ep_type: ty,
            max_packet_size: size,
            interval_ms: interval,
        })
    }
}

fn local_address(addr: driver::EndpointAddress) -> EndpointAddress {
    EndpointAddress::from_parts(
        addr.index(),
        if addr.is_in() {
            UsbDirection::In
        } else {
            UsbDirection::Out
        },
    )
}

impl<'a> driver::Driver<'a> for Driver {
    type EndpointOut = Endpoint;
    type EndpointIn = Endpoint;
    type ControlPipe = ControlPipe;
    type Bus = Bus;

    fn alloc_endpoint_out(
        &mut self,
        ty: driver::EndpointType,
        addr: Option<driver::EndpointAddress>,
        size: u16,
        interval: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        Ok(Endpoint(self.alloc(
            Direction::Out,
            ty,
            addr,
            size,
            interval,
        )?))
    }

    fn alloc_endpoint_in(
        &mut self,
        ty: driver::EndpointType,
        addr: Option<driver::EndpointAddress>,
        size: u16,
        interval: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        Ok(Endpoint(self.alloc(
            Direction::In,
            ty,
            addr,
            size,
            interval,
        )?))
    }

    fn start(mut self, control_max_packet_size: u16) -> (Bus, ControlPipe) {
        assert!(matches!(control_max_packet_size, 8 | 16 | 32 | 64));
        self.usb.inner.get_mut().endpoints[0].max_packet_size = control_max_packet_size;
        interrupt::free(|cs| {
            USB.borrow(cs).replace(Some(State {
                usb: self.usb,
                enabled: 0,
                epoch: [0; NUM_ENDPOINTS],
                setup: None,
                control_in_pending: false,
                pending_address: None,
                power: true,
                reset: false,
                suspended: false,
                reported_suspend: false,
                active: false,
            }));
        });
        (
            Bus { _private: () },
            ControlPipe {
                packet_size: control_max_packet_size,
                epoch: 0,
            },
        )
    }
}

/// Embassy bus state and endpoint configuration.
pub struct Bus {
    _private: (),
}

impl driver::Bus for Bus {
    async fn enable(&mut self) {
        with_state(|state| {
            if !state.active {
                // Disable leaves the controller disconnected. Discard any
                // EP0 transmission that was queued before it disconnected.
                bdt_write(bdt_index(0, true, false), 0, 0);
                bdt_write(bdt_index(0, true, true), 0, 0);
                state.usb.enable();
                state.active = true;
                NVIC::unpend(pac::Interrupt::USB0);
                // SAFETY: The constructor requires the application to bind USB0.
                unsafe { NVIC::unmask(pac::Interrupt::USB0) };
            }
        });
    }

    async fn disable(&mut self) {
        with_state(|state| {
            NVIC::mask(pac::Interrupt::USB0);
            let usb = usb_regs();
            state
                .usb
                .remote_wakeup_pending
                .store(false, Ordering::Relaxed);
            usb.inten().write(|w| w);
            usb.control().write(|w| w);
            usb.ctl().write(|w| w);
            state.active = false;
            state.invalidate_endpoints();
            state.invalidate_control();
            state.suspended = false;
            state.reported_suspend = false;
            state.reset = false;
            state.power = true;
        });
    }

    async fn poll(&mut self) -> Event {
        poll_fn(|cx| {
            BUS_WAKER.register(cx.waker());
            with_state(|state| {
                if core::mem::take(&mut state.power) {
                    Poll::Ready(Event::PowerDetected)
                } else if core::mem::take(&mut state.reset) {
                    state.reported_suspend = false;
                    Poll::Ready(Event::Reset)
                } else if state.suspended != state.reported_suspend {
                    state.reported_suspend = state.suspended;
                    Poll::Ready(if state.suspended {
                        Event::Suspend
                    } else {
                        Event::Resume
                    })
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, addr: driver::EndpointAddress, enabled: bool) {
        with_state(|state| state.set_endpoint_enabled(local_address(addr), enabled));
    }

    fn endpoint_set_stalled(&mut self, addr: driver::EndpointAddress, stalled: bool) {
        with_state(|state| {
            let addr = local_address(addr);
            if !state.active || addr.index() == 0 || !state.allocated(addr) {
                return;
            }
            if !stalled && state.usb.is_stalled(addr) {
                state.reinitialize(addr);
                usb_regs()
                    .endpt(addr.index())
                    .modify(|_, w| w.epstall().clear_bit());
            } else if stalled {
                state.usb.set_stalled(addr, true);
            }
            ENDPOINT_WAKERS[addr.index()].wake();
        });
    }

    fn endpoint_is_stalled(&mut self, addr: driver::EndpointAddress) -> bool {
        with_state(|state| state.usb.is_stalled(local_address(addr)))
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        // embassy-usb checks whether the host armed remote wakeup.
        let (core_hz, epoch) = with_state(|state| {
            if !state.active || !state.suspended {
                return Err(Unsupported);
            }
            Ok((state.usb.core_hz, state.epoch[0]))
        })?;
        wait_remote_wakeup_idle(core_hz);
        with_state(|state| {
            if !state.active || state.reset || state.epoch[0] != epoch {
                return Err(Unsupported);
            }
            if state.suspended {
                state.usb.signal_remote_wakeup().map_err(|_| Unsupported)?;
                // Embassy treats successful signaling as leaving suspend.
                // Hardware still waits for host traffic before servicing IN
                // tokens. A fresh SLEEP can put this bus back in suspend.
                state.suspended = false;
                state.reported_suspend = false;
            }
            Ok(())
        })
    }
}

/// A USB IN or OUT endpoint. Allocated with a direction by Embassy.
pub struct Endpoint(EndpointInfo);

impl Endpoint {
    async fn transfer<T>(
        &mut self,
        transfer: impl FnMut(&UsbBus, EndpointAddress) -> usb_device::Result<T>,
    ) -> Result<T, EndpointError> {
        let addr = local_address(self.0.addr);
        let ep = addr.index();
        let mut epoch = None;
        let mut transfer = transfer;
        poll_fn(|cx| {
            ENDPOINT_WAKERS[ep].register(cx.waker());
            with_state(|state| {
                let initial = *epoch.get_or_insert(state.epoch[ep]);
                if initial != state.epoch[ep] || state.enabled & (1 << ep) == 0 {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if state.usb.is_stalled(addr) {
                    return Poll::Pending;
                }
                match transfer(&state.usb, addr) {
                    Ok(value) => Poll::Ready(Ok(value)),
                    Err(UsbError::WouldBlock) => Poll::Pending,
                    Err(UsbError::BufferOverflow) => {
                        Poll::Ready(Err(EndpointError::BufferOverflow))
                    }
                    Err(_) => Poll::Ready(Err(EndpointError::Disabled)),
                }
            })
        })
        .await
    }
}

impl driver::Endpoint for Endpoint {
    fn info(&self) -> &EndpointInfo {
        &self.0
    }

    async fn wait_enabled(&mut self) {
        let ep = self.0.addr.index();
        poll_fn(|cx| {
            ENDPOINT_WAKERS[ep].register(cx.waker());
            with_state(|state| {
                if state.enabled & (1 << ep) != 0 {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }
}

impl driver::EndpointOut for Endpoint {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if self.0.addr.is_in() {
            return Err(EndpointError::Disabled);
        }
        self.transfer(|usb, addr| read_packet(usb, addr, buf)).await
    }
}

impl driver::EndpointIn for Endpoint {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if self.0.addr.is_out() {
            return Err(EndpointError::Disabled);
        }
        if buf.len() > usize::from(self.0.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        self.transfer(|usb, addr| usb.write(addr, buf))
            .await
            .map(|_| ())
    }
}

fn read_packet(usb: &UsbBus, addr: EndpointAddress, buf: &mut [u8]) -> usb_device::Result<usize> {
    let result = usb.read(addr, buf);
    if result == Err(UsbError::BufferOverflow) {
        // Consume the oversized packet so the endpoint can receive again.
        let _ = usb.read(addr, &mut [0; EP_BUF_SIZE]);
    }
    result
}

/// Endpoint-zero state machine.
pub struct ControlPipe {
    packet_size: u16,
    epoch: u32,
}

impl ControlPipe {
    async fn poll_transfer<T>(
        &self,
        mut f: impl FnMut(&mut State) -> Poll<Result<T, EndpointError>>,
    ) -> Result<T, EndpointError> {
        poll_fn(|cx| {
            CONTROL_WAKER.register(cx.waker());
            with_state(|state| {
                if self.epoch != state.epoch[0] || !state.active {
                    Poll::Ready(Err(EndpointError::Disabled))
                } else {
                    f(state)
                }
            })
        })
        .await
    }

    async fn read_out(&self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        self.poll_transfer(|state| match read_packet(&state.usb, ep0_out(), buf) {
            Ok(len) => Poll::Ready(Ok(len)),
            Err(UsbError::WouldBlock) => Poll::Pending,
            Err(UsbError::BufferOverflow) => Poll::Ready(Err(EndpointError::BufferOverflow)),
            Err(_) => Poll::Ready(Err(EndpointError::Disabled)),
        })
        .await
    }

    async fn send_in(&self, buf: &[u8], address: Option<u8>) -> Result<(), EndpointError> {
        if buf.len() > usize::from(self.packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        self.poll_transfer(|state| match state.usb.write(ep0_in(), buf) {
            Ok(_) => {
                state.control_in_pending = true;
                state.pending_address = address;
                Poll::Ready(Ok(()))
            }
            Err(UsbError::WouldBlock) => Poll::Pending,
            Err(_) => Poll::Ready(Err(EndpointError::Disabled)),
        })
        .await?;
        self.poll_transfer(|state| {
            if state.control_in_pending {
                Poll::Pending
            } else {
                Poll::Ready(Ok(()))
            }
        })
        .await
    }
}

impl driver::ControlPipe for ControlPipe {
    fn max_packet_size(&self) -> usize {
        usize::from(self.packet_size)
    }

    async fn setup(&mut self) -> [u8; 8] {
        let (setup, epoch) = poll_fn(|cx| {
            CONTROL_WAKER.register(cx.waker());
            with_state(|state| match state.setup.take() {
                Some(setup) => Poll::Ready((setup, state.epoch[0])),
                None => Poll::Pending,
            })
        })
        .await;
        self.epoch = epoch;
        setup
    }

    async fn data_out(
        &mut self,
        buf: &mut [u8],
        _first: bool,
        _last: bool,
    ) -> Result<usize, EndpointError> {
        self.read_out(buf).await
    }

    async fn data_in(&mut self, buf: &[u8], _first: bool, last: bool) -> Result<(), EndpointError> {
        self.send_in(buf, None).await?;
        if last {
            self.read_out(&mut []).await?;
        }
        Ok(())
    }

    async fn accept(&mut self) {
        let _ = self.send_in(&[], None).await;
    }

    async fn reject(&mut self) {
        with_state(|state| {
            if self.epoch == state.epoch[0] && state.active {
                state.usb.set_stalled(ep0_in(), true);
            }
        });
    }

    async fn accept_set_address(&mut self, addr: u8) {
        let _ = self.send_in(&[], Some(addr)).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_driver(packet_buffers: usize) -> Driver {
        // Allocation updates software state without accessing packet memory.
        Driver::from_bus(UsbBus::new(
            core::ptr::null_mut(),
            packet_buffers - UsbBus::TAIL_BUFFERS,
            48_000_000,
        ))
    }

    #[test]
    fn reserves_control_endpoint_and_allocates_each_direction_separately() {
        let mut usb = test_driver(10);
        let ep0 = usb.usb.inner().endpoints[0];
        assert_eq!(ep0.max_packet_size, 64);
        assert_ne!(ep0.rx_buf, NO_BUF);
        assert_ne!(ep0.tx_buf, NO_BUF);

        let out = usb
            .alloc(Direction::Out, driver::EndpointType::Bulk, None, 64, 0)
            .unwrap();
        let in_ = usb
            .alloc(Direction::In, driver::EndpointType::Bulk, None, 64, 0)
            .unwrap();
        assert_eq!(
            out.addr,
            driver::EndpointAddress::from_parts(1, Direction::Out)
        );
        assert_eq!(
            in_.addr,
            driver::EndpointAddress::from_parts(2, Direction::In)
        );
        let interrupt = usb
            .alloc(Direction::In, driver::EndpointType::Interrupt, None, 8, 10)
            .unwrap();
        assert_eq!(interrupt.addr.index(), 3);
        assert_eq!(interrupt.max_packet_size, 8);
        assert_eq!(interrupt.interval_ms, 10);
        assert_eq!(usb.usb.inner().next_buf, 10);
    }

    #[test]
    fn invalid_allocations_leave_the_first_data_endpoint_free() {
        let mut usb = test_driver(10);
        let bulk = driver::EndpointType::Bulk;
        let ep0 = driver::EndpointAddress::from_parts(0, Direction::In);
        let out_ep1 = driver::EndpointAddress::from_parts(1, Direction::Out);
        assert!(usb.alloc(Direction::In, bulk, Some(ep0), 64, 0).is_err());
        assert!(usb
            .alloc(Direction::In, bulk, Some(out_ep1), 64, 0)
            .is_err());
        assert!(usb.alloc(Direction::In, bulk, None, 0, 0).is_err());
        assert!(usb.alloc(Direction::In, bulk, None, 65, 0).is_err());
        assert!(usb
            .alloc(
                Direction::In,
                driver::EndpointType::Isochronous,
                None,
                64,
                1
            )
            .is_err());

        let first = usb.alloc(Direction::In, bulk, None, 64, 0).unwrap();
        assert_eq!(first.addr.index(), 1);
        assert!(usb
            .alloc(Direction::Out, bulk, Some(out_ep1), 64, 0)
            .is_err());
        assert_eq!(usb.usb.inner().next_buf, 6);
    }

    #[test]
    fn reports_endpoint_number_exhaustion_with_buffers_remaining() {
        let mut usb = test_driver(4 + 2 * NUM_ENDPOINTS);
        for index in 1..NUM_ENDPOINTS {
            let info = usb
                .alloc(Direction::In, driver::EndpointType::Interrupt, None, 8, 10)
                .unwrap();
            assert_eq!(info.addr.index(), index);
        }
        assert!(usb
            .alloc(Direction::Out, driver::EndpointType::Interrupt, None, 8, 10)
            .is_err());
        assert_eq!(
            usb.usb.inner().next_buf as usize,
            4 + 2 * (NUM_ENDPOINTS - 1)
        );
    }

    #[test]
    fn reports_buffer_exhaustion_without_claiming_an_endpoint() {
        let mut usb = test_driver(7);
        usb.alloc(Direction::Out, driver::EndpointType::Bulk, None, 64, 0)
            .unwrap();
        assert!(usb
            .alloc(Direction::In, driver::EndpointType::Bulk, None, 64, 0)
            .is_err());
        assert_eq!(usb.used, 0b11);
        assert_eq!(usb.usb.inner().next_buf, 6);
        assert_eq!(usb.usb.inner().endpoints[2].tx_buf, NO_BUF);
    }
}
