//! Watchdog Timer (WDOG) driver — disable and active watchdog modes.
//!
//! Reference: K20P64M50SF0RM Chapter 23 (WDOG).

use crate::pac;

/// Watchdog clock source (`STCTRLH[CLKSRC]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WdogClock {
    /// Dedicated 1 kHz LPO internal oscillator (`CLKSRC = 0`).
    Lpo1kHz,
    /// Alternate / bus clock (`CLKSRC = 1`).
    Alternate,
}

/// Active watchdog timer configuration (`WDOG`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct WdogConfig {
    /// Clock source (`Lpo1kHz` = ~1 ms per tick when `prescaler = 1`).
    pub clock: WdogClock,
    /// Clock prescaler divider (`1..=8`, clamped to range).
    pub prescaler: u8,
    /// 32-bit timeout value in prescaled WDOG ticks (minimum `4` per RM §23.3.2).
    pub timeout_ticks: u32,
    /// Optional windowed mode threshold (`Some(ticks)` enables `WINEN = 1`:
    /// `feed()` must occur *after* `timer_value() >= ticks` and before `timeout_ticks`).
    pub window_ticks: Option<u32>,
    /// Fire the `Watchdog` interrupt 256 bus cycles before resetting (`IRQRSTEN`).
    pub interrupt_before_reset: bool,
    /// Allow future register updates after configuration (`ALLOWUPDATE`, default `true`).
    /// Setting this to `false` locks WDOG configuration until the next reset!
    pub allow_update: bool,
    /// Continue running the watchdog while halted in debug mode (`DBGEN`).
    pub debug_enable: bool,
    /// Continue running the watchdog in Wait mode (`WAITEN`).
    pub wait_enable: bool,
    /// Continue running the watchdog in Stop mode (`STOPEN`).
    pub stop_enable: bool,
}

impl WdogConfig {
    /// Create a default active watchdog configuration clocked by the 1 kHz LPO.
    ///
    /// `timeout_ms` sets the approximate timeout in milliseconds (min 4 ms).
    pub const fn lpo_ms(timeout_ms: u32) -> Self {
        Self {
            clock: WdogClock::Lpo1kHz,
            prescaler: 1,
            timeout_ticks: if timeout_ms < 4 { 4 } else { timeout_ms },
            window_ticks: None,
            interrupt_before_reset: false,
            allow_update: true,
            debug_enable: false,
            wait_enable: true,
            stop_enable: false,
        }
    }
}

/// Active Watchdog Timer handle.
///
/// Created by [`WdogExt::configure`]. Call [`feed`](Watchdog::feed) periodically
/// before `timeout_ticks` elapses to prevent a system reset.
pub struct Watchdog {
    _private: (),
}

/// Extension trait to disable or configure the watchdog timer.
///
/// The unlock sequence must write two magic values to `WDOG_UNLOCK`
/// within 20 bus clock cycles. After unlocking, `STCTRLH` and config
/// registers must be updated within 256 bus clock cycles.
///
/// # Call early disable within 256 bus clock cycles of reset
///
/// K20 reference manual §23.3.2: "You must unlock the registers within WCT
/// [256 bus clock cycles] after system reset, failing which the WDOG issues a
/// reset to the system." `cortex_m_rt` copies `.data` and zeroes `.bss` before
/// `main`, which takes far longer than that on any firmware with real static
/// data. Put the early unlock/disable in a `#[cortex_m_rt::pre_init]` function
/// (leaving `ALLOWUPDATE = 1`), and then call either `dp.wdog.disable()` or
/// `dp.wdog.configure(...)` in `main`.
///
/// **The early-reset failure is invisible under a debugger** (RM §23.5 suspends
/// WDOG while halted). Build with at least `opt-level = 1` so the two unlock
/// stores complete within 20 bus cycles.
pub trait WdogExt {
    /// Disable the watchdog timer, consuming the WDOG peripheral.
    fn disable(self);

    /// Unlock, configure, and enable the watchdog timer, returning an active [`Watchdog`] handle.
    fn configure(self, config: WdogConfig) -> Watchdog;
}

fn unlock_wdog(wdog: &pac::wdog::RegisterBlock) {
    // SAFETY: 0xC520 followed by 0xD928 within 20 bus cycles unlocks WDOG.
    unsafe {
        wdog.unlock().write(|w| w.bits(0xC520));
        wdog.unlock().write(|w| w.bits(0xD928));
    }
    // RM §23.3.1 step 2: wait at least 1 bus clock after unlock before register writes.
    cortex_m::asm::nop();
    cortex_m::asm::nop();
}

fn apply_config(wdog: &pac::wdog::RegisterBlock, config: WdogConfig) {
    let presc = config.prescaler.clamp(1, 8) - 1;
    let toval = config.timeout_ticks.max(4);
    let win = config.window_ticks.unwrap_or(0);
    let win_en = config.window_ticks.is_some();

    cortex_m::interrupt::free(|_| {
        unlock_wdog(wdog);

        // SAFETY: presc is 0..=7 (3-bit PRESCVAL); toval/win halves are full 16-bit registers.
        unsafe {
            wdog.presc().write(|w| w.prescval().bits(presc));
            wdog.tovalh().write(|w| w.bits((toval >> 16) as u16));
            wdog.tovall().write(|w| w.bits(toval as u16));
            wdog.winh().write(|w| w.bits((win >> 16) as u16));
            wdog.winl().write(|w| w.bits(win as u16));
        }

        wdog.stctrlh().write(|w| {
            let w = match config.clock {
                WdogClock::Lpo1kHz => w.clksrc().lpo_oscillator(),
                WdogClock::Alternate => w.clksrc().alternate_clock(),
            };
            w.wdogen()
                .enabled()
                .irqrsten()
                .bit(config.interrupt_before_reset)
                .winen()
                .bit(win_en)
                .allowupdate()
                .bit(config.allow_update)
                .dbgen()
                .bit(config.debug_enable)
                .stopen()
                .bit(config.stop_enable)
                .waiten()
                .bit(config.wait_enable)
                .distestwdog()
                .disabled()
        });
    });
}

impl WdogExt for pac::Wdog {
    fn disable(self) {
        cortex_m::interrupt::free(|_| {
            unlock_wdog(&self);
            // Keep ALLOWUPDATE=1 so later reconfiguration remains legal if desired.
            self.stctrlh().write(|w| w.wdogen().disabled().allowupdate().unlocked());
        });
    }

    fn configure(self, config: WdogConfig) -> Watchdog {
        apply_config(&self, config);
        Watchdog { _private: () }
    }
}

impl Watchdog {
    fn regs() -> &'static pac::wdog::RegisterBlock {
        // SAFETY: PAC Wdog was consumed by WdogExt::configure.
        unsafe { &*pac::Wdog::PTR }
    }

    /// Refresh (feed / pet) the watchdog timer so it restarts from zero.
    ///
    /// Writes `0xA602` then `0xB480` to `WDOG_REFRESH` within a critical section.
    pub fn feed(&mut self) {
        let wdog = Self::regs();
        cortex_m::interrupt::free(|_| unsafe {
            wdog.refresh().write(|w| w.bits(0xA602));
            wdog.refresh().write(|w| w.bits(0xB480));
        });
    }

    /// Read the current 32-bit watchdog timer value (`TMROUTH:TMROUTL`).
    pub fn timer_value(&self) -> u32 {
        let wdog = Self::regs();
        let hi = wdog.tmrouth().read().bits() as u32;
        let lo = wdog.tmroutl().read().bits() as u32;
        (hi << 16) | lo
    }

    /// Read the hardware watchdog reset counter (`RSTCNT`, cleared only on POR).
    pub fn reset_count(&self) -> u16 {
        Self::regs().rstcnt().read().bits()
    }

    /// Clear the watchdog reset counter (`RSTCNT` w1c).
    pub fn clear_reset_count(&mut self) {
        let val = Self::regs().rstcnt().read().bits();
        // SAFETY: Writing 1s clears the corresponding RSTCNT bits (RM §23.7.10).
        Self::regs().rstcnt().write(|w| unsafe { w.bits(val) });
    }

    /// Returns `true` if the watchdog pre-reset interrupt flag is set (`STCTRLL[INTFLG]`).
    pub fn interrupt_pending(&self) -> bool {
        Self::regs().stctrll().read().intflg().bit_is_set()
    }

    /// Clear the watchdog interrupt flag (`STCTRLL[INTFLG] = 1`, w1c).
    pub fn clear_interrupt(&mut self) {
        Self::regs().stctrll().write(|w| w.intflg().set_bit());
    }

    /// Returns `true` if the watchdog is currently enabled (`STCTRLH[WDOGEN]`).
    pub fn is_enabled(&self) -> bool {
        Self::regs().stctrlh().read().wdogen().is_enabled()
    }

    /// Reconfigure the watchdog (requires `allow_update: true` from the previous config).
    pub fn reconfigure(&mut self, config: WdogConfig) {
        apply_config(Self::regs(), config);
    }

    /// Disable the watchdog timer (requires `allow_update: true`), consuming the handle.
    pub fn disable(self) {
        let wdog = Self::regs();
        cortex_m::interrupt::free(|_| {
            unlock_wdog(wdog);
            wdog.stctrlh().write(|w| w.wdogen().disabled().allowupdate().unlocked());
        });
    }

    /// Release the WDOG peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Wdog {
        pac::Wdog::steal()
    }
}

#[cfg(feature = "async")]
mod async_wdog {
    use super::*;
    use embassy_sync::waitqueue::AtomicWaker;

    static WDOG_WAKER: AtomicWaker = AtomicWaker::new();

    /// Interrupt handler helper for the `Watchdog` interrupt vector.
    ///
    /// Clears `STCTRLL[INTFLG]` and wakes any registered task. Note that on K20
    /// the `Watchdog` vector is shared with `EWM` (see `ewm::on_ewm_interrupt`).
    pub fn on_wdog_interrupt() {
        let wdog = unsafe { &*pac::Wdog::PTR };
        if wdog.stctrll().read().intflg().bit_is_set() {
            wdog.stctrll().write(|w| w.intflg().set_bit());
            WDOG_WAKER.wake();
        }
    }
}

#[cfg(feature = "async")]
pub use async_wdog::on_wdog_interrupt;
