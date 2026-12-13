//! Flash Memory Controller (FMC) driver.
//!
//! Controls flash instruction/data caching, prefetch, single-entry buffering,
//! cache way locking, and cache invalidation.
//!
//! Cache invalidation ([`invalidate_cache_raw`]) is also invoked automatically
//! by [`crate::flash::Flash`] after every sector erase and longword program so
//! subsequent memory-mapped reads never return stale cached flash contents.
//!
//! Reference: K20P64M50SF0RM Chapter 27 (FMC).

use crate::pac;

/// Flash bank cache and prefetch settings (`FMC_PFB0CR` / `FMC_PFB1CR`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FlashCacheConfig {
    /// Single-entry buffer enable (`BxSEBE`).
    pub single_entry_buffer: bool,
    /// Instruction prefetch enable (`BxIPE`).
    pub instruction_prefetch: bool,
    /// Data prefetch enable (`BxDPE`).
    pub data_prefetch: bool,
    /// Instruction cache enable (`BxICE`).
    pub instruction_cache: bool,
    /// Data cache enable (`BxDCE`).
    pub data_cache: bool,
}

impl Default for FlashCacheConfig {
    /// Reset default: all caches, prefetch buffers, and single-entry buffer enabled.
    fn default() -> Self {
        Self {
            single_entry_buffer: true,
            instruction_prefetch: true,
            data_prefetch: true,
            instruction_cache: true,
            data_cache: true,
        }
    }
}

/// Cache replacement policy (`FMC_PFB0CR[CRC]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CacheReplacement {
    /// LRU replacement across all 4 ways for both instructions and data (`0b000`).
    LruAllWays,
    /// Independent LRU: ways 0–1 for instructions, ways 2–3 for data (`0b010`).
    IndependentHalf,
    /// Independent LRU: ways 0–2 for instructions, way 3 for data (`0b011`).
    Independent3I1D,
}

/// Flash Memory Controller driver.
pub struct Fmc {
    _private: (),
}

/// Extension trait to initialize FMC from `pac::Fmc`.
pub trait FmcExt {
    /// Consume `pac::Fmc` and return the HAL driver handle.
    fn fmc(self) -> Fmc;
}

impl FmcExt for pac::Fmc {
    fn fmc(self) -> Fmc {
        Fmc { _private: () }
    }
}

/// Invalidate all 4 FMC cache ways and the prefetch speculation buffer.
///
/// Safe to call internally from `flash.rs` (within a critical section right
/// after an FTFL erase/program completes) without requiring ownership of `Fmc`.
pub(crate) fn invalidate_cache_raw() {
    cortex_m::interrupt::free(|_| {
        // SAFETY: Writing S_B_INV=1 and CINV_WAY=0xF only invalidates volatile
        // cache/speculation entries while preserving all enable/config bits.
        let fmc = unsafe { &*pac::Fmc::PTR };
        fmc.pfb0cr().modify(|_, w| unsafe {
            w.s_b_inv()._1().cinv_way().bits(0xF)
        });
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    });
}

impl Fmc {
    fn regs() -> &'static pac::fmc::RegisterBlock {
        // SAFETY: PAC Fmc was consumed by FmcExt::fmc.
        unsafe { &*pac::Fmc::PTR }
    }

    /// Configure Bank 0 (Program Flash) cache and prefetch enables (`PFB0CR`).
    pub fn configure_bank0(&mut self, cfg: FlashCacheConfig) {
        cortex_m::interrupt::free(|_| {
            Self::regs().pfb0cr().modify(|_, w| {
                w.b0sebe()
                    .bit(cfg.single_entry_buffer)
                    .b0ipe()
                    .bit(cfg.instruction_prefetch)
                    .b0dpe()
                    .bit(cfg.data_prefetch)
                    .b0ice()
                    .bit(cfg.instruction_cache)
                    .b0dce()
                    .bit(cfg.data_cache)
            });
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        });
    }

    /// Read Bank 0 cache and prefetch configuration (`PFB0CR`).
    pub fn bank0_config(&self) -> FlashCacheConfig {
        let r = Self::regs().pfb0cr().read();
        FlashCacheConfig {
            single_entry_buffer: r.b0sebe().is_1(),
            instruction_prefetch: r.b0ipe().is_1(),
            data_prefetch: r.b0dpe().is_1(),
            instruction_cache: r.b0ice().is_1(),
            data_cache: r.b0dce().is_1(),
        }
    }

    /// Configure Bank 1 cache and prefetch enables (`PFB1CR`, `mk20d7` only).
    #[cfg(feature = "mk20d7")]
    pub fn configure_bank1(&mut self, cfg: FlashCacheConfig) {
        cortex_m::interrupt::free(|_| {
            Self::regs().pfb1cr().modify(|_, w| {
                w.b1sebe()
                    .bit(cfg.single_entry_buffer)
                    .b1ipe()
                    .bit(cfg.instruction_prefetch)
                    .b1dpe()
                    .bit(cfg.data_prefetch)
                    .b1ice()
                    .bit(cfg.instruction_cache)
                    .b1dce()
                    .bit(cfg.data_cache)
            });
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        });
    }

    /// Set the cache replacement control policy (`PFB0CR[CRC]`).
    pub fn set_replacement(&mut self, policy: CacheReplacement) {
        cortex_m::interrupt::free(|_| {
            Self::regs().pfb0cr().modify(|_, w| match policy {
                CacheReplacement::LruAllWays => w.crc()._000(),
                CacheReplacement::IndependentHalf => w.crc()._010(),
                CacheReplacement::Independent3I1D => w.crc()._011(),
            });
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        });
    }

    /// Read Bank 0 wait-state count (`PFB0CR[B0RWSC]`).
    pub fn bank0_wait_states(&self) -> u8 {
        Self::regs().pfb0cr().read().b0rwsc().bits()
    }

    /// Invalidate all 4 cache ways and the prefetch speculation buffer.
    pub fn invalidate_cache(&mut self) {
        invalidate_cache_raw();
    }

    /// Invalidate specific cache ways (`mask` bits 0..3 correspond to ways 0..3).
    pub fn invalidate_ways(&mut self, way_mask: u8) {
        cortex_m::interrupt::free(|_| {
            Self::regs()
                .pfb0cr()
                .modify(|_, w| unsafe { w.cinv_way().bits(way_mask & 0xF) });
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        });
    }

    /// Set the cache way lock bitmask (`PFB0CR[CLCK_WAY]`, bits 0..3).
    pub fn set_locked_ways(&mut self, way_mask: u8) {
        cortex_m::interrupt::free(|_| {
            Self::regs()
                .pfb0cr()
                .modify(|_, w| unsafe { w.clck_way().bits(way_mask & 0xF) });
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
        });
    }

    /// Read the currently locked cache ways (`PFB0CR[CLCK_WAY]`).
    pub fn locked_ways(&self) -> u8 {
        Self::regs().pfb0cr().read().clck_way().bits()
    }

    /// Release the FMC peripheral, returning the PAC type.
    ///
    /// # Safety
    ///
    /// Caller must ensure no other references exist.
    pub unsafe fn release(self) -> pac::Fmc {
        pac::Fmc::steal()
    }
}
