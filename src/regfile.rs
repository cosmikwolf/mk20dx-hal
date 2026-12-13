//! Persistent register files: `RFVBAT` (VBAT domain) and `RFSYS` (system domain).
//!
//! Both register files provide 32 bytes (8 × 32-bit words) of general-purpose
//! storage:
//! - **`Rfsys`** (`0x4004_1000`): retained across software, watchdog, pin, LLS,
//!   and VLLS1–3 resets (cleared only on POR, LVD, or VLLS0).
//! - **`Rfvbat`** (`0x4003_E000`): powered by the VBAT supply and retained
//!   across main VDD power loss when a backup battery is attached.
//!
//! Reference: K20P64M50SF0RM §3.5.4 (System Register File) and §3.5.5 (VBAT Register File).

use crate::pac;

/// Number of 32-bit registers in each register file.
pub const REG_WORDS: usize = 8;

/// Total size of each register file in bytes.
pub const REG_BYTES: usize = REG_WORDS * 4;

/// System Register File (`RFSYS`, 32 bytes at `0x4004_1000`).
pub struct Rfsys {
    _private: (),
}

/// Extension trait to initialize `Rfsys` from `pac::Rfsys`.
pub trait RfsysExt {
    /// Consume `pac::Rfsys` and return the HAL wrapper.
    fn rfsys(self) -> Rfsys;
}

impl RfsysExt for pac::Rfsys {
    fn rfsys(self) -> Rfsys {
        Rfsys { _private: () }
    }
}

/// VBAT Register File (`RFVBAT`, 32 bytes at `0x4003_E000`).
pub struct Rfvbat {
    _private: (),
}

/// Extension trait to initialize `Rfvbat` from `pac::Rfvbat`.
pub trait RfvbatExt {
    /// Consume `pac::Rfvbat` and return the HAL wrapper.
    fn rfvbat(self) -> Rfvbat;
}

impl RfvbatExt for pac::Rfvbat {
    fn rfvbat(self) -> Rfvbat {
        Rfvbat { _private: () }
    }
}

macro_rules! regfile_impl {
    ($Driver:ident, $PacType:ty, $RegBlock:ty) => {
        impl $Driver {
            fn regs() -> &'static $RegBlock {
                // SAFETY: PAC peripheral was consumed by the Ext trait.
                unsafe { &*<$PacType>::PTR }
            }

            /// Read 32-bit word at index `0..8`.
            ///
            /// # Panics
            ///
            /// Panics if `index >= 8`.
            pub fn read_word(&self, index: usize) -> u32 {
                assert!(index < REG_WORDS, "register file word index out of bounds");
                Self::regs().reg(index).read().bits()
            }

            /// Write 32-bit word at index `0..8`.
            ///
            /// # Panics
            ///
            /// Panics if `index >= 8`.
            pub fn write_word(&mut self, index: usize, value: u32) {
                assert!(index < REG_WORDS, "register file word index out of bounds");
                // SAFETY: All 32 bits are general-purpose storage.
                Self::regs().reg(index).write(|w| unsafe { w.bits(value) });
            }

            /// Read all 8 words (`32` bytes) into an array.
            pub fn read_all(&self) -> [u32; REG_WORDS] {
                let regs = Self::regs();
                let mut out = [0u32; REG_WORDS];
                for (i, slot) in out.iter_mut().enumerate() {
                    *slot = regs.reg(i).read().bits();
                }
                out
            }

            /// Read bytes starting at byte `offset` into `buf`.
            ///
            /// # Panics
            ///
            /// Panics if `offset + buf.len() > 32`.
            pub fn read_bytes(&self, offset: usize, buf: &mut [u8]) {
                assert!(
                    offset.checked_add(buf.len()).is_some_and(|e| e <= REG_BYTES),
                    "register file byte read out of bounds"
                );
                let words = self.read_all();
                for (i, dst) in buf.iter_mut().enumerate() {
                    let pos = offset + i;
                    let w = words[pos / 4].to_le_bytes();
                    *dst = w[pos % 4];
                }
            }

            /// Write bytes starting at byte `offset` from `data`.
            ///
            /// Performs read-modify-write on partial boundary words.
            ///
            /// # Panics
            ///
            /// Panics if `offset + data.len() > 32`.
            pub fn write_bytes(&mut self, offset: usize, data: &[u8]) {
                assert!(
                    offset.checked_add(data.len()).is_some_and(|e| e <= REG_BYTES),
                    "register file byte write out of bounds"
                );
                let mut words = self.read_all();
                for (i, &b) in data.iter().enumerate() {
                    let pos = offset + i;
                    let mut bytes = words[pos / 4].to_le_bytes();
                    bytes[pos % 4] = b;
                    words[pos / 4] = u32::from_le_bytes(bytes);
                }
                for (i, &val) in words.iter().enumerate() {
                    self.write_word(i, val);
                }
            }

            /// Zero all 32 bytes of the register file.
            pub fn clear(&mut self) {
                for i in 0..REG_WORDS {
                    self.write_word(i, 0);
                }
            }

            /// Release the peripheral, returning the PAC type.
            ///
            /// # Safety
            ///
            /// Caller must ensure no other references exist.
            pub unsafe fn release(self) -> $PacType {
                <$PacType>::steal()
            }
        }
    };
}

regfile_impl!(Rfsys, pac::Rfsys, pac::rfsys::RegisterBlock);
regfile_impl!(Rfvbat, pac::Rfvbat, pac::rfvbat::RegisterBlock);
