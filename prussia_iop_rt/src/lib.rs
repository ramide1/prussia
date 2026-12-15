//! Minimal Rust runtime for PlayStation 2 IOP modules (`.irx`).
//!
//! A module binary crate depends on this crate, defines
//! `#[no_mangle] pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32`
//! as its entry point, and declares [`irx_id!`] plus any IRX import
//! tables it needs (see [`imports`]). `_start` (assembled from
//! `src/start.S`) sets `$gp` from the linker `_gp` symbol and
//! tail-jumps to `iop_main` with loadcore's `argc`/`argv` preserved.
//!
//! Build pipeline (see `README.md`): `cargo build` with the repo-root
//! `iop.json` target and `-dc -r` relocatable link, then `srxfixup
//! --irx1 --rb` converts the ELF to `.irx`.

#![no_std]
#![feature(asm_experimental_arch)]
#![deny(missing_docs)]

/// IRX import tables and the IOP kernel/library functions they bind.
pub mod imports;

/// IRX module identity block (`struct irx_id` in ps2sdk's `irx.h`).
/// `srxfixup` reads the `_irx_id` symbol to fill the `.iopmod` header.
#[repr(C)]
pub struct IrxId {
    /// NUL-terminated module name string.
    pub name: *const u8,
    /// Version packed as `(major & 0xff) << 8 | (minor & 0xff)`.
    pub version: u16,
}

// SAFETY: `name` always points at a string literal in the module image.
unsafe impl Sync for IrxId {}

/// Declare the module identity (`_irx_id` symbol read by `srxfixup`).
#[macro_export]
macro_rules! irx_id {
    ($name:expr, $major:expr, $minor:expr) => {
        #[no_mangle]
        #[used]
        pub static _irx_id: $crate::IrxId = $crate::IrxId {
            name: concat!($name, "\0").as_ptr(),
            version: ((($major & 0xff) << 8) | ($minor & 0xff)),
        };
    };
}

/// Module entry return value: stay resident (ps2sdk `MODULE_RESIDENT_END`).
pub const MODULE_RESIDENT_END: i32 = 0;
/// Module entry return value: do not stay resident (`MODULE_NO_RESIDENT_END`).
pub const MODULE_NO_RESIDENT_END: i32 = 1;
/// Module entry return value: unload refused, stay resident
/// (`MODULE_REMOVABLE_END`).
pub const MODULE_REMOVABLE_END: i32 = 2;
