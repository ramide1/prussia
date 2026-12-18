//! Command-line arguments handed over by the ELF loader.
//!
//! The layout mirrors `struct sargs` / `struct sargs_start` from ps2sdk's
//! `ee/startup/include/startup.h` (Academic Free License 2.0). The loader
//! (PS2Link, the EE kernel's `LoadExecPS2`, ...) passes a pointer to an
//! [`SArgsStart`] in `$a0` to the entry point; `_rust_start` saves it here
//! (after `.bss` is zeroed, like ps2sdk's `__start`) and [`args`] resolves
//! which struct is live, with the same precedence as ps2sdk's crt0:
//! our own zeroed [`SArgs`] wins unless it is empty and the loader-supplied
//! one has arguments.

use core::sync::atomic::{AtomicUsize, Ordering};

/// Maximum number of arguments in an [`SArgs`] (`MAX_ARGS` in ps2sdk).
pub const MAX_ARGS: usize = 16;
/// Maximum size of the inline argument payload (`MAX_ARGLEN` in ps2sdk).
pub const MAX_ARGLEN: usize = 256;

/// Arguments as filled in by the loader (`struct sargs` in ps2sdk).
#[repr(C)]
pub struct SArgs {
    /// Number of valid entries in `argv`.
    pub argc: i32,
    /// Argument string pointers (as addresses, 32-bit); only the first
    /// `argc` entries are valid. `usize` keeps the struct `Sync` for statics
    /// while remaining ABI-identical to `char*` on this target.
    pub argv: [usize; MAX_ARGS],
    /// Inline storage backing the `argv` strings.
    pub payload: [u8; MAX_ARGLEN],
}

impl SArgs {
    const EMPTY: Self = Self {
        argc: 0,
        argv: [0; MAX_ARGS],
        payload: [0; MAX_ARGLEN],
    };

    /// Number of arguments, clamped to `0..=MAX_ARGS`.
    pub fn count(&self) -> usize {
        (self.argc.max(0) as usize).min(MAX_ARGS)
    }

    /// Argument `index` as a string, if present and valid UTF-8 up to the
    /// first NUL byte. Returns `None` out of range, on a null pointer, or
    /// on invalid UTF-8 (loader data is not trusted).
    pub fn get(&self, index: usize) -> Option<&str> {
        if index >= self.count() {
            return None;
        }
        let ptr = self.argv[index] as *const u8;
        if ptr.is_null() {
            return None;
        }
        // SAFETY: loader-owned, NUL-terminated string; we only read up to the
        // first NUL. A malformed (unterminated) string could over-read, which
        // is why this is bounded by MAX_ARGLEN bytes from the payload when the
        // pointer lies inside it; pointers outside are trusted to be valid
        // C strings supplied by the loader, matching ps2sdk behaviour.
        let mut len = 0;
        while len < MAX_ARGLEN && unsafe { *ptr.add(len) } != 0 {
            len += 1;
        }
        let bytes = unsafe { core::slice::from_raw_parts(ptr, len) };
        core::str::from_utf8(bytes).ok()
    }

    /// Iterator over all arguments in order.
    pub fn iter(&self) -> ArgsIter {
        ArgsIter {
            args: self,
            index: 0,
        }
    }
}

/// Arguments supplied by the loader at the entry point (`struct sargs_start`).
#[repr(C)]
pub struct SArgsStart {
    /// Loader-assigned process id (PS2Link); unused by Prussia.
    pub pid: i32,
    /// The actual arguments.
    pub args: SArgs,
}

/// Iterator over [`SArgs`] entries; see [`SArgs::iter`].
pub struct ArgsIter<'a> {
    args: &'a SArgs,
    index: usize,
}

impl<'a> Iterator for ArgsIter<'a> {
    type Item = &'a str;

    fn next(&mut self) -> Option<Self::Item> {
        let item = self.args.get(self.index)?;
        self.index += 1;
        Some(item)
    }
}

// Our own args, zeroed as part of `.bss`; the kernel-loaded path fills the
// equivalent struct in ps2sdk, here it simply stays empty and the
// loader-supplied struct below takes precedence.
static OWN_ARGS: SArgs = SArgs::EMPTY;
// Pointer to the loader-supplied SArgsStart, stored as usize to keep it in
// an atomic without Sync requirements on the pointee.
static ARGS_START: AtomicUsize = AtomicUsize::new(0);

pub(crate) fn init(pargs: *const SArgsStart) {
    ARGS_START.store(pargs as usize, Ordering::SeqCst);
}

/// Whether `p` plausibly points at a loader-supplied [`SArgsStart`].
///
/// Not every loader sets `$a0` up: PCSX2's `-elf` boot was observed to leave
/// a leftover BIOS register value there (e.g. `0x1000ffec`, EE register
/// space), which ps2sdk's crt0 would dereference blindly. Real loaders
/// (PS2Link, kernel `LoadExecPS2`) place the struct in main RAM, so require
/// the physical address to fall in the 32 MiB RAM window and `argc` to be
/// in range before trusting it.
fn plausible(p: *const SArgsStart) -> bool {
    if p.is_null() {
        return false;
    }
    // Physical address (strip KSEG0/KSEG1 prefix bits).
    let phys = p as usize & 0x1fff_ffff;
    if !(0x0010_0000..0x0200_0000).contains(&phys) {
        return false;
    }
    // SAFETY: address is in main RAM per the check above; the loader owns
    // the struct for the program's lifetime on the paths that provide one.
    let argc = unsafe { (*p).args.argc };
    (0..=MAX_ARGS as i32).contains(&argc)
}

/// Loader arguments for the Rust `std` port.
///
/// `std` cannot depend on this crate, so its PS2 PAL resolves this
/// symbol at link time instead (same `struct sargs` layout).
#[no_mangle]
pub extern "C" fn prussia_std_args() -> *const SArgs {
    args()
}

/// The live arguments for this program.
///
/// Resolution mirrors ps2sdk's crt0: the loader-supplied [`SArgsStart`] is
/// used when our own [`SArgs`] is empty and it carries arguments — plus the
/// [`plausible`] guard, because not every loader sets `$a0` up.
pub fn args() -> &'static SArgs {
    let start = ARGS_START.load(Ordering::SeqCst) as *const SArgsStart;
    if OWN_ARGS.argc == 0 && plausible(start) {
        // SAFETY: validated by `plausible`; the struct outlives `main` on
        // loader paths that provide one (PS2Link / kernel LoadExecPS2).
        let start = unsafe { &*start };
        if start.args.argc != 0 {
            return &start.args;
        }
    }
    &OWN_ARGS
}
