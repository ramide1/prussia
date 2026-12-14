//! C ABI libc subset for PS2 homebrew (ps2sdk `libcglue` equivalent):
//! stdio over `prussia_fileio`/SIO, clock/time, a per-thread errno
//! table, and a minimal pthread subset (create/join/detach + mutex)
//! over the EE kernel. Opt-in: binaries that don't link this crate
//! are unaffected.
//!
//! Deviations from hosted libc (documented, deliberate): `time()`
//! returns seconds since kernel-timer start (no RTC epoch sync),
//! `pthread_cond_*` is not provided, stdio buffering is line-based
//! minimal, and `fprintf` supports `%d %i %u %x %X %c %s %p %%`.

#![no_std]
#![feature(c_variadic)]
#![deny(missing_docs)]

extern crate alloc;

/// stdio (`FILE`, `fopen`/`fread`/`fprintf`/...).
pub mod stdio;
/// `clock`/`time`/`gettimeofday`/`usleep`/`nanosleep`.
pub mod time;
/// Per-thread errno table.
pub mod errno;
/// pthread subset (create/join/detach, mutex).
pub mod pthread;
