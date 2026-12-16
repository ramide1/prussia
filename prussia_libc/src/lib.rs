//! C ABI libc subset for PS2 homebrew (ps2sdk `libcglue` /
//! `libpthreadglue` equivalents): stdio over `prussia_fileio`/SIO
//! with real buffering, a wall clock anchored to the Mechacon RTC,
//! a per-thread errno table, and a pthread subset (create/join/
//! detach, mutex, condition variables, thread-specific data) over
//! the EE kernel. Opt-in: binaries that don't link this crate are
//! unaffected.
//!
//! Deliberate deviations (documented):
//! - Layouts follow the ps2dev newlib header ABI (opaque-pointer
//!   handles), so code compiled against `<pthread.h>` works as-is;
//!   `pthread_attr_t` storage is heap-allocated by `pthread_attr_init`.
//! - `time()`/`gettimeofday()` anchor to the RTC on first use (JST
//!   interpretation, as upstream `ps2time`); when the RTC is
//!   unreadable (PCSX2 `-elf`) values fall back to monotonic
//!   seconds since kernel-timer start. `gmtime`/`mktime`/`localtime`
//!   are UTC-based (no TZ database in this glue).
//! - Condition variables use per-waiter kernel semaphores: the EE
//!   `EventFlag` syscalls have no wait operation in ps2sdk.
//! - `setvbuf` accepts a user buffer but uses an internal 1 KiB one.
//! - printf `%a/%A` hex float is not supported (printed literally);
//!   float precision is capped at 30 digits.
//! - `libprofglue` (gprof) is excluded (V3.17 decision): it needs
//!   `-pg` codegen instrumentation (`_mcount` asm) plus a sampling
//!   timer; Rust binaries are not built with `-pg` and there is no
//!   consumer in the SDK. Reopens only with a real profiling need.

#![no_std]
#![feature(c_variadic)]
#![feature(asm_experimental_arch)]
#![deny(missing_docs)]

extern crate alloc;

/// stdio (`FILE`, `fopen`/`fread`/`fprintf`/...).
pub mod stdio;
/// `clock`/`time`/`gettimeofday`/`usleep`/`nanosleep`.
pub mod time;
/// Per-thread errno table.
pub mod errno;
/// pthread subset (create/join/detach, mutex, cond, TLS).
pub mod pthread;
/// C `exit`/`atexit`/`abort` subset.
pub mod stdlib;
/// SJIS <-> ASCII conversion (`strcpy_sjis`/`strcpy_ascii`).
pub mod sjis;
/// C ABI sockets + `inet_*` over `prussia_net`.
pub mod socket;
/// EE on-screen debug console (`ee/debug` scr_* + callstack).
pub mod scr;
/// Sampling/arc profiler (`ee/libprofglue` gmon.out + `_mcount`).
pub mod prof;
