//! Peripheral RPC clients: CDVD, memory card (via fileio), poweroff.
//! HDD support is deferred (no samples in V1; see spec).

#![no_std]
#![deny(missing_docs)]

pub mod cdvd;
pub mod mc;
pub mod poweroff;
