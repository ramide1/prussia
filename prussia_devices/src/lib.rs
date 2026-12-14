//! Peripheral RPC clients: CDVD (with EE callback thread),
//! memory card (fileio subset in [`mc`] and full libmc RPC in
//! [`mc_rpc`]), poweroff. HDD (libhdd over fileXio) is deferred
//! pending the fileXio client and DEV9/ATA IOP drivers.

#![no_std]
#![deny(missing_docs)]

pub mod cdvd;
pub mod mc;
/// Full libmc RPC client (mcman/mcserv protocols).
pub mod mc_rpc;
pub mod poweroff;
