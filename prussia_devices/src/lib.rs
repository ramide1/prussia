//! Peripheral RPC clients: CDVD (with EE callback thread),
//! memory card (fileio subset in [`mc`] and full libmc RPC in
//! [`mc_rpc`]), HDD/APA partitions over fileXio in [`hdd`],
//! poweroff.

#![no_std]
#![deny(missing_docs)]

pub mod cdvd;
/// HDD/APA partition management (libhdd over fileXio).
pub mod hdd;
pub mod mc;
/// Full libmc RPC client (mcman/mcserv protocols).
pub mod mc_rpc;
pub mod poweroff;
