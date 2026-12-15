//! Peripheral RPC clients: CDVD (with EE callback thread),
//! memory card (fileio subset in [`mc`] and full libmc RPC in
//! [`mc_rpc`]), HDD/APA partitions over fileXio in [`hdd`],
//! USB camera in [`camera`], SECR security in [`secr`], SIOR
//! serial server in [`sior`], poweroff.

#![no_std]
#![deny(missing_docs)]

/// AHX music player client (over the IOP AHX RPC server).
pub mod ahx;
/// USB camera client (libps2cam).
pub mod camera;
pub mod cdvd;
/// HDD/APA partition management (libhdd over fileXio).
pub mod hdd;
pub mod mc;
/// Full libmc RPC client (mcman/mcserv protocols).
pub mod mc_rpc;
/// USB keyboard client (libkbd over the `usbkbd:` device).
pub mod keyboard;
/// Multitap client (libmtap over the mtapman RPC servers).
pub mod multitap;
/// Remote-control client for the rmman2 flavor (librm type-2).
pub mod remote2;
/// Remote-control client (librm over the rmman RPC).
pub mod remote;
/// USB mouse client (libmouse over the PS2Mouse LDD server).
pub mod mouse;
pub mod poweroff;
/// SECR KELF security client (libsecr).
pub mod secr;
/// SIOR EE serial RPC server.
pub mod sior;
