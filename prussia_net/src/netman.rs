//! Minimal NETMAN IOP client (`ee/network/netman` RPC client,
//! AFL 2.0): bind + init, ioctl passthrough, MAC address and
//! link-status queries. The EE-side packet-ring registration
//! (`REG_NETWORK_STACK`) belongs to the EE-lwIP architecture and
//! is intentionally not done here — the ps2ips stack owns its
//! netdev directly.
//!
//! Single-threaded like the rest of this crate's IOP clients:
//! one static client, no locking (the ps2ips client in the
//! parent module serializes its own calls).

use crate::{NetError, Result};
use core::ptr;
use prussia_sif::rpc::Client;

/// NETMAN RPC service id (`NETMAN_RPC_NUMBER`).
pub const NETMAN_RPC_NUMBER: i32 = 0x4239;

/// `NETMAN_NETIF_IOCTL_ETH_GET_MAC`.
pub const IOCTL_ETH_GET_MAC: u32 = 0x1000;
/// `NETMAN_NETIF_IOCTL_GET_LINK_STATUS`.
pub const IOCTL_GET_LINK_STATUS: u32 = 0x3000;
/// Link state up (ioctl result code).
pub const LINK_STATE_UP: i32 = 1;
/// Link state down (ioctl result code).
pub const LINK_STATE_DOWN: i32 = 0;

const FUNC_INIT: i32 = 0;
const FUNC_IOCTL: i32 = 4;

#[repr(C)]
struct IoctlPkt {
    command: u32,
    args: [u8; 64],
    args_len: u32,
    output: *mut u8,
    length: u32,
}

#[repr(C)]
struct IoctlResult {
    result: i32,
    output: [u8; 64],
}

static mut CLIENT: Option<Client> = None;
static mut IOCTL_PKT: IoctlPkt = IoctlPkt {
    command: 0,
    args: [0; 64],
    args_len: 0,
    output: ptr::null_mut(),
    length: 0,
};
static mut IOCTL_RESULT: IoctlResult = IoctlResult {
    result: 0,
    output: [0; 64],
};
static mut INIT_RESULT: i32 = 0;

fn client() -> Result<&'static mut Client> {
    unsafe {
        (*ptr::addr_of_mut!(CLIENT))
            .as_mut()
            .ok_or(NetError(-1))
    }
}

/// Bind NETMAN and run its INIT call (`NetManInitRPCClient`
/// without the EE packet-server parts).
pub fn init() -> Result<()> {
    if client().is_ok() {
        return Ok(());
    }
    prussia_sif::rpc::init().map_err(|e| NetError(e.0))?;
    let mut found = None;
    for _ in 0..2000 {
        match Client::bind(NETMAN_RPC_NUMBER) {
            Ok(c) if c.server_bound() => {
                found = Some(c);
                break;
            }
            _ => {
                let mut spin = 0u32;
                while spin < 100_000 {
                    spin += 1;
                    core::hint::spin_loop();
                }
            }
        }
    }
    let mut c = found.ok_or(NetError(-1))?;
    let result = unsafe { &mut *ptr::addr_of_mut!(INIT_RESULT) };
    let recv = unsafe { core::slice::from_raw_parts_mut(result as *mut i32 as *mut u8, 4) };
    c.call(FUNC_INIT, &[], recv).map_err(|e| NetError(e.0))?;
    if *result != 0 {
        return Err(NetError(*result));
    }
    unsafe {
        *ptr::addr_of_mut!(CLIENT) = Some(c);
    }
    Ok(())
}

/// NETMAN ioctl (`NetManIoctl`): `args` (<=64 bytes) go in the
/// request packet; the IOP result code is returned and up to
/// `out.len()` bytes are copied from the inline result area.
pub fn ioctl(command: u32, args: &[u8], out: &mut [u8]) -> Result<i32> {
    let c = client()?;
    if args.len() > 64 || out.len() > 64 {
        return Err(NetError(-22));
    }
    let pkt = unsafe { &mut *ptr::addr_of_mut!(IOCTL_PKT) };
    pkt.command = command;
    for b in pkt.args.iter_mut() {
        *b = 0;
    }
    pkt.args[..args.len()].copy_from_slice(args);
    pkt.args_len = args.len() as u32;
    pkt.output = out.as_mut_ptr();
    pkt.length = out.len() as u32;
    let send = unsafe {
        core::slice::from_raw_parts(
            pkt as *const IoctlPkt as *const u8,
            core::mem::size_of::<IoctlPkt>(),
        )
    };
    let res = unsafe { &mut *ptr::addr_of_mut!(IOCTL_RESULT) };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(
            res as *mut IoctlResult as *mut u8,
            core::mem::size_of::<IoctlResult>(),
        )
    };
    c.call(FUNC_IOCTL, send, recv).map_err(|e| NetError(e.0))?;
    let n = core::cmp::min(out.len(), 64);
    out[..n].copy_from_slice(&res.output[..n]);
    Ok(res.result)
}

/// MAC address of the main NETMAN network device.
pub fn get_mac_address() -> Result<[u8; 6]> {
    let mut out = [0u8; 8];
    ioctl(IOCTL_ETH_GET_MAC, &[], &mut out)?;
    Ok([out[0], out[1], out[2], out[3], out[4], out[5]])
}

/// Link state of the main NETMAN network device
/// ([`LINK_STATE_UP`]/[`LINK_STATE_DOWN`]).
pub fn link_status() -> Result<i32> {
    let mut out = [0u8; 4];
    ioctl(IOCTL_GET_LINK_STATUS, &[], &mut out)
}
