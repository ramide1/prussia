//! `NET_configuration` IOP module (ps2sdk
//! `iop/network/netcnf` port, v2.30 / SDK 3.1.0 based):
//! the NETCNF.DAT / net.db configuration database engine.
//!
//! The module registers the `netcnf` v1.32 library exports
//! (`sceNetCnf*`): entry CRUD over the plain-text index file
//! (mc:/pfs: paths mapped to `/BWNETCNF/BWNETCNF` /
//! `/etc/network/net.db`), XOR-obfuscated attach-config
//! files keyed by the console iLink ID (`sceCdRI`), the
//! environment bump-allocator parser that materializes
//! `sceNetCnfEnv_t` trees (root/pairs/interfaces/dial/
//! routes/nameservers/unknowns), the matching serializer,
//! address/chat-script converters, capacity/provider
//! checks, and the callback file layer (`sceNetCnfSetCallback`)
//! used by the EE-side network stack. All entry points are
//! serialized with one semaphore like upstream.
//!
//! Transliterated from ps2sdk `netcnf.c` `_IOP` paths
//! (Academic Free License 2.0). Deviations (documented):
//! the XOR key index wraps modulo the 24-byte key buffer
//! (upstream reads two bytes past it); `%S` SJIS pairs are
//! emitted byte-faithfully (upstream duplicates the first
//! byte); `strcpy`-class helpers are bounded by the real
//! destination capacities passed in; the module-info
//! `newflags` tweak is skipped (not passed to `iop_main`);
//! missing-digit scans in combination-path handling return
//! `-11` instead of walking off the string.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! netcnf.irx target/iop/release/prussia_iop_netcnf`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocHeapMemory, CreateHeap, CreateSema, DeleteHeap, DeleteSema, FreeHeapMemory,
    RegisterLibraryEntries, ReleaseLibraryEntries, SignalSema, WaitSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_rt::imports::{
    iomanX_chstat, iomanX_close, iomanX_dclose, iomanX_devctl, iomanX_dopen, iomanX_dread,
    iomanX_getstat, iomanX_lseek, iomanX_mkdir, iomanX_open, iomanX_read, iomanX_remove,
    iomanX_rename, iomanX_rmdir, iomanX_sync, iomanX_write, printf, sceCdRI, IoxDirent, IoxStat,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};
use prussia_iop_kernel::imports::DelayThread;

irx_id!("NET_configuration", 2, 30);

const EPERM: i32 = 1;
const ENOENT: i32 = 2;
const EIO: i32 = 5;
const EINVAL: i32 = 22;
const SA_THPRI: u32 = 0x001;

// ---------- public wire types (netcnf.h) ----------

/// `sceNetCnfList_t` (520 bytes).
#[repr(C)]
pub struct NetCnfList {
    /// Entry type.
    pub typ: i32,
    /// Status.
    pub stat: i32,
    /// System name.
    pub sys_name: [u8; 256],
    /// User name.
    pub usr_name: [u8; 256],
}

const _: () = assert!(core::mem::size_of::<NetCnfList>() == 520);

/// `sceNetCnfAddress_t` (20 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct NetCnfAddress {
    /// Reserved.
    pub reserved: i32,
    /// Address bytes (network order in data[3..0] usage).
    pub data: [u8; 16],
}

/// `sceNetCnfCommand_t`.
#[repr(C)]
pub struct NetCnfCommand {
    /// Next command.
    pub forw: *mut NetCnfCommand,
    /// Previous command.
    pub back: *mut NetCnfCommand,
    /// Command code.
    pub code: i32,
}

/// `sceNetCnfUnknown_t`.
#[repr(C)]
pub struct NetCnfUnknown {
    /// Next.
    pub forw: *mut NetCnfUnknown,
    /// Previous.
    pub back: *mut NetCnfUnknown,
}

/// `sceNetCnfUnknownList_t`.
#[repr(C)]
#[derive(Default)]
pub struct NetCnfUnknownList {
    /// Head.
    pub head: *mut NetCnfUnknown,
    /// Tail.
    pub tail: *mut NetCnfUnknown,
}

/// Open callback type.
pub type NetCnfOpenFn =
    extern "C" fn(*const u8, *const u8, i32, i32, *mut i32) -> i32;
/// Read callback type.
pub type NetCnfReadFn =
    extern "C" fn(i32, *const u8, *const u8, *mut c_void, i32, i32) -> i32;
/// Close callback type.
pub type NetCnfCloseFn = extern "C" fn(i32) -> i32;

/// `sceNetCnfCallback_t`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct NetCnfCallback {
    /// Callback type (0 none / 1 mc / 2 ext).
    pub typ: i32,
    /// Open hook.
    pub open: Option<NetCnfOpenFn>,
    /// Read hook.
    pub read: Option<NetCnfReadFn>,
    /// Close hook.
    pub close: Option<NetCnfCloseFn>,
}

/// `sceNetCnfInterface_want_allow` (76 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct NetCnfWantAllow {
    /// MRU negotiation flag byte.
    pub mru_nego: u8,
    /// ACCM negotiation flag byte.
    pub accm_nego: u8,
    /// Magic negotiation flag byte.
    pub magic_nego: u8,
    /// PRC negotiation flag byte.
    pub prc_nego: u8,
    /// ACC negotiation flag byte.
    pub acc_nego: u8,
    /// Address negotiation flag byte.
    pub address_nego: u8,
    /// VJCOMP negotiation flag byte.
    pub vjcomp_nego: u8,
    /// DNS1 negotiation flag byte.
    pub dns1_nego: u8,
    /// DNS2 negotiation flag byte.
    pub dns2_nego: u8,
    /// Reserved nego bytes.
    pub reserved_nego: [u8; 7],
    /// MRU value.
    pub mru: u16,
    /// Padding to the accm word (upstream layout).
    pub _pad: u16,
    /// ACCM value.
    pub accm: u32,
    /// Auth method.
    pub auth: u8,
    /// f_mru flag.
    pub f_mru: u8,
    /// f_accm flag.
    pub f_accm: u8,
    /// f_auth flag.
    pub f_auth: u8,
    /// IP address string.
    pub ip_address: *mut u8,
    /// IP mask string.
    pub ip_mask: *mut u8,
    /// DNS1 string.
    pub dns1: *mut u8,
    /// DNS2 string.
    pub dns2: *mut u8,
    /// Reserved values.
    pub reserved_value: [u32; 8],
}

const _: () = assert!(core::mem::size_of::<NetCnfWantAllow>() == 76);

/// `sceNetCnfInterface_t` (352 bytes).
#[repr(C)]
pub struct NetCnfInterface {
    /// Interface type.
    pub typ: i32,
    /// Vendor string.
    pub vendor: *mut u8,
    /// Product string.
    pub product: *mut u8,
    /// Location string.
    pub location: *mut u8,
    /// DHCP enable.
    pub dhcp: u8,
    /// DHCP host name string.
    pub dhcp_host_name: *mut u8,
    /// DHCP host name NUL-terminated flag.
    pub dhcp_host_name_null_terminated: u8,
    /// DHCP release-on-stop flag.
    pub dhcp_release_on_stop: u8,
    /// Address string.
    pub address: *mut u8,
    /// Netmask string.
    pub netmask: *mut u8,
    /// Chat additional string.
    pub chat_additional: *mut u8,
    /// Redial count.
    pub redial_count: i32,
    /// Redial interval.
    pub redial_interval: i32,
    /// Outside number string.
    pub outside_number: *mut u8,
    /// Outside delay string.
    pub outside_delay: *mut u8,
    /// Phone numbers (10).
    pub phone_numbers: [*mut u8; 10],
    /// Answer mode.
    pub answer_mode: u8,
    /// Answer timeout.
    pub answer_timeout: i32,
    /// Dialing type.
    pub dialing_type: i32,
    /// Chat login string.
    pub chat_login: *mut u8,
    /// Auth name string.
    pub auth_name: *mut u8,
    /// Auth key string.
    pub auth_key: *mut u8,
    /// Peer name string.
    pub peer_name: *mut u8,
    /// Peer key string.
    pub peer_key: *mut u8,
    /// LCP timeout.
    pub lcp_timeout: i32,
    /// IPCP timeout.
    pub ipcp_timeout: i32,
    /// Idle timeout.
    pub idle_timeout: i32,
    /// Connect timeout.
    pub connect_timeout: i32,
    /// Want side.
    pub want: NetCnfWantAllow,
    /// Allow side.
    pub allow: NetCnfWantAllow,
    /// Log flags.
    pub log_flags: i32,
    /// Force CHAP type.
    pub force_chap_type: u8,
    /// Omit empty frame flag.
    pub omit_empty_frame: u8,
    /// PPPoE flag.
    pub pppoe: u8,
    /// PPPoE host-uniq auto flag.
    pub pppoe_host_uniq_auto: u8,
    /// PPPoE reserved.
    pub pppoe_reserved: [u8; 2],
    /// PPPoE service name.
    pub pppoe_service_name: *mut u8,
    /// PPPoE AC name.
    pub pppoe_ac_name: *mut u8,
    /// MTU.
    pub mtu: i32,
    /// LCP max configure.
    pub lcp_max_configure: u8,
    /// LCP max terminate.
    pub lcp_max_terminate: u8,
    /// IPCP max configure.
    pub ipcp_max_configure: u8,
    /// IPCP max terminate.
    pub ipcp_max_terminate: u8,
    /// Auth timeout.
    pub auth_timeout: u8,
    /// Auth max failure.
    pub auth_max_failure: u8,
    /// Reserved.
    pub reserved: [u8; 6],
    /// PHY config.
    pub phy_config: i32,
    /// Command list head.
    pub cmd_head: *mut NetCnfCommand,
    /// Command list tail.
    pub cmd_tail: *mut NetCnfCommand,
    /// Unknown keywords.
    pub unknown_list: NetCnfUnknownList,
}

const _: () = assert!(core::mem::offset_of!(NetCnfInterface, want) == 144);
const _: () = assert!(core::mem::offset_of!(NetCnfInterface, allow) == 220);
const _: () = assert!(core::mem::offset_of!(NetCnfInterface, log_flags) == 296);
const _: () = assert!(core::mem::size_of::<NetCnfInterface>() == 352);

/// `sceNetCnfDial_t` (36 bytes).
#[repr(C)]
#[derive(Default)]
pub struct NetCnfDial {
    /// Tone dial string.
    pub tone_dial: *mut u8,
    /// Pulse dial string.
    pub pulse_dial: *mut u8,
    /// Any dial string.
    pub any_dial: *mut u8,
    /// Chat init string.
    pub chat_init: *mut u8,
    /// Chat dial string.
    pub chat_dial: *mut u8,
    /// Chat answer string.
    pub chat_answer: *mut u8,
    /// Redial string.
    pub redial_string: *mut u8,
    /// Unknown keywords.
    pub unknown_list: NetCnfUnknownList,
}

/// `sceNetCnfCtl_t`.
#[repr(C)]
pub struct NetCnfCtl {
    /// Dial section.
    pub dial: *mut NetCnfDial,
    /// Interface section.
    pub ifc: *mut NetCnfInterface,
    /// Pair id.
    pub id: i32,
    /// Phone index.
    pub phone_index: i32,
    /// Redial index.
    pub redial_index: i32,
    /// Interface name.
    pub interface: [u8; 9],
}

/// `sceNetCnfPair_t` (44 bytes).
#[repr(C)]
pub struct NetCnfPair {
    /// Next pair.
    pub forw: *mut NetCnfPair,
    /// Previous pair (root when tail).
    pub back: *mut NetCnfPair,
    /// Display name.
    pub display_name: *mut u8,
    /// Attach interface file name.
    pub attach_ifc: *mut u8,
    /// Attach device file name.
    pub attach_dev: *mut u8,
    /// Loaded interface.
    pub ifc: *mut NetCnfInterface,
    /// Loaded device interface.
    pub dev: *mut NetCnfInterface,
    /// Unknown keywords.
    pub unknown_list: NetCnfUnknownList,
    /// Control section.
    pub ctl: *mut NetCnfCtl,
}

const _: () = assert!(core::mem::size_of::<NetCnfPair>() == 40);

/// `sceNetCnfRoot_t` (44 bytes).
#[repr(C)]
pub struct NetCnfRoot {
    /// Pair head.
    pub pair_head: *mut NetCnfPair,
    /// Pair tail.
    pub pair_tail: *mut NetCnfPair,
    /// Format version.
    pub version: i32,
    /// Chat additional string.
    pub chat_additional: *mut u8,
    /// Redial count.
    pub redial_count: i32,
    /// Redial interval.
    pub redial_interval: i32,
    /// Outside number string.
    pub outside_number: *mut u8,
    /// Outside delay string.
    pub outside_delay: *mut u8,
    /// Dialing type.
    pub dialing_type: i32,
    /// Unknown keywords.
    pub unknown_list: NetCnfUnknownList,
}

const _: () = assert!(core::mem::size_of::<NetCnfRoot>() == 44);

/// `sceNetCnfEnv_t` (2160 bytes; caller-allocated).
#[repr(C)]
pub struct NetCnfEnv {
    /// Directory name (index file path set by handle_fname).
    pub dir_name: *const u8,
    /// Argument file name.
    pub arg_fname: *const u8,
    /// Arena base.
    pub mem_base: *mut c_void,
    /// Arena bump pointer.
    pub mem_ptr: *mut c_void,
    /// Arena end.
    pub mem_last: *mut c_void,
    /// Request kind (1 = netcnf+attach, 2 = attach only).
    pub req: i32,
    /// Parsed root.
    pub root: *mut NetCnfRoot,
    /// Parsed interface (single-ifc loads).
    pub ifc: *mut NetCnfInterface,
    /// Skip magic check flag.
    pub f_no_check_magic: i32,
    /// Skip XOR decode flag.
    pub f_no_decode: i32,
    /// Verbose flag.
    pub f_verbose: i32,
    /// File error count.
    pub file_err: i32,
    /// Alloc error count.
    pub alloc_err: i32,
    /// Syntax error count.
    pub syntax_err: i32,
    /// Current file name (for diagnostics).
    pub fname: *const u8,
    /// Current line number.
    pub lno: i32,
    /// Line buffer.
    pub lbuf: [u8; 1024],
    /// String scratch buffer.
    pub dbuf: [u8; 1024],
    /// Token count in lbuf.
    pub ac: i32,
    /// Token pointers into lbuf.
    pub av: [*const u8; 11],
}

const _: () = assert!(core::mem::offset_of!(NetCnfEnv, lbuf) == 64);
const _: () = assert!(core::mem::size_of::<NetCnfEnv>() == 2160);

/// `sceNetCnfRoutingEntry_t` (84 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct NetCnfRoutingEntry {
    /// Destination address.
    pub dstaddr: NetCnfAddress,
    /// Gateway address.
    pub gateway: NetCnfAddress,
    /// Genmask address.
    pub genmask: NetCnfAddress,
    /// Flags.
    pub flags: i32,
    /// MSS.
    pub mss: i32,
    /// Window.
    pub window: i32,
    /// Interface name.
    pub interface: [u8; 9],
}

const _: () = assert!(core::mem::size_of::<NetCnfRoutingEntry>() == 84);

/// `route_t`.
#[repr(C)]
struct RouteRec {
    cmd: NetCnfCommand,
    re: NetCnfRoutingEntry,
}

/// `nameserver_t`.
#[repr(C)]
struct NameserverRec {
    cmd: NetCnfCommand,
    address: NetCnfAddress,
}

/// `struct netcnf_option`.
#[repr(C)]
struct NetCnfOption {
    typ: i32,
    offset: i32,
    key: *const u8,
}

const OPT_NET_CNF: &[NetCnfOption] = &[
    NetCnfOption { typ: 112, offset: 12, key: b"chat_additional\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 16, key: b"redial_count\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 20, key: b"redial_interval\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 24, key: b"outside_number\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 28, key: b"outside_delay\0".as_ptr() },
    NetCnfOption { typ: 68, offset: 32, key: b"dialing_type\0".as_ptr() },
    NetCnfOption { typ: 0, offset: 0, key: core::ptr::null() },
];
const OPT_ATTACH_CNF: &[NetCnfOption] = &[
    NetCnfOption { typ: 84, offset: 0, key: b"type\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 4, key: b"vendor\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 8, key: b"product\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 12, key: b"location\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 16, key: b"dhcp\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 20, key: b"dhcp_host_name\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 24, key: b"dhcp_host_name_null_terminated\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 25, key: b"dhcp_release_on_stop\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 28, key: b"address\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 32, key: b"netmask\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 36, key: b"chat_additional\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 40, key: b"redial_count\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 44, key: b"redial_interval\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 48, key: b"outside_number\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 52, key: b"outside_delay\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 96, key: b"answer_mode\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 100, key: b"answer_timeout\0".as_ptr() },
    NetCnfOption { typ: 68, offset: 104, key: b"dialing_type\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 108, key: b"chat_login\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 112, key: b"auth_name\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 116, key: b"auth_key\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 120, key: b"peer_name\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 124, key: b"peer_key\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 128, key: b"lcp_timeout\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 132, key: b"ipcp_timeout\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 136, key: b"idle_timeout\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 140, key: b"connect_timeout\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 144, key: b"want.mru_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 145, key: b"want.accm_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 146, key: b"want.magic_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 147, key: b"want.prc_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 148, key: b"want.acc_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 149, key: b"want.address_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 150, key: b"want.vjcomp_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 151, key: b"want.dns1_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 152, key: b"want.dns2_nego\0".as_ptr() },
    NetCnfOption { typ: 77, offset: 160, key: b"want.mru\0".as_ptr() },
    NetCnfOption { typ: 67, offset: 164, key: b"want.accm\0".as_ptr() },
    NetCnfOption { typ: 65, offset: 168, key: b"want.auth\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 172, key: b"want.ip_address\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 176, key: b"want.ip_mask\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 180, key: b"want.dns1\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 184, key: b"want.dns2\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 220, key: b"allow.mru_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 221, key: b"allow.accm_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 222, key: b"allow.magic_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 223, key: b"allow.prc_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 224, key: b"allow.acc_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 225, key: b"allow.address_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 226, key: b"allow.vjcomp_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 227, key: b"allow.dns1_nego\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 228, key: b"allow.dns2_nego\0".as_ptr() },
    NetCnfOption { typ: 77, offset: 236, key: b"allow.mru\0".as_ptr() },
    NetCnfOption { typ: 67, offset: 240, key: b"allow.accm\0".as_ptr() },
    NetCnfOption { typ: 65, offset: 244, key: b"allow.auth\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 248, key: b"allow.ip_address\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 252, key: b"allow.ip_mask\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 256, key: b"allow.dns1\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 260, key: b"allow.dns2\0".as_ptr() },
    NetCnfOption { typ: 76, offset: 296, key: b"log_flags\0".as_ptr() },
    NetCnfOption { typ: 99, offset: 300, key: b"force_chap_type\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 301, key: b"omit_empty_frame\0".as_ptr() },
    NetCnfOption { typ: 80, offset: 332, key: b"phy_config\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 302, key: b"pppoe\0".as_ptr() },
    NetCnfOption { typ: 98, offset: 303, key: b"pppoe_host_uniq_auto\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 308, key: b"pppoe_service_name\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 312, key: b"pppoe_ac_name\0".as_ptr() },
    NetCnfOption { typ: 52, offset: 316, key: b"mtu\0".as_ptr() },
    NetCnfOption { typ: 49, offset: 324, key: b"auth_timeout\0".as_ptr() },
    NetCnfOption { typ: 49, offset: 321, key: b"lcp_max_terminate\0".as_ptr() },
    NetCnfOption { typ: 49, offset: 323, key: b"ipcp_max_terminate\0".as_ptr() },
    NetCnfOption { typ: 49, offset: 320, key: b"lcp_max_configure\0".as_ptr() },
    NetCnfOption { typ: 49, offset: 322, key: b"ipcp_max_configure\0".as_ptr() },
    NetCnfOption { typ: 49, offset: 325, key: b"auth_max_failure\0".as_ptr() },
    NetCnfOption { typ: 0, offset: 0, key: core::ptr::null() },
];
const OPT_DIAL_CNF: &[NetCnfOption] = &[
    NetCnfOption { typ: 112, offset: 12, key: b"chat_init\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 16, key: b"chat_dial\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 20, key: b"chat_answer\0".as_ptr() },
    NetCnfOption { typ: 112, offset: 24, key: b"redial_string\0".as_ptr() },
    NetCnfOption { typ: 0, offset: 0, key: core::ptr::null() },
];

// ---------- globals ----------

/// Callback handle slot (`netcnf_callback_handle_info`).
#[repr(C)]
#[derive(Clone, Copy)]
struct CallbackHandleInfo {
    fd: i32,
    device: [u8; 16],
    pathname: [u8; 256],
    buf: *mut c_void,
    filesize: i32,
    bufpos: i32,
    allocstate: i32,
}

struct Globals {
    semid: i32,
    netcnf_heap: *mut c_void,
    no_check_capacity: i32,
    no_check_provider: i32,
    id_result: u32,
    count_list_heapptr: *mut u8,
    load_entry_heapptr: *mut u8,
    add_entry_heapptr: *mut u8,
    edit_entry_heapptr: *mut u8,
    delete_entry_heapptr: *mut u8,
    set_latest_entry_heapptr: *mut u8,
    check_special_provider_heapptr: *mut u8,
    read_check_netcnf_heapptr: *mut u8,
    callbacks_set: i32,
    callbacks: NetCnfCallback,
    callback_handle_infos: [CallbackHandleInfo; 4],
    open_callback_handle_count: i32,
    icon_value: [u8; 0x100],
    iconsys_value: [u8; 0x100],
    id_xorbuf: [u8; 24],
    id_buffer: [u8; 8],
    ifc_buffer: [u8; 0x3E8],
    arg_fname: [u8; 0x400],
    entry_buffer: [u8; 0x400],
    netcnf_file_path: [u8; 0x100],
    dir_name: [u8; 0x100],
    combination_buf1: [u8; 0x100],
    combination_buf2: [u8; 0x100],
}

static mut GLOBALS: Globals = Globals {
    semid: 0,
    netcnf_heap: core::ptr::null_mut(),
    no_check_capacity: 0,
    no_check_provider: 0,
    id_result: 0,
    count_list_heapptr: core::ptr::null_mut(),
    load_entry_heapptr: core::ptr::null_mut(),
    add_entry_heapptr: core::ptr::null_mut(),
    edit_entry_heapptr: core::ptr::null_mut(),
    delete_entry_heapptr: core::ptr::null_mut(),
    set_latest_entry_heapptr: core::ptr::null_mut(),
    check_special_provider_heapptr: core::ptr::null_mut(),
    read_check_netcnf_heapptr: core::ptr::null_mut(),
    callbacks_set: 0,
    callbacks: NetCnfCallback {
        typ: 0,
        open: None,
        read: None,
        close: None,
    },
    callback_handle_infos: [CallbackHandleInfo {
        fd: -1,
        device: [0; 16],
        pathname: [0; 256],
        buf: core::ptr::null_mut(),
        filesize: 0,
        bufpos: 0,
        allocstate: 0,
    }; 4],
    open_callback_handle_count: 0,
    icon_value: [0; 0x100],
    iconsys_value: [0; 0x100],
    id_xorbuf: [0; 24],
    id_buffer: [0; 8],
    ifc_buffer: [0; 0x3E8],
    arg_fname: [0; 0x400],
    entry_buffer: [0; 0x400],
    netcnf_file_path: [0; 0x100],
    dir_name: [0; 0x100],
    combination_buf1: [0; 0x100],
    combination_buf2: [0; 0x100],
};

#[inline(never)]
fn g() -> *mut Globals {
    core::hint::black_box(core::ptr::addr_of_mut!(GLOBALS))
}

// Single-site literal helpers (srxfixup HI16/LO16 pairing:
// a literal materialized twice in one function, or in a
// compiler-cloned block, breaks pairing).
#[inline(never)]
fn msg_line_prefix() -> *const u8 {
    core::hint::black_box(b"netcnf: \"%s\" line %d: \0".as_ptr())
}

#[inline(never)]
fn msg_tmp_ext() -> *const u8 {
    core::hint::black_box(b".tmp\0".as_ptr())
}

#[inline(never)]
fn msg_bwnetcnf_dir() -> *const u8 {
    core::hint::black_box(b"/BWNETCNF\0".as_ptr())
}

#[inline(never)]
fn msg_etc_network() -> *const u8 {
    core::hint::black_box(b"/etc/network\0".as_ptr())
}

#[inline(never)]
fn msg_dot() -> *const u8 {
    core::hint::black_box(b".\0".as_ptr())
}

#[inline(never)]
fn msg_dotdot() -> *const u8 {
    core::hint::black_box(b"..\0".as_ptr())
}

#[inline(never)]
fn msg_sony_magic() -> *const u8 {
    core::hint::black_box(b"# <Sony Computer Entertainment Inc.>\0".as_ptr())
}

#[inline(never)]
fn msg_decoding_error() -> *const u8 {
    core::hint::black_box(b"netcnf: decoding error (magic=\"\0".as_ptr())
}

#[inline(never)]
fn msg_phone_fmt() -> *const u8 {
    core::hint::black_box(b"phone_number%d \"%S\"\n\0".as_ptr())
}

#[inline(never)]
fn msg_dat_ext() -> *const u8 {
    core::hint::black_box(b".dat\0".as_ptr())
}

#[inline(never)]
fn msg_cnf_ext() -> *const u8 {
    core::hint::black_box(b".cnf\0".as_ptr())
}

#[inline(never)]
fn msg_percent_c() -> *const u8 {
    core::hint::black_box(b"%c\0".as_ptr())
}

#[inline(never)]
fn msg_any() -> *const u8 {
    core::hint::black_box(b"any\0".as_ptr())
}

#[inline(never)]
fn dir_is_mc(s: *const u8) -> bool {
    cstr_starts(s, b"mc")
}

#[inline(never)]
fn dir_is_pfs(s: *const u8) -> bool {
    cstr_starts(s, b"pfs")
}

#[inline(never)]
fn sem_lock() {
    unsafe {
        WaitSema((*g()).semid);
    }
}

#[inline(never)]
fn sem_unlock() {
    unsafe {
        SignalSema((*g()).semid);
    }
}

// ---------- C-string helpers ----------

#[inline(never)]
fn cstr_len(s: *const u8) -> usize {
    let mut n = 0usize;
    while unsafe { *s.add(n) } != 0 {
        n += 1;
    }
    n
}

#[inline(never)]
fn cstr_eq(a: *const u8, b: *const u8) -> bool {
    let mut i = 0usize;
    loop {
        let (ca, cb) = unsafe { (*a.add(i), *b.add(i)) };
        if ca != cb {
            return false;
        }
        if ca == 0 {
            return true;
        }
        i += 1;
    }
}

#[inline(never)]
fn cstr_starts(s: *const u8, lit: &[u8]) -> bool {
    let mut i = 0usize;
    while i < lit.len() {
        if unsafe { *s.add(i) } != lit[i] {
            return false;
        }
        i += 1;
    }
    true
}

#[inline(never)]
fn cstr_ncmp(a: *const u8, b: *const u8, n: usize) -> bool {
    let mut i = 0usize;
    while i < n {
        let (ca, cb) = unsafe { (*a.add(i), *b.add(i)) };
        if ca != cb {
            return false;
        }
        if ca == 0 {
            return true;
        }
        i += 1;
    }
    true
}

#[inline(never)]
fn cstr_copy(dst: *mut u8, src: *const u8) {
    let mut i = 0usize;
    loop {
        let c = unsafe { *src.add(i) };
        unsafe { *dst.add(i) = c };
        if c == 0 {
            break;
        }
        i += 1;
    }
}

#[inline(never)]
fn cstr_cat(dst: *mut u8, src: *const u8) {
    let base = cstr_len(dst);
    cstr_copy(unsafe { dst.add(base) }, src);
}

#[inline(never)]
fn cstrtol(s: *const u8) -> i64 {
    let mut i = 0usize;
    let mut neg = false;
    if unsafe { *s } == b'-' {
        neg = true;
        i += 1;
    }
    let mut val: i64 = 0;
    loop {
        let c = unsafe { *s.add(i) };
        if c.is_ascii_digit() {
            val = val * 10 + (c - b'0') as i64;
            i += 1;
        } else {
            break;
        }
    }
    if neg {
        -val
    } else {
        val
    }
}

#[inline(never)]
fn do_safe_strcpy(dst: *mut u8, maxlen: usize, src: *const u8, linenum: i32) {
    if cstr_len(src) >= maxlen {
        unsafe { printf(b"[netcnf] strcpy failed(%d)\n\0".as_ptr(), linenum) };
        return;
    }
    cstr_copy(dst, src);
}

#[inline(never)]
fn do_safe_strcat(dst: *mut u8, maxlen: usize, src: *const u8, linenum: i32) {
    if cstr_len(dst) + cstr_len(src) >= maxlen {
        unsafe { printf(b"[netcnf] strcat failed(%d)\n\0".as_ptr(), linenum) };
        return;
    }
    cstr_cat(dst, src);
}

#[inline(never)]
fn do_safe_make_pathname(dst: *mut u8, maxlen: usize, srcdir: *const u8, srcbase: *const u8) {
    if cstr_len(srcdir) + cstr_len(srcbase) + 1 >= maxlen {
        unsafe { printf(b"[netcnf] make_pathname failed\n\0".as_ptr()) };
        return;
    }
    cstr_copy(dst, srcdir);
    cstr_cat(dst, b"/\0".as_ptr());
    cstr_cat(dst, srcbase);
}

#[inline(never)]
fn do_safe_make_name(dst: *mut u8, maxlen: usize, src1: *const u8, src2: *const u8) {
    if cstr_len(src1) + cstr_len(src2) >= maxlen {
        unsafe { printf(b"[netcnf] make_name failed\n\0".as_ptr()) };
        return;
    }
    cstr_copy(dst, src1);
    cstr_cat(dst, src2);
}

// ---------- heap ----------

#[inline(never)]
fn do_init_heap() -> i32 {
    let heap = unsafe { (*g()).netcnf_heap };
    if !heap.is_null() {
        return -2;
    }
    let h = unsafe { CreateHeap(1024, 1) };
    unsafe { (*g()).netcnf_heap = h };
    if h.is_null() {
        -1
    } else {
        0
    }
}

#[inline(never)]
fn do_delete_heap() {
    unsafe {
        DeleteHeap((*g()).netcnf_heap);
        (*g()).netcnf_heap = core::ptr::null_mut();
    }
}

#[inline(never)]
fn do_alloc_heapmem(nbytes: i32) -> *mut u8 {
    if nbytes <= 0 {
        return core::ptr::null_mut();
    }
    unsafe { AllocHeapMemory((*g()).netcnf_heap, nbytes as usize) as *mut u8 }
}

#[inline(never)]
fn do_free_heapmem(ptr: *mut u8) {
    if !ptr.is_null() {
        unsafe { FreeHeapMemory((*g()).netcnf_heap, ptr as *mut c_void) };
    }
}

// ---------- XOR-obfuscated attach files ----------

#[inline(never)]
fn do_read_ilink_id() -> i32 {
    let mut i = 0;
    while i < 20 {
        unsafe {
            (*g()).id_result = 0;
            let idbuf = (*g()).id_buffer.as_mut_ptr();
            let res_ptr = core::ptr::addr_of_mut!((*g()).id_result);
            if sceCdRI(idbuf, res_ptr) == 1 && *res_ptr == 0 {
                return 0;
            }
        }
        unsafe { DelayThread(100000) };
        i += 1;
    }
    -13
}

#[inline(never)]
fn do_init_xor_magic(in_id_buf: *const u8) {
    let idbuf = unsafe { (*g()).id_buffer.as_ptr() };
    let xb = unsafe { (*g()).id_xorbuf.as_mut_ptr() };
    let _ = in_id_buf;
    let mut i = 0usize;
    while i + 1 < 8 {
        let b = unsafe { *idbuf.add(i) };
        unsafe {
            *xb.add(i * 3 + 2) = (b >> 5) + 1;
            *xb.add(i * 3 + 3) = ((b >> 2) & 7) + 1;
            *xb.add(i * 3 + 4) = (b & 3) + 1;
        }
        i += 1;
    }
}

#[inline(never)]
fn xor_key_byte(xorind: usize) -> u8 {
    // Upstream indexes g_id_xorbuf[xorind + 2] with xorind in
    // 0..24 (two bytes past the array); wrap modulo 24 (the
    // wrapped slots are the never-written zero bytes).
    unsafe { (*g()).id_xorbuf[(xorind + 2) % 24] }
}

#[inline(never)]
fn magic_shift_write2(mut v: i32, mut buflen: i32) -> i32 {
    while buflen != 0 {
        v = ((v as u8 >> 7) as i32) | (v << 1);
        buflen -= 1;
    }
    v as u8 as i32
}

#[inline(never)]
fn magic_shift_read2(mut v: i32, mut buflen: i32) -> i32 {
    while buflen != 0 {
        v = ((v as u8 >> 1) as i32) | (v << 7);
        buflen -= 1;
    }
    v as u8 as i32
}

#[inline(never)]
fn magic_shift_write1(mut v: i32, mut buflen: i32) -> i32 {
    while buflen != 0 {
        v = (((v as u16) >> 15) as i32) | (v << 1);
        buflen -= 1;
    }
    v as u16 as i32
}

#[inline(never)]
fn magic_shift_read1(mut v: i32, mut buflen: i32) -> i32 {
    while buflen != 0 {
        v = (((v as u16) >> 1) as i32) | (v << 15);
        buflen -= 1;
    }
    v as u16 as i32
}

#[inline(never)]
fn do_read_netcnf_decode(netcnf_path: *const u8, netcnf_heap_ptr: *mut *mut u8) -> i32 {
    unsafe { *netcnf_heap_ptr = core::ptr::null_mut() };
    let result = do_read_ilink_id();
    if result < 0 {
        return result;
    }
    do_init_xor_magic(core::ptr::null());
    let fd = do_open_netcnf(netcnf_path, 1, 0);
    if fd < 0 {
        return if fd == -EIO { -18 } else { -3 };
    }
    let netcnf_size = do_filesize_netcnf(fd);
    if netcnf_size < 0 {
        do_close_netcnf(fd);
        return netcnf_size;
    }
    let heapmem = do_alloc_heapmem(netcnf_size + 1);
    unsafe { *netcnf_heap_ptr = heapmem };
    if heapmem.is_null() {
        do_close_netcnf(fd);
        return -2;
    }
    let mut xorind1: usize = 0;
    let mut readres: i32 = 0;
    let mut i = 0i32;
    while i < netcnf_size {
        readres = do_readfile_netcnf(fd, unsafe { heapmem.add(i as usize) }, 2);
        if readres < 0 {
            break;
        }
        unsafe {
            let w = core::ptr::read_unaligned(heapmem.add(i as usize) as *const u16);
            let w2 = magic_shift_read1((w ^ 0xFFFF) as i32, xor_key_byte(xorind1) as i32);
            core::ptr::write_unaligned(heapmem.add(i as usize) as *mut u16, w2 as u16);
        }
        xorind1 += 1;
        if xorind1 == 24 {
            xorind1 = 0;
        }
        i += 2;
    }
    if readres >= 0 {
        if netcnf_size & 1 != 0 {
            readres = do_readfile_netcnf(fd, unsafe { heapmem.add((netcnf_size - 1) as usize) }, 1);
            if readres >= 0 {
                unsafe {
                    let p = heapmem.add((netcnf_size - 1) as usize);
                    *p = magic_shift_read2((*p ^ 0xFF) as i32, xor_key_byte(xorind1) as i32) as u8;
                }
            }
        }
        if readres >= 0 {
            unsafe { *heapmem.add(netcnf_size as usize) = 0 };
            do_close_netcnf(fd);
            return netcnf_size;
        }
    }
    do_free_heapmem(heapmem);
    unsafe { *netcnf_heap_ptr = core::ptr::null_mut() };
    do_close_netcnf(fd);
    if readres != -EIO {
        -4
    } else {
        -18
    }
}

#[inline(never)]
fn do_write_netcnf_encode(netcnf_path: *const u8, buf: *const u8, netcnf_len: i32) -> i32 {
    let result = do_read_ilink_id();
    if result < 0 {
        return result;
    }
    do_init_xor_magic(core::ptr::null());
    let fd = do_open_netcnf(netcnf_path, 1538, 511);
    if fd < 0 {
        return if fd == -EIO { -18 } else { -3 };
    }
    let mut remaining = netcnf_len;
    let mut xorind1: usize = 0;
    let mut xoroffs: i32 = 0;
    let mut writeres: i32 = 0;
    let mut offs: i32 = 0;
    while writeres >= 0 {
        while remaining >= 2 {
            let word = unsafe { core::ptr::read_unaligned(buf.add(offs as usize) as *const u16) };
            let mut flipped = magic_shift_write1(word as i32, xor_key_byte(xorind1) as i32) as u16;
            xorind1 += 1;
            if xorind1 == 24 {
                xorind1 = 0;
            }
            flipped ^= 0xFFFF;
            writeres = do_write_netcnf_no_encode(fd, &flipped as *const u16 as *const u8, 2);
            if writeres < 0 {
                break;
            }
            remaining -= 2;
            xoroffs += 2;
            offs += 2;
        }
        if writeres >= 0 && remaining == 0 {
            do_close_netcnf(fd);
            return xoroffs;
        }
        if writeres >= 0 {
            let byte = unsafe { *buf.add(offs as usize) };
            let mut flipped = magic_shift_write2(byte as i32, xor_key_byte(xorind1) as i32) as u8;
            xorind1 += 1;
            if xorind1 == 24 {
                xorind1 = 0;
            }
            flipped ^= 0xFF;
            writeres = do_write_netcnf_no_encode(fd, &flipped, 1);
            remaining -= 1;
            xoroffs += 1;
            offs += 1;
        }
    }
    do_close_netcnf(fd);
    if writeres != -EIO {
        -5
    } else {
        -18
    }
}

#[inline(never)]
fn do_read_netcnf_no_decode(netcnf_path: *const u8, netcnf_heap_ptr: *mut *mut u8) -> i32 {
    unsafe { *netcnf_heap_ptr = core::ptr::null_mut() };
    let fd = do_open_netcnf(netcnf_path, 1, 0);
    if fd < 0 {
        return if fd != -EIO { -3 } else { -18 };
    }
    let mut netcnf_size = do_filesize_netcnf(fd);
    if netcnf_size < 0 {
        do_close_netcnf(fd);
        return netcnf_size;
    }
    let data = do_alloc_heapmem(netcnf_size + 1);
    unsafe { *netcnf_heap_ptr = data };
    if data.is_null() {
        do_close_netcnf(fd);
        return -2;
    }
    netcnf_size = do_readfile_netcnf(fd, data, netcnf_size);
    if netcnf_size < 0 {
        do_free_heapmem(data);
        unsafe { *netcnf_heap_ptr = core::ptr::null_mut() };
        do_close_netcnf(fd);
        return if netcnf_size != -EIO { -4 } else { -18 };
    }
    unsafe { *data.add(netcnf_size as usize) = 0 };
    do_close_netcnf(fd);
    netcnf_size
}

// ---------- file layer (with callback handles) ----------

#[inline(never)]
fn do_get_filesize_inner(fd: i32) -> i32 {
    let end = unsafe { iomanX_lseek(fd, 0, 2) };
    if end < 0 {
        return if end != -EIO { -6 } else { -18 };
    }
    let start = unsafe { iomanX_lseek(fd, 0, 0) };
    if start < 0 {
        if start != -EIO {
            -6
        } else {
            -18
        }
    } else {
        end
    }
}

#[inline(never)]
fn is_special_file_path(netcnf_path: *const u8) -> i32 {
    match unsafe { (*g()).callbacks.typ } {
        1 => {
            if dir_is_mc(netcnf_path) {
                1
            } else {
                0
            }
        }
        2 => {
            if cstr_starts(netcnf_path, b"ext") {
                1
            } else {
                0
            }
        }
        _ => 1,
    }
}

#[inline(never)]
fn do_init_callback_handles() {
    let handles = unsafe { &mut (*g()).callback_handle_infos };
    let mut i = 0;
    while i < 4 {
        handles[i].fd = -1;
        handles[i].filesize = 0;
        handles[i].allocstate = 0;
        i += 1;
    }
}

#[inline(never)]
fn do_get_empty_callback_handle(in_fd: i32, in_allocstate: i32) -> i32 {
    let handles = unsafe { &mut (*g()).callback_handle_infos };
    let mut i = 0;
    while i < 4 {
        if handles[i].fd == -1 {
            handles[i].fd = in_fd;
            handles[i].allocstate = in_allocstate;
            unsafe { (*g()).open_callback_handle_count += 1 };
            return i as i32;
        }
        i += 1;
    }
    -1
}

#[inline(never)]
fn do_find_callback_handle(in_fd: i32, in_allocstate: i32) -> i32 {
    let handles = unsafe { &(*g()).callback_handle_infos };
    let mut i = 0;
    while i < 4 {
        if handles[i].fd == in_fd
            && (handles[i].allocstate == in_allocstate || in_allocstate == 0)
        {
            return i as i32;
        }
        i += 1;
    }
    -1
}

#[inline(never)]
fn do_clear_callback_handles(fd: i32, allocmatch: i32) {
    let handles = unsafe { &mut (*g()).callback_handle_infos };
    let mut i = 0;
    while i < 4 {
        if handles[i].fd == fd && handles[i].allocstate == allocmatch {
            handles[i].fd = -1;
            handles[i].allocstate = 0;
            unsafe { (*g()).open_callback_handle_count -= 1 };
            break;
        }
        i += 1;
    }
}

#[inline(never)]
fn do_colon_callback_handles(netcnf_path: *const u8, device: *mut u8) -> *const u8 {
    let mut idx: i32 = -1;
    let mut i = 0usize;
    loop {
        let c = unsafe { *netcnf_path.add(i) };
        if c == b':' {
            idx = i as i32;
            break;
        }
        if c == 0 {
            break;
        }
        i += 1;
    }
    if idx < 0 {
        return core::ptr::null();
    }
    let devnameend = idx as u32 + 1;
    if devnameend >= 17 {
        return core::ptr::null();
    }
    unsafe {
        core::ptr::copy_nonoverlapping(netcnf_path, device, devnameend as usize);
        *device.add(devnameend as usize) = 0;
    }
    let rest = unsafe { netcnf_path.add((idx + 1) as usize) };
    if cstr_len(rest) + 1 < 257 {
        rest
    } else {
        core::ptr::null()
    }
}

#[inline(never)]
fn do_open_netcnf(netcnf_path: *const u8, file_flags: i32, file_mode: i32) -> i32 {
    let open_cb = unsafe { (*g()).callbacks.open };
    if open_cb.is_none() || is_special_file_path(netcnf_path) == 0 {
        return unsafe { iomanX_open(netcnf_path, file_flags, file_mode) };
    }
    if unsafe { (*g()).open_callback_handle_count } >= 4 {
        return -EPERM;
    }
    let mut pathconcat = [0u8; 16];
    let cbind = do_colon_callback_handles(netcnf_path, pathconcat.as_mut_ptr());
    if cbind.is_null() {
        return -EPERM;
    }
    let mut filesz1: i32 = 0;
    let openret1 = match open_cb {
        Some(f) => f(
            pathconcat.as_ptr(),
            cbind,
            file_flags,
            file_mode,
            &mut filesz1,
        ),
        None => unreachable!(),
    };
    if openret1 < 0 {
        return openret1;
    }
    let handle = do_get_empty_callback_handle(openret1, 1);
    if handle < 0 {
        return -EPERM;
    }
    let slot = unsafe { &mut (*g()).callback_handle_infos[handle as usize] };
    cstr_copy(slot.device.as_mut_ptr(), pathconcat.as_ptr());
    cstr_copy(slot.pathname.as_mut_ptr(), cbind);
    slot.buf = core::ptr::null_mut();
    slot.bufpos = 0;
    slot.filesize = filesz1;
    openret1
}

#[inline(never)]
fn do_read_callback_handles(handlefd: i32, fd: i32, ptr: *mut u8, size: i32) -> i32 {
    let slot = unsafe { &mut (*g()).callback_handle_infos[handlefd as usize] };
    if slot.bufpos == 0 {
        slot.buf = do_alloc_heapmem(slot.filesize) as *mut c_void;
        if slot.buf.is_null() {
            return -EPERM;
        }
        let read_fn = unsafe { (*g()).callbacks.read };
        let r = match read_fn {
            Some(f) => f(
                fd,
                slot.device.as_ptr(),
                slot.pathname.as_ptr(),
                slot.buf,
                0,
                slot.filesize,
            ),
            None => -1,
        };
        if r != slot.filesize {
            do_free_heapmem(slot.buf as *mut u8);
            slot.buf = core::ptr::null_mut();
            return -EPERM;
        }
    }
    unsafe {
        core::ptr::copy_nonoverlapping(
            (slot.buf as *const u8).add(slot.bufpos as usize),
            ptr,
            size as usize,
        );
    }
    slot.bufpos += size;
    size
}

#[inline(never)]
fn do_readfile_netcnf(fd: i32, ptr: *mut u8, size: i32) -> i32 {
    if unsafe { (*g()).callbacks.read }.is_none() {
        return unsafe { iomanX_read(fd, ptr as *mut c_void, size) };
    }
    let cbind = do_find_callback_handle(fd, 1);
    if cbind == -1 {
        unsafe { iomanX_read(fd, ptr as *mut c_void, size) }
    } else {
        do_read_callback_handles(cbind, fd, ptr, size)
    }
}

#[inline(never)]
fn do_write_netcnf_no_encode(fd: i32, ptr: *const u8, size: i32) -> i32 {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        return unsafe { iomanX_write(fd, ptr as *const c_void, size) };
    }
    unsafe { printf(b"[err] netcnf write()\n\0".as_ptr()) };
    -EPERM
}

#[inline(never)]
fn do_dopen_wrap(fn_: *const u8) -> i32 {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        return unsafe { iomanX_dopen(fn_) };
    }
    unsafe { printf(b"[err] netcnf dopen()\n\0".as_ptr()) };
    -EPERM
}

#[inline(never)]
fn do_dread_wrap(fn_: i32, buf: *mut IoxDirent) -> i32 {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        return unsafe { iomanX_dread(fn_, buf) };
    }
    unsafe { printf(b"[err] netcnf dread()\n\0".as_ptr()) };
    -EPERM
}

#[inline(never)]
fn do_remove_wrap(fn_: *const u8) -> i32 {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        return unsafe { iomanX_remove(fn_) };
    }
    unsafe { printf(b"[err] netcnf remove()\n\0".as_ptr()) };
    -EPERM
}

#[inline(never)]
fn do_close_netcnf(fd: i32) {
    if unsafe { (*g()).callbacks.close }.is_none() {
        unsafe {
            iomanX_close(fd);
        }
        return;
    }
    let cbind = do_find_callback_handle(fd, 1);
    if cbind == -1 {
        unsafe {
            iomanX_close(fd);
        }
        return;
    }
    if let Some(f) = unsafe { (*g()).callbacks.close } {
        f(fd);
    }
    let buf = unsafe { (*g()).callback_handle_infos[cbind as usize].buf };
    do_free_heapmem(buf as *mut u8);
    unsafe {
        (*g()).callback_handle_infos[cbind as usize].buf = core::ptr::null_mut();
    }
    do_clear_callback_handles(fd, 1);
}

#[inline(never)]
fn do_dclose_wrap(fd: i32) {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        unsafe {
            iomanX_dclose(fd);
        }
        return;
    }
    unsafe { printf(b"[err] netcnf dclose()\n\0".as_ptr()) };
}

#[inline(never)]
fn do_filesize_netcnf(fd: i32) -> i32 {
    let cbind = do_find_callback_handle(fd, 0);
    if cbind == -1 {
        do_get_filesize_inner(fd)
    } else {
        unsafe { (*g()).callback_handle_infos[cbind as usize].filesize }
    }
}

#[inline(never)]
fn do_getstat_wrap(fn_: *const u8, stx: *mut IoxStat) {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        unsafe {
            iomanX_getstat(fn_, stx);
        }
        return;
    }
    unsafe { printf(b"[err] netcnf getstat()\n\0".as_ptr()) };
}

#[inline(never)]
fn do_chstat_mode_copyprotect_wrap(fn_: *const u8) {
    if unsafe { (*g()).callbacks_set } == 0 || unsafe { (*g()).callbacks.typ } == 2 {
        let mut statmode = IoxStat {
            mode: 0,
            attr: 0,
            size: 0,
            ctime: [0; 8],
            atime: [0; 8],
            mtime: [0; 8],
            hisize: 0,
            private: [0; 6],
        };
        do_getstat_wrap(fn_, &mut statmode);
        statmode.mode |= 8;
        unsafe {
            iomanX_chstat(fn_, &statmode, 1);
        }
        return;
    }
    unsafe { printf(b"[err] netcnf chstat()\n\0".as_ptr()) };
}

#[inline(never)]
fn do_set_callback_inner(pcallback: *const NetCnfCallback) {
    unsafe {
        if !pcallback.is_null() {
            (*g()).callbacks = *pcallback;
            (*g()).callbacks_set = 1;
        } else {
            (*g()).callbacks = NetCnfCallback {
                typ: 0,
                open: None,
                read: None,
                close: None,
            };
            (*g()).callbacks_set = 0;
        }
    }
    do_init_callback_handles();
}

// ---------- path / line helpers ----------

#[inline(never)]
fn do_check_capacity_inner2(fpath: *const u8, minsize: i32) -> i32 {
    let mut devname = [0u8; 8];
    let mut i = 0usize;
    while i < 5 {
        let c = unsafe { *fpath.add(i) };
        devname[i] = c;
        if c == b':' {
            devname[i + 1] = 0;
            let zonefree = unsafe {
                iomanX_devctl(devname.as_ptr(), 0x5002, core::ptr::null_mut(), 0, core::ptr::null_mut(), 0)
                    * (iomanX_devctl(devname.as_ptr(), 0x5001, core::ptr::null_mut(), 0, core::ptr::null_mut(), 0) / 1024)
            };
            return if zonefree < minsize { -16 } else { 0 };
        }
        i += 1;
    }
    -9
}

#[inline(never)]
fn do_check_capacity_inner(fpath: *const u8) -> i32 {
    let minsize: i32;
    if dir_is_mc(fpath) {
        minsize = 0x5E;
    } else if dir_is_pfs(fpath) {
        minsize = 0xF4;
    } else {
        return -9;
    }
    do_check_capacity_inner2(fpath, minsize)
}

#[inline(never)]
fn do_handle_combination_path(
    typ: i32,
    fpath: *const u8,
    dst: *mut u8,
    maxlen: usize,
    usr_name: *const u8,
) -> i32 {
    if usr_name.is_null() {
        return -11;
    }
    do_safe_strcpy(dst, maxlen, usr_name, 139);
    if typ != 0 {
        return 0;
    }
    let mut i = 0usize;
    while unsafe { *dst.add(i) } != 0 && !unsafe { *dst.add(i) }.is_ascii_digit() {
        i += 1;
    }
    if unsafe { *dst.add(i) } == 0 {
        return -11;
    }
    let mut devnum = [0u8; 8];
    let mut j = 0usize;
    while j < 4 && unsafe { *dst.add(i + j) }.is_ascii_digit() {
        devnum[j] = unsafe { *dst.add(i + j) };
        j += 1;
    }
    if j >= 4 {
        return -11;
    }
    devnum[j] = 0;
    let devnr = cstrtol(devnum.as_ptr()) as i32;
    let bad = if dir_is_mc(fpath) {
        (devnr.wrapping_sub(1) as u32) >= 6
    } else if dir_is_pfs(fpath) {
        (devnr.wrapping_sub(1) as u32) >= 0xA
    } else {
        (devnr.wrapping_sub(1) as u32) >= 0x3E8
    };
    if bad {
        return -11;
    }
    do_safe_make_name(dst, maxlen, b"Combination\0".as_ptr(), devnum.as_ptr());
    0
}

#[inline(never)]
fn do_copy_netcnf_path(netcnf_path_1: *const u8, netcnf_path_2: *const u8) -> i32 {
    let fd2 = do_open_netcnf(netcnf_path_2, 1538, 511);
    if fd2 < 0 {
        return -3;
    }
    let fd1 = do_open_netcnf(netcnf_path_1, 1, 0);
    if fd1 < 0 {
        do_close_netcnf(fd2);
        return -3;
    }
    let mut tmpbuf = [0u8; 512];
    let mut readres: i32;
    loop {
        readres = do_readfile_netcnf(fd1, tmpbuf.as_mut_ptr(), 512);
        if readres <= 0 {
            break;
        }
        let writeres = do_write_netcnf_no_encode(fd2, tmpbuf.as_ptr(), readres);
        if readres != writeres {
            do_close_netcnf(fd2);
            do_close_netcnf(fd1);
            return -5;
        }
    }
    do_close_netcnf(fd2);
    do_close_netcnf(fd1);
    if readres < 0 {
        -4
    } else {
        0
    }
}

#[inline(never)]
fn do_write_memcard_pathcopy(dst: *mut u8, maxlen: usize, src: *const u8) -> *mut u8 {
    do_safe_strcpy(dst, maxlen, src, 218);
    let mut end = cstr_len(dst) as i64 - 1;
    while end >= 0 && unsafe { *dst.add(end as usize) } != b'/' {
        end -= 1;
    }
    while end >= 0 && unsafe { *dst.add(end as usize) } == b'/' {
        end -= 1;
    }
    if end >= 0 && unsafe { *dst.add(end as usize) } == b':' {
        return core::ptr::null_mut();
    }
    if end >= 0 {
        unsafe { *dst.add((end + 1) as usize) = 0 };
    }
    dst
}

#[inline(never)]
fn do_write_memcard_files(fpath: *const u8, icon_value: *const u8, iconsys_value: *const u8) -> i32 {
    let mut cur_basepath = [0u8; 256];
    let mut cur_combpath = [0u8; 256];
    if do_write_memcard_pathcopy(cur_basepath.as_mut_ptr(), 256, fpath).is_null() {
        return 0;
    }
    do_safe_make_pathname(
        cur_combpath.as_mut_ptr(),
        256,
        cur_basepath.as_ptr(),
        b"SYS_NET.ICO\0".as_ptr(),
    );
    let result = do_copy_netcnf_path(icon_value, cur_combpath.as_ptr());
    if result < 0 {
        return result;
    }
    do_safe_make_pathname(
        cur_combpath.as_mut_ptr(),
        256,
        cur_basepath.as_ptr(),
        b"icon.sys\0".as_ptr(),
    );
    do_copy_netcnf_path(iconsys_value, cur_combpath.as_ptr())
}

#[inline(never)]
fn do_handle_fname(fpath: *mut u8, maxlen: usize, fname: *const u8) -> i32 {
    do_safe_strcpy(fpath, maxlen, fname, 266);
    let mut idx: i32 = -1;
    let mut i = 0usize;
    loop {
        let c = unsafe { *fpath.add(i) };
        if c == b':' {
            idx = i as i32;
            break;
        }
        if c == 0 {
            break;
        }
        i += 1;
    }
    if idx < 0 {
        return -9;
    }
    if dir_is_mc(fpath) {
        unsafe { *fpath.add((idx + 1) as usize) = 0 };
        do_safe_strcat(fpath, maxlen, b"/BWNETCNF/BWNETCNF\0".as_ptr(), 275);
    } else if dir_is_pfs(fpath) {
        unsafe { *fpath.add((idx + 1) as usize) = 0 };
        do_safe_strcat(fpath, maxlen, b"/etc/network/net.db\0".as_ptr(), 279);
    } else {
        return 0;
    }
    0
}

#[inline(never)]
#[inline(never)]
fn do_get_str_line_mut(buf: *mut u8) -> *mut u8 {
    do_get_str_line(buf) as *mut u8
}

fn do_get_str_line(buf: *const u8) -> *const u8 {
    let mut p = buf;
    while unsafe { *p } != 0 && unsafe { *p } != b'\n' {
        p = unsafe { p.add(1) };
    }
    if unsafe { *p } == b'\n' {
        unsafe { p.add(1) }
    } else {
        p
    }
}

#[inline(never)]
fn do_split_str_comma_index(dst: *mut u8, src_in: *const u8, commaind: i32) -> i32 {
    let mut src = src_in;
    let mut i = 0;
    while i < commaind {
        while unsafe { *src } != 0 && unsafe { *src } != b'\n' && unsafe { *src } != b',' {
            src = unsafe { src.add(1) };
        }
        if unsafe { *src } != b',' {
            return -1;
        }
        src = unsafe { src.add(1) };
        i += 1;
    }
    let mut n = 0usize;
    while unsafe { *src } != 0
        && unsafe { *src } != b','
        && unsafe { *src } != b'\n'
        && unsafe { *src } != b'\r'
    {
        if n < 1023 {
            unsafe { *dst.add(n) = *src };
        }
        n += 1;
        src = unsafe { src.add(1) };
    }
    let term = if n < 1023 { n } else { 1023 };
    unsafe { *dst.add(term) = 0 };
    0
}

#[inline(never)]
fn do_type_check(typ: i32, buf: *const u8) -> i32 {
    let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
    if do_split_str_comma_index(g_arg, buf, 0) != 0 {
        -1
    } else if cstrtol(g_arg) == typ as i64 {
        1
    } else {
        0
    }
}

#[inline(never)]
fn do_read_current_netcnf_nodecode(fpath: *const u8, netcnf_heap_ptr: *mut *mut u8) -> i32 {
    if fpath.is_null() {
        return -9;
    }
    let retres = do_read_netcnf_no_decode(fpath, netcnf_heap_ptr);
    if retres < 0 {
        if retres != -3 {
            retres
        } else {
            0
        }
    } else {
        retres
    }
}

#[inline(never)]
fn do_write_noencode_netcnf_atomic(fpath: *const u8, ptr: *const u8, size: i32) -> i32 {
    if fpath.is_null() {
        return -9;
    }
    let mut fpath_comb = [0u8; 256];
    do_safe_make_name(fpath_comb.as_mut_ptr(), 256, fpath, msg_tmp_ext());
    let fd = do_open_netcnf(fpath_comb.as_ptr(), 1538, 511);
    if fd < 0 {
        return if fd == -EIO { -18 } else { -3 };
    }
    let writeres = do_write_netcnf_no_encode(fd, ptr, size);
    do_close_netcnf(fd);
    if size != writeres {
        if writeres != -EIO {
            -5
        } else {
            -18
        }
    } else if unsafe { iomanX_rename(fpath_comb.as_ptr(), fpath) } == -EIO {
        -18
    } else {
        0
    }
}

#[inline(never)]
fn do_remove_netcnf_dirname(dirpath: *const u8, entry_buffer: *const u8) -> i32 {
    let out_path = unsafe { (*g()).netcnf_file_path.as_mut_ptr() };
    let p_dirname = do_handle_netcnf_dirname(dirpath, entry_buffer, out_path);
    if p_dirname.is_null() {
        return -7;
    }
    let remove_res = do_remove_wrap(p_dirname);
    if remove_res < 0 {
        if remove_res == -EIO {
            -18
        } else {
            -7
        }
    } else {
        0
    }
}

// ---------- entry-level operations ----------

#[inline(never)]
fn do_remove_old_config(
    fpath: *const u8,
    netcnf_heap_buf: *const u8,
    icon_value: *const u8,
    iconsys_value: *const u8,
) -> i32 {
    let mut sysneticoflag = 1i32;
    let mut iconsysflag = 1i32;
    let mut cur_basepath = [0u8; 256];
    let mut cur_combpath = [0u8; 256];
    if do_write_memcard_pathcopy(cur_basepath.as_mut_ptr(), 256, fpath).is_null() {
        return 0;
    }
    let dfd = do_dopen_wrap(cur_basepath.as_ptr());
    if dfd < 0 {
        return if dfd == -EIO { -18 } else { 0 };
    }
    let mut fileop_res: i32;
    loop {
        let mut statname = IoxDirent {
            stat: IoxStat {
                mode: 0,
                attr: 0,
                size: 0,
                ctime: [0; 8],
                atime: [0; 8],
                mtime: [0; 8],
                hisize: 0,
                private: [0; 6],
            },
            name: [0; 256],
            privdata: core::ptr::null_mut(),
        };
        fileop_res = do_dread_wrap(dfd, &mut statname);
        if fileop_res <= 0 {
            break;
        }
        let mut sizeflag = 1i32;
        let name_len = cstr_len(statname.name.as_ptr());
        if name_len == 10 {
            if cstr_ncmp(
                unsafe { statname.name.as_ptr().add(6) },
                b".cnf\0".as_ptr(),
                4,
            ) || cstr_ncmp(
                unsafe { statname.name.as_ptr().add(6) },
                b".dat\0".as_ptr(),
                4,
            ) {
                let mut cur = netcnf_heap_buf;
                while !cur.is_null() && unsafe { *cur } != 0 {
                    do_split_str_comma_index(cur_combpath.as_mut_ptr(), cur, 2);
                    if cstr_eq(statname.name.as_ptr(), cur_combpath.as_ptr()) {
                        do_safe_make_pathname(
                            cur_combpath.as_mut_ptr(),
                            256,
                            cur_basepath.as_ptr(),
                            statname.name.as_ptr(),
                        );
                        sizeflag = 0;
                        break;
                    }
                    cur = do_get_str_line(cur);
                }
            }
        } else if dir_is_mc(fpath) {
            if cstr_eq(statname.name.as_ptr(), b"SYS_NET.ICO\0".as_ptr()) {
                do_safe_make_pathname(
                    cur_combpath.as_mut_ptr(),
                    256,
                    cur_basepath.as_ptr(),
                    statname.name.as_ptr(),
                );
                let mut statsize = IoxStat {
                    mode: 0,
                    attr: 0,
                    size: 0,
                    ctime: [0; 8],
                    atime: [0; 8],
                    mtime: [0; 8],
                    hisize: 0,
                    private: [0; 6],
                };
                do_getstat_wrap(cur_combpath.as_ptr(), &mut statsize);
                if statsize.size != 0x8398 {
                    sizeflag = 0;
                } else {
                    sysneticoflag = 0;
                }
            } else if cstr_eq(statname.name.as_ptr(), b"icon.sys\0".as_ptr()) {
                do_safe_make_pathname(
                    cur_combpath.as_mut_ptr(),
                    256,
                    cur_basepath.as_ptr(),
                    statname.name.as_ptr(),
                );
                let mut statsize = IoxStat {
                    mode: 0,
                    attr: 0,
                    size: 0,
                    ctime: [0; 8],
                    atime: [0; 8],
                    mtime: [0; 8],
                    hisize: 0,
                    private: [0; 6],
                };
                do_getstat_wrap(cur_combpath.as_ptr(), &mut statsize);
                if statsize.size != 0x3C4 {
                    sizeflag = 0;
                } else {
                    iconsysflag = 0;
                }
            } else if !cstr_eq(statname.name.as_ptr(), b"BWNETCNF\0".as_ptr()) {
                do_safe_make_pathname(
                    cur_combpath.as_mut_ptr(),
                    256,
                    cur_basepath.as_ptr(),
                    statname.name.as_ptr(),
                );
                sizeflag = 0;
            }
        } else if dir_is_pfs(fpath)
            && !cstr_eq(statname.name.as_ptr(), b"net.db\0".as_ptr())
        {
            do_safe_make_pathname(
                cur_combpath.as_mut_ptr(),
                256,
                cur_basepath.as_ptr(),
                statname.name.as_ptr(),
            );
            sizeflag = 0;
        }
        if sizeflag == 0 {
            fileop_res = do_remove_wrap(cur_combpath.as_ptr());
            if fileop_res == -EIO {
                break;
            }
        }
    }
    if fileop_res == -EIO {
        do_dclose_wrap(dfd);
        return -18;
    }
    do_dclose_wrap(dfd);
    if dir_is_mc(fpath) {
        if sysneticoflag != 0 || iconsysflag != 0 {
            fileop_res = do_write_memcard_files(fpath, icon_value, iconsys_value);
        }
        do_chstat_mode_copyprotect_wrap(cur_basepath.as_ptr());
    }
    fileop_res
}

#[inline(never)]
fn do_get_count_list_inner(fname: *const u8, typ: i32, list: *mut NetCnfList) -> i32 {
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).count_list_heapptr) };
    let result = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    if result <= 0 {
        return result;
    }
    let heap = unsafe { *heap_slot };
    let mut curind1 = 0i32;
    let mut cur = heap;
    let mut out = list;
    while unsafe { *cur } != 0 {
        if do_type_check(typ, cur) <= 0 {
            cur = do_get_str_line_mut(cur);
            continue;
        }
        curind1 += 1;
        if list.is_null() {
            cur = do_get_str_line_mut(cur);
            continue;
        }
        unsafe { (*out).typ = typ };
        let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
        if do_split_str_comma_index(g_arg, cur, 1) != 0 {
            cur = do_get_str_line_mut(cur);
            continue;
        }
        unsafe { (*out).stat = cstrtol(g_arg) as i32 };
        if do_split_str_comma_index(unsafe { (*out).sys_name.as_mut_ptr() }, cur, 2) != 0
            || do_split_str_comma_index(unsafe { (*out).usr_name.as_mut_ptr() }, cur, 3) != 0
        {
            cur = do_get_str_line_mut(cur);
            continue;
        }
        out = unsafe { out.add(1) };
        cur = do_get_str_line_mut(cur);
    }
    do_free_heapmem(heap);
    curind1
}

#[inline(never)]
fn do_load_entry_inner(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    e: *mut NetCnfEnv,
) -> i32 {
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    let comb1 = unsafe { (*g()).combination_buf1.as_mut_ptr() };
    let result = do_handle_combination_path(typ, dir_name, comb1, 0x100, usr_name);
    if result < 0 {
        return result;
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).load_entry_heapptr) };
    let result = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    if result <= 0 {
        return if result == 0 { -8 } else { result };
    }
    let heap = unsafe { *heap_slot };
    let mut cur = heap;
    let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
    while unsafe { *cur } != 0 {
        if do_type_check(typ, cur) >= 0
            && do_split_str_comma_index(g_arg, cur, 3) == 0
            && cstr_eq(g_arg, comb1)
            && do_split_str_comma_index(g_arg, cur, 2) == 0
        {
            do_free_heapmem(heap);
            unsafe {
                (*e).dir_name = dir_name;
                (*e).arg_fname = g_arg;
                (*e).req = if typ != 0 { 2 } else { 1 };
            }
            return do_load_conf_inner(e);
        }
        cur = do_get_str_line_mut(cur);
    }
    do_free_heapmem(heap);
    -8
}

#[inline(never)]
fn do_extra_ifc_handling(arg_fname: *const u8) {
    if arg_fname.is_null() || unsafe { *arg_fname } == 0 {
        return;
    }
    let len = cstr_len(arg_fname);
    if len == 0 {
        return;
    }
    let mut dot = -1i64;
    let mut i = len as i64 - 1;
    while i >= 0 {
        if unsafe { *arg_fname.add(i as usize) } == b'.' {
            dot = i;
            break;
        }
        i -= 1;
    }
    if dot < 1 {
        return;
    }
    let mut cur = dot - 1;
    if !unsafe { *arg_fname.add(cur as usize) }.is_ascii_digit() {
        return;
    }
    let mut bufsz: u32 = 0;
    let mut indx: u32 = 1;
    while cur >= 0 && unsafe { *arg_fname.add(cur as usize) }.is_ascii_digit() {
        bufsz = bufsz.wrapping_add(indx.wrapping_mul((unsafe { *arg_fname.add(cur as usize) } - b'0') as u32));
        indx = indx.wrapping_mul(10);
        cur -= 1;
    }
    if (bufsz as usize) < 0x3E8 {
        unsafe { (*g()).ifc_buffer[bufsz as usize] = 1 };
    }
}

#[inline(never)]
fn do_extra_pair_handling(
    fpath: *mut u8,
    typ: i32,
    src: *const u8,
    e: *const NetCnfEnv,
) {
    let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
    if do_split_str_comma_index(g_arg, src, 2) != 0 {
        return;
    }
    let heapmem = do_alloc_heapmem((core::mem::size_of::<NetCnfEnv>() + 4096) as i32)
        as *mut NetCnfEnv;
    if heapmem.is_null() {
        return;
    }
    unsafe {
        core::ptr::write_bytes(heapmem as *mut u8, 0, core::mem::size_of::<NetCnfEnv>() + 4096);
        (*heapmem).req = 1;
        let arena = (heapmem as *mut u8).add(core::mem::size_of::<NetCnfEnv>());
        (*heapmem).mem_ptr = arena as *mut c_void;
        (*heapmem).mem_base = arena as *mut c_void;
        (*heapmem).dir_name = fpath;
        (*heapmem).arg_fname = g_arg;
        (*heapmem).mem_last = arena.add(4096) as *mut c_void;
        (*heapmem).f_no_check_magic = (*e).f_no_check_magic;
        (*heapmem).f_no_decode = (*e).f_no_decode;
        (*heapmem).f_verbose = (*e).f_verbose;
    }
    let conf_inner = do_load_conf_inner(heapmem);
    if (conf_inner == 0 || conf_inner == -21) && !unsafe { (*heapmem).root }.is_null() {
        let mut pair = unsafe { (*(*heapmem).root).pair_head };
        while !pair.is_null() {
            match typ {
                1 => do_extra_ifc_handling(unsafe { (*pair).attach_ifc }),
                2 => do_extra_ifc_handling(unsafe { (*pair).attach_dev }),
                _ => {}
            }
            pair = unsafe { (*pair).forw };
            if typ != 1 && typ != 2 {
                break;
            }
        }
    }
    do_free_heapmem(heapmem as *mut u8);
}

#[inline(never)]
fn do_add_entry_inner(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    e: *mut NetCnfEnv,
    icon_value: *const u8,
    iconsys_value: *const u8,
    no_check_capacity: i32,
) -> i32 {
    let mut maxflag = 1i32;
    let mut fd: i32 = -EPERM;
    if unsafe { (*g()).no_check_provider } == 0 {
        let result = do_check_provider_inner(e, typ);
        if result < 0 {
            return result;
        }
    }
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    if no_check_capacity == 0 {
        let result = do_check_capacity_inner(dir_name);
        if result < 0 {
            return result;
        }
    }
    let mut atomicrenamepath = [0u8; 256];
    let comb1 = unsafe { (*g()).combination_buf1.as_mut_ptr() };
    let result = do_handle_combination_path(typ, dir_name, comb1, 0x100, usr_name);
    if result < 0 {
        return result;
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).add_entry_heapptr) };
    let retres1 = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    if retres1 < 0 {
        return result;
    }
    let heap = unsafe { *heap_slot };
    let mut retres2 = do_remove_old_config(dir_name, heap, icon_value, iconsys_value);
    if retres2 < 0 {
        maxflag = 0;
    }
    if maxflag != 0 {
        unsafe {
            core::ptr::write_bytes((*g()).ifc_buffer.as_mut_ptr(), 0, 0x3E8);
        }
        if retres1 != 0 {
            if dir_is_mc(dir_name) || dir_is_pfs(dir_name) {
                let is_mc = dir_is_mc(dir_name);
                let mut count = 0i32;
                let mut cur = heap;
                while unsafe { *cur } != 0 {
                    if do_type_check(typ, cur) == 1 {
                        count += 1;
                    }
                    cur = do_get_str_line_mut(cur);
                }
                let limit = match (is_mc, typ) {
                    (true, 0) => 6,
                    (true, _) => 4,
                    (false, 0) => 10,
                    (false, _) => 30,
                };
                if typ == 0 || typ == 1 || typ == 2 {
                    retres2 = -12;
                    if count >= limit {
                        maxflag = 0;
                    }
                }
            }
            if maxflag != 0 {
                let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
                let mut k = heap;
                while unsafe { *k } != 0 {
                    if ((typ.wrapping_sub(1) as u32) < 2) && do_type_check(0, k) > 0 {
                        do_extra_pair_handling(dir_name, typ, k, e);
                    }
                    if do_type_check(typ, k) > 0
                        && do_split_str_comma_index(g_arg, k, 1) == 0
                        && cstrtol(g_arg) == 1
                        && do_split_str_comma_index(g_arg, k, 2) == 0
                    {
                        do_extra_ifc_handling(g_arg);
                        if do_split_str_comma_index(g_arg, k, 3) == 0
                            && cstr_eq(comb1, g_arg)
                        {
                            do_free_heapmem(heap);
                            return -11;
                        }
                    }
                    k = do_get_str_line_mut(k);
                }
            }
        }
    }
    if maxflag != 0 {
        let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
        do_safe_strcpy(g_arg, 0x400, dir_name, 740);
        let arg_len = cstr_len(g_arg) as i64;
        let mut endbuf = arg_len - 1;
        while endbuf >= 0 {
            let c = unsafe { *g_arg.add(endbuf as usize) };
            if c == b':' || c == b'/' || c == b'\\' {
                break;
            }
            endbuf -= 1;
        }
        if endbuf >= 0 {
            unsafe { *g_arg.add((endbuf + 1) as usize) = 0 };
        } else {
            unsafe { *g_arg.add(arg_len as usize) = 0 };
        }
        let base_len = cstr_len(g_arg);
        let fileext: *const u8 = if typ != 0 && unsafe { (*e).f_no_decode } == 0 {
            msg_dat_ext()
        } else {
            msg_cnf_ext()
        };
        let file_path = unsafe { (*g()).netcnf_file_path.as_mut_ptr() };
        let mut i = 0usize;
        let mut found_free = false;
        while i < 0x3E8 {
            if unsafe { (*g()).ifc_buffer[i] } == 0 {
                let (pb0, pb1, pb2) = match typ {
                    1 => (b'i', b'f', b'c'),
                    2 => (b'd', b'e', b'v'),
                    3 => (b'n', b'e', b't'),
                    _ => {
                        do_free_heapmem(heap);
                        return -10;
                    }
                };
                // sprintf("%.245s<prefix>%03d%s", base, i, ext) bounded.
                let keep = if base_len > 245 { 245 } else { base_len };
                unsafe {
                    core::ptr::copy_nonoverlapping(g_arg, file_path, keep);
                    let mut p = file_path.add(keep);
                    *p = pb0;
                    p = p.add(1);
                    *p = pb1;
                    p = p.add(1);
                    *p = pb2;
                    p = p.add(1);
                    let digits = [
                        b'0' + ((i / 100) % 10) as u8,
                        b'0' + ((i / 10) % 10) as u8,
                        b'0' + (i % 10) as u8,
                    ];
                    for ch in digits {
                        *p = ch;
                        p = p.add(1);
                    }
                    let mut ep = fileext;
                    loop {
                        let ch = *ep;
                        if ch == 0 {
                            break;
                        }
                        *p = ch;
                        p = p.add(1);
                        ep = ep.add(1);
                    }
                }
                fd = do_open_netcnf(file_path, 1, 0);
                if fd < 0 {
                    if fd == -EIO {
                        do_free_heapmem(heap);
                        return -18;
                    }
                    found_free = true;
                    break;
                }
                do_close_netcnf(fd);
            }
            i += 1;
        }
        retres2 = -12;
        if found_free || i < 0x3E8 {
            let entry_buffer = unsafe { (*g()).entry_buffer.as_mut_ptr() };
            let mut cur_entry = entry_buffer;
            let mut dn = dir_name;
            while unsafe { *dn } != 0 {
                port_mkdir_walk(
                    &mut dn,
                    &mut cur_entry,
                    dir_name,
                    icon_value,
                    iconsys_value,
                    &mut retres2,
                );
                if retres2 == -5 {
                    break;
                }
                unsafe {
                    *cur_entry = *dn;
                }
                cur_entry = unsafe { cur_entry.add(1) };
                dn = unsafe { dn.add(1) };
            }
            if unsafe { *dn } != 0 {
                unsafe {
                    (*e).dir_name = dir_name;
                    (*e).arg_fname = file_path.add(base_len);
                    (*e).req = if typ != 0 { 2 } else { 1 };
                }
                retres2 = -1;
                if do_export_netcnf(e) == 0 {
                    do_safe_make_name(
                        atomicrenamepath.as_mut_ptr(),
                        256,
                        dir_name,
                        msg_tmp_ext(),
                    );
                    fd = do_open_netcnf(atomicrenamepath.as_ptr(), 1538, 511);
                    if fd < 0 {
                        retres2 = if fd == -EIO { -18 } else { -3 };
                    } else {
                        let arg_off = base_len;
                        let line_len = fmt_entry_line(
                            entry_buffer,
                            0x400,
                            typ,
                            unsafe { file_path.add(arg_off) },
                            comb1,
                        );
                        let writeres =
                            do_write_netcnf_no_encode(fd, entry_buffer, line_len as i32);
                        retres2 = 0;
                        if line_len as i32 != writeres {
                            retres2 = if writeres == -EIO { -18 } else { -5 };
                        } else {
                            let w2 = do_write_netcnf_no_encode(fd, heap, retres1);
                            if retres1 != w2 {
                                retres2 = if w2 == -EIO { -18 } else { -5 };
                            }
                        }
                    }
                }
            }
        }
    }
    do_free_heapmem(heap);
    if fd >= 0 {
        do_close_netcnf(fd);
    }
    if atomicrenamepath[0] != 0
        && unsafe { iomanX_rename(atomicrenamepath.as_ptr(), dir_name) } == -EIO
    {
        return -18;
    }
    if dir_is_pfs(dir_name)
        && unsafe { iomanX_sync(dir_name, 0) } == -EIO
    {
        return -18;
    }
    retres2
}

#[inline(never)]
fn port_mkdir_walk(
    dn: &mut *mut u8,
    cur_entry: &mut *mut u8,
    dir_name: *const u8,
    icon_value: *const u8,
    iconsys_value: *const u8,
    retres2: &mut i32,
) {
    let c = unsafe { **dn };
    if (c == b'/' || c == b'\\') && unsafe { *(*dn).add(1) } != 0 {
        unsafe { **cur_entry = 0 };
        let entry_ptr = unsafe { (*g()).entry_buffer.as_mut_ptr() };
        let r = unsafe { iomanX_mkdir(entry_ptr, 511) };
        *retres2 = r;
        if r == 0 && dir_is_mc(dir_name) {
            do_chstat_mode_copyprotect_wrap(entry_ptr);
            *retres2 =
                do_write_memcard_files(dir_name, icon_value, iconsys_value);
            if *retres2 < 0 {
                return;
            }
        }
        if *retres2 == -5 {
            return;
        }
        *retres2 = -18;
    }
}

/// Append `"%d,%d,%s,%s\n"` (upstream sprintf) into `dst`;
/// returns byte length written (excluding NUL).
#[inline(never)]
fn fmt_entry_line(
    dst: *mut u8,
    cap: usize,
    typ: i32,
    path: *const u8,
    comb: *const u8,
) -> usize {
    let mut w = BufWriter { dst, pos: 0, cap };
    w.push_int(typ as i64);
    w.push_byte(b',');
    w.push_int(1);
    w.push_byte(b',');
    w.push_cstr(path);
    w.push_byte(b',');
    w.push_cstr(comb);
    w.push_byte(b'\n');
    w.finish()
}

struct BufWriter {
    dst: *mut u8,
    pos: usize,
    cap: usize,
}

impl BufWriter {
    fn push_byte(&mut self, b: u8) {
        if self.pos + 1 < self.cap {
            unsafe { *self.dst.add(self.pos) = b };
            self.pos += 1;
        }
    }
    fn push_cstr(&mut self, s: *const u8) {
        let mut i = 0usize;
        loop {
            let c = unsafe { *s.add(i) };
            if c == 0 {
                break;
            }
            self.push_byte(c);
            i += 1;
        }
    }
    fn push_int(&mut self, mut v: i64) {
        if v < 0 {
            self.push_byte(b'-');
            v = -v;
        }
        let mut tmp = [0u8; 20];
        let mut n = 0usize;
        if v == 0 {
            self.push_byte(b'0');
            return;
        }
        while v > 0 {
            tmp[n] = b'0' + (v % 10) as u8;
            n += 1;
            v /= 10;
        }
        while n > 0 {
            n -= 1;
            self.push_byte(tmp[n]);
        }
    }
    fn finish(&mut self) -> usize {
        if self.pos < self.cap {
            unsafe { *self.dst.add(self.pos) = 0 };
        }
        self.pos
    }
}

#[inline(never)]
fn do_handle_set_usrname(
    fpath: *const u8,
    typ: i32,
    usrname_buf2: *const u8,
    usrname_bufnew: *const u8,
) -> i32 {
    if usrname_buf2.is_null() {
        return -11;
    }
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let comb1 = unsafe { (*g()).combination_buf1.as_mut_ptr() };
    let result = do_handle_combination_path(typ, dir_name, comb1, 0x100, usrname_bufnew);
    if result < 0 {
        return result;
    }
    let mut ptr: *mut u8 = core::ptr::null_mut();
    let retres1 = do_read_current_netcnf_nodecode(fpath, &mut ptr);
    if retres1 <= 0 {
        return if retres1 == 0 { -3 } else { retres1 };
    }
    let heapmem = do_alloc_heapmem(
        retres1.wrapping_add(cstr_len(usrname_bufnew) as i32).wrapping_add(1),
    );
    if heapmem.is_null() {
        do_free_heapmem(ptr);
        return -2;
    }
    let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
    let mut out_len = 0usize;
    let mut p1 = ptr;
    let mut replaced = false;
    while unsafe { *p1 } != 0 {
        if do_type_check(typ, p1) > 0 && do_split_str_comma_index(g_arg, p1, 3) == 0 {
            if cstr_eq(g_arg, usrname_buf2) {
                if do_split_str_comma_index(g_arg, p1, 2) == 0 {
                    let mut w = BufWriter {
                        dst: unsafe { heapmem.add(out_len) },
                        pos: 0,
                        cap: usize::MAX,
                    };
                    w.push_int(typ as i64);
                    w.push_byte(b',');
                    w.push_int(1);
                    w.push_byte(b',');
                    w.push_cstr(g_arg);
                    w.push_byte(b',');
                    w.push_cstr(comb1);
                    w.push_byte(b'\n');
                    out_len += w.pos;
                    replaced = true;
                    p1 = do_get_str_line_mut(p1);
                    continue;
                }
            } else if cstr_eq(g_arg, comb1) {
                do_free_heapmem(ptr);
                do_free_heapmem(heapmem);
                return -11;
            }
        }
        while unsafe { *p1 } != 0 && unsafe { *p1 } != b'\n' {
            unsafe {
                *heapmem.add(out_len) = *p1;
            }
            out_len += 1;
            p1 = unsafe { p1.add(1) };
        }
        if unsafe { *p1 } == b'\n' {
            unsafe {
                *heapmem.add(out_len) = b'\n';
            }
            out_len += 1;
            p1 = unsafe { p1.add(1) };
        }
    }
    let _ = replaced;
    do_free_heapmem(ptr);
    let writeres1 = do_write_noencode_netcnf_atomic(fpath, heapmem, out_len as i32);
    do_free_heapmem(heapmem);
    writeres1
}

#[inline(never)]
fn do_edit_entry_inner(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    new_usr_name: *const u8,
    e: *mut NetCnfEnv,
    icon_value: *const u8,
    iconsys_value: *const u8,
    no_check_capacity: i32,
) -> i32 {
    if unsafe { (*g()).no_check_provider } == 0 {
        let result = do_check_provider_inner(e, typ);
        if result < 0 {
            return result;
        }
    }
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let mut result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    if no_check_capacity == 0 {
        result = do_check_capacity_inner(dir_name);
        if result < 0 {
            return result;
        }
    }
    let comb2 = unsafe { (*g()).combination_buf2.as_mut_ptr() };
    result = do_handle_combination_path(typ, dir_name, comb2, 0x100, usr_name);
    if result < 0 {
        return result;
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).edit_entry_heapptr) };
    result = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    if result <= 0 {
        return if result == 0 { -3 } else { result };
    }
    let heap = unsafe { *heap_slot };
    let mut rmoldcfgres = do_remove_old_config(dir_name, heap, icon_value, iconsys_value);
    let mut curentrybuf1 = [0u8; 256];
    let mut curfilepath1 = [0u8; 256];
    if rmoldcfgres >= 0 {
        rmoldcfgres = 0;
        let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
        let mut cur = heap;
        while unsafe { *cur } != 0 {
            if do_type_check(typ, cur) > 0
                && do_split_str_comma_index(g_arg, cur, 3) == 0
                && cstr_eq(g_arg, comb2)
                && do_split_str_comma_index(curentrybuf1.as_mut_ptr(), cur, 2) == 0
            {
                rmoldcfgres += 1;
            }
            cur = do_get_str_line_mut(cur);
        }
        let mut flg = 0i32;
        if rmoldcfgres == 0 {
            rmoldcfgres = -8;
        } else {
            if unsafe { (*g()).no_check_provider } != 0 {
                flg = 1;
            }
            if flg == 0 {
                let resolved = do_handle_netcnf_dirname(
                    dir_name,
                    curentrybuf1.as_ptr(),
                    curfilepath1.as_mut_ptr(),
                );
                rmoldcfgres = if resolved.is_null() {
                    -11
                } else {
                    do_read_check_netcnf(
                        curfilepath1.as_ptr(),
                        typ,
                        unsafe { (*e).f_no_check_magic },
                        unsafe { (*e).f_no_decode },
                    )
                };
            }
        }
        if flg != 0 || rmoldcfgres >= 0 {
            do_safe_make_name(
                curfilepath1.as_mut_ptr(),
                256,
                curentrybuf1.as_ptr(),
                msg_tmp_ext(),
            );
            unsafe {
                (*e).dir_name = dir_name;
                (*e).arg_fname = curfilepath1.as_ptr();
                (*e).req = if typ != 0 { 2 } else { 1 };
            }
            if do_export_netcnf(e) != 0 {
                rmoldcfgres = -1;
            } else {
                do_safe_strcpy(curfilepath1.as_mut_ptr(), 256, dir_name, 1010);
                let base_len = cstr_len(curfilepath1.as_ptr());
                let mut end = base_len as i64;
                while end > 0 {
                    let c = unsafe { *curfilepath1.as_ptr().add(end as usize) };
                    if c == b'/' || c == b'\\' {
                        unsafe {
                            *curfilepath1.as_mut_ptr().add((end + 1) as usize) = 0;
                        }
                        break;
                    }
                    end -= 1;
                }
                do_safe_strcat(curfilepath1.as_mut_ptr(), 256, curentrybuf1.as_ptr(), 1017);
                do_safe_strcpy(curentrybuf1.as_mut_ptr(), 256, curfilepath1.as_ptr(), 1018);
                do_safe_strcat(curfilepath1.as_mut_ptr(), 256, msg_tmp_ext(), 1019);
                if unsafe {
                    iomanX_rename(curfilepath1.as_ptr(), curentrybuf1.as_ptr())
                } == -EIO
                {
                    rmoldcfgres = -18;
                }
            }
        }
    }
    do_free_heapmem(heap);
    if rmoldcfgres >= 0 {
        do_set_latest_entry_inner(dir_name, typ, comb2);
        if !new_usr_name.is_null() {
            rmoldcfgres = do_handle_set_usrname(dir_name, typ, comb2, new_usr_name);
        }
    }
    if dir_is_pfs(dir_name)
        && unsafe { iomanX_sync(dir_name, 0) } == -EIO
    {
        return -18;
    }
    rmoldcfgres
}

#[inline(never)]
fn do_delete_entry_inner(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    icon_value: *const u8,
    iconsys_value: *const u8,
    no_check_capacity: i32,
) -> i32 {
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    unsafe {
        (*g()).delete_entry_heapptr = core::ptr::null_mut();
    }
    let mut result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    if no_check_capacity == 0 {
        result = do_check_capacity_inner(dir_name);
        if result < 0 {
            return result;
        }
    }
    let comb1 = unsafe { (*g()).combination_buf1.as_mut_ptr() };
    result = do_handle_combination_path(typ, dir_name, comb1, 0x100, usr_name);
    if result < 0 {
        return result;
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).delete_entry_heapptr) };
    result = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    if result <= 0 {
        return if result == 0 { -3 } else { result };
    }
    let heap = unsafe { *heap_slot };
    let heapmem = do_alloc_heapmem(result);
    if heapmem.is_null() {
        do_free_heapmem(heap);
        return -2;
    }
    result = do_remove_old_config(dir_name, heap, icon_value, iconsys_value);
    let mut has_comma = 0i32;
    if result >= 0 {
        let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
        let entry_buf = unsafe { (*g()).entry_buffer.as_mut_ptr() };
        let mut out_len = 0usize;
        let mut cur = heap;
        while unsafe { *cur } != 0 {
            if do_type_check(typ, cur) <= 0
                || do_split_str_comma_index(g_arg, cur, 3) != 0
                || !cstr_eq(g_arg, comb1)
            {
                while unsafe { *cur } != 0 && unsafe { *cur } != b'\n' {
                    unsafe {
                        *heapmem.add(out_len) = *cur;
                    }
                    out_len += 1;
                    cur = unsafe { cur.add(1) };
                }
                if unsafe { *cur } == b'\n' {
                    unsafe {
                        *heapmem.add(out_len) = b'\n';
                    }
                    out_len += 1;
                    cur = unsafe { cur.add(1) };
                }
            } else {
                if do_split_str_comma_index(entry_buf, cur, 2) == 0 {
                    has_comma = 1;
                }
                cur = do_get_str_line_mut(cur);
            }
        }
        result = do_write_noencode_netcnf_atomic(dir_name, heapmem, out_len as i32);
        if result >= 0 && has_comma != 0 {
            result = do_remove_netcnf_dirname(dir_name, entry_buf);
        }
    }
    do_free_heapmem(heap);
    do_free_heapmem(heapmem);
    if dir_is_pfs(dir_name)
        && unsafe { iomanX_sync(dir_name, 0) } == -EIO
    {
        return -18;
    }
    result
}

#[inline(never)]
fn do_set_latest_entry_inner(fname: *const u8, typ: i32, usr_name: *const u8) -> i32 {
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let mut isbeforeend1 = 0i32;
    let result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    let comb1 = unsafe { (*g()).combination_buf1.as_mut_ptr() };
    let result = do_handle_combination_path(typ, dir_name, comb1, 0x100, usr_name);
    if result < 0 {
        return result;
    }
    unsafe {
        (*g()).set_latest_entry_heapptr = core::ptr::null_mut();
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).set_latest_entry_heapptr) };
    let result = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    let readsz = result;
    if result <= 0 {
        return if result == 0 { -3 } else { result };
    }
    let heap = unsafe { *heap_slot };
    let mut result = -2i32;
    let heapmem1 = do_alloc_heapmem(readsz);
    let mut heapmem2: *mut u8 = core::ptr::null_mut();
    if !heapmem1.is_null() {
        heapmem2 = do_alloc_heapmem(readsz);
        if !heapmem2.is_null() {
            result = 0;
            let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
            let mut out1 = 0usize;
            let mut out2 = 0usize;
            let mut cur = heap;
            while unsafe { *cur } != 0 {
                if do_type_check(typ, cur) > 0
                    && do_split_str_comma_index(g_arg, cur, 3) == 0
                    && cstr_eq(g_arg, comb1)
                {
                    while unsafe { *cur } != 0 && unsafe { *cur } != b'\n' {
                        unsafe {
                            *heapmem1.add(out1) = *cur;
                        }
                        out1 += 1;
                        cur = unsafe { cur.add(1) };
                    }
                    if unsafe { *cur } == b'\n' {
                        unsafe {
                            *heapmem1.add(out1) = b'\n';
                        }
                        out1 += 1;
                        cur = unsafe { cur.add(1) };
                    }
                    result += 1;
                    if out2 != 0 {
                        isbeforeend1 = 1;
                    }
                } else {
                    while unsafe { *cur } != 0 && unsafe { *cur } != b'\n' {
                        unsafe {
                            *heapmem2.add(out2) = *cur;
                        }
                        out2 += 1;
                        cur = unsafe { cur.add(1) };
                    }
                    if unsafe { *cur } == b'\n' {
                        unsafe {
                            *heapmem2.add(out2) = b'\n';
                        }
                        out2 += 1;
                        cur = unsafe { cur.add(1) };
                    }
                }
            }
            if isbeforeend1 != 0 {
                unsafe {
                    core::ptr::copy_nonoverlapping(heapmem2, heapmem1.add(out1), out2);
                }
                result = do_write_noencode_netcnf_atomic(
                    dir_name,
                    heapmem1,
                    (out1 + out2) as i32,
                );
            }
        }
    }
    do_free_heapmem(heap);
    do_free_heapmem(heapmem1);
    do_free_heapmem(heapmem2);
    if dir_is_pfs(dir_name)
        && unsafe { iomanX_sync(dir_name, 0) } == -EIO
    {
        return -18;
    }
    result
}

#[inline(never)]
fn do_delete_all_inner(dev: *const u8) -> i32 {
    let file_path = unsafe { (*g()).netcnf_file_path.as_mut_ptr() };
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    if dir_is_mc(dev) {
        let mut i = 0usize;
        while unsafe { *dev.add(i) } != b':' {
            unsafe { *file_path.add(i) = *dev.add(i) };
            i += 1;
        }
        unsafe {
            *file_path.add(i) = b':';
            *file_path.add(i + 1) = 0;
        }
        do_safe_strcat(file_path, 0x100, msg_bwnetcnf_dir(), 1199);
        let dfd1 = do_dopen_wrap(file_path);
        if dfd1 < 0 {
            return 0;
        }
        loop {
            let mut statname = IoxDirent {
                stat: IoxStat {
                    mode: 0,
                    attr: 0,
                    size: 0,
                    ctime: [0; 8],
                    atime: [0; 8],
                    mtime: [0; 8],
                    hisize: 0,
                    private: [0; 6],
                },
                name: [0; 256],
                privdata: core::ptr::null_mut(),
            };
            let dread_res = do_dread_wrap(dfd1, &mut statname);
            if dread_res <= 0 {
                break;
            }
            if !cstr_eq(statname.name.as_ptr(), msg_dot())
                && !cstr_eq(statname.name.as_ptr(), msg_dotdot())
            {
                do_safe_make_pathname(
                    dir_name,
                    0x100,
                    file_path,
                    statname.name.as_ptr(),
                );
                if do_remove_wrap(dir_name) < 0 {
                    do_dclose_wrap(dfd1);
                    return -7;
                }
            }
        }
        do_dclose_wrap(dfd1);
        let rr = unsafe { iomanX_rmdir(file_path) };
        return if rr < 0 { -7 } else { 0 };
    } else if dir_is_pfs(dev) {
        let mut i = 0usize;
        while unsafe { *dev.add(i) } != b':' {
            unsafe { *file_path.add(i) = *dev.add(i) };
            i += 1;
        }
        unsafe {
            *file_path.add(i) = b':';
            *file_path.add(i + 1) = 0;
        }
        do_safe_strcat(file_path, 0x100, msg_etc_network(), 1229);
        let dfd2 = do_dopen_wrap(file_path);
        if dfd2 < 0 {
            return if dfd2 == -EIO { -18 } else { 0 };
        }
        let mut dread_res: i32;
        loop {
            let mut statname = IoxDirent {
                stat: IoxStat {
                    mode: 0,
                    attr: 0,
                    size: 0,
                    ctime: [0; 8],
                    atime: [0; 8],
                    mtime: [0; 8],
                    hisize: 0,
                    private: [0; 6],
                },
                name: [0; 256],
                privdata: core::ptr::null_mut(),
            };
            dread_res = do_dread_wrap(dfd2, &mut statname);
            if dread_res <= 0 {
                break;
            }
            if !cstr_eq(statname.name.as_ptr(), msg_dot())
                && !cstr_eq(statname.name.as_ptr(), msg_dotdot())
            {
                do_safe_make_pathname(
                    dir_name,
                    0x100,
                    file_path,
                    statname.name.as_ptr(),
                );
                let remove_res2 = do_remove_wrap(dir_name);
                if remove_res2 < 0 {
                    do_dclose_wrap(dfd2);
                    return if remove_res2 == -EIO { -18 } else { -7 };
                }
            }
        }
        if dread_res == -EIO {
            do_dclose_wrap(dfd2);
            return -18;
        }
        do_dclose_wrap(dfd2);
        let rmdir_res1 = unsafe { iomanX_rmdir(file_path) };
        if rmdir_res1 >= 0 {
            if unsafe { iomanX_sync(file_path, 0) } != -EIO {
                0
            } else {
                -18
            }
        } else if rmdir_res1 == -EIO {
            -18
        } else {
            -7
        }
    } else {
        -17
    }
}

#[inline(never)]
fn do_check_special_provider_inner(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    e: *mut NetCnfEnv,
) -> i32 {
    let dir_name = unsafe { (*g()).dir_name.as_mut_ptr() };
    let mut result = do_handle_fname(dir_name, 0x100, fname);
    if result < 0 {
        return result;
    }
    let comb2 = unsafe { (*g()).combination_buf2.as_mut_ptr() };
    result = do_handle_combination_path(typ, dir_name, comb2, 0x100, usr_name);
    if result < 0 {
        return result;
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).check_special_provider_heapptr) };
    result = do_read_current_netcnf_nodecode(dir_name, heap_slot);
    if result <= 0 {
        return if result == 0 { -3 } else { result };
    }
    let heap = unsafe { *heap_slot };
    let mut curcount = 0i32;
    let g_arg = unsafe { (*g()).arg_fname.as_mut_ptr() };
    let mut cur = heap;
    while unsafe { *cur } != 0 {
        if do_type_check(typ, cur) > 0
            && do_split_str_comma_index(g_arg, cur, 3) == 0
            && cstr_eq(g_arg, comb2)
            && do_split_str_comma_index(unsafe { (*e).lbuf.as_mut_ptr() }, cur, 2) == 0
        {
            curcount += 1;
        }
        cur = do_get_str_line_mut(cur);
    }
    let retres = if curcount != 0 {
        // e->lbuf/dbuf reuse as in upstream (dentry path staging).
        let resolved = do_handle_netcnf_dirname(
            dir_name,
            unsafe { (*e).lbuf.as_ptr() },
            unsafe { (*e).dbuf.as_mut_ptr() },
        );
        if !resolved.is_null() {
            do_read_check_netcnf(
                unsafe { (*e).dbuf.as_ptr() },
                typ,
                unsafe { (*e).f_no_check_magic },
                unsafe { (*e).f_no_decode },
            )
        } else {
            -11
        }
    } else {
        -8
    };
    do_free_heapmem(heap);
    retres
}

// ---------- env allocator + parsing ----------

#[inline(never)]
fn do_alloc_mem_inner(e: *mut NetCnfEnv, size: u32, align: i32) -> *mut u8 {
    let mem_ptr = unsafe { (*e).mem_ptr as *mut u8 };
    if mem_ptr.is_null() {
        unsafe { (*e).alloc_err += 1 };
        return core::ptr::null_mut();
    }
    let mask = (1usize << (align as u32)).wrapping_sub(1);
    let retptr = unsafe {
        (((mem_ptr as usize).wrapping_add(mask)) & !mask) as *mut u8
    };
    if unsafe { retptr.add(size as usize) } >= unsafe { (*e).mem_last as *mut u8 } {
        unsafe { (*e).alloc_err += 1 };
        return core::ptr::null_mut();
    }
    unsafe {
        (*e).mem_ptr = retptr.add(size as usize) as *mut c_void;
        core::ptr::write_bytes(retptr, 0, size as usize);
    }
    retptr
}

#[inline(never)]
fn do_netcnf_parse_string(e: *mut NetCnfEnv, e_arg_in: *const u8) -> *const u8 {
    let dbuf_base = unsafe { (*e).dbuf.as_mut_ptr() };
    if unsafe { *e_arg_in } != b'"' {
        return e_arg_in;
    }
    let mut err = 0i32;
    let mut argbegin = unsafe { e_arg_in.add(1) };
    let mut dbuf = dbuf_base;
    while unsafe { *argbegin } != 0
        && unsafe { *argbegin } != b'"'
        && unsafe { dbuf.add(1) } < unsafe { dbuf_base.add(1023) }
    {
        let mut argchr: u8 = unsafe { *argbegin };
        argbegin = unsafe { argbegin.add(1) };
        if argchr == b'\\' {
            if unsafe { *argbegin } == 0 {
                err = 1;
                break;
            }
            argchr = 0;
            let esc = unsafe { *argbegin };
            if (esc as u32).wrapping_sub(b'0' as u32) >= 8 {
                if esc == b'x' || esc == b'X' {
                    argbegin = unsafe { argbegin.add(1) };
                    argchr = 0;
                    if !unsafe { *argbegin }.is_ascii_hexdigit() {
                        err = 2;
                        break;
                    }
                    let mut i = 0;
                    while i < 2 && unsafe { *argbegin }.is_ascii_hexdigit() {
                        let b = unsafe { *argbegin };
                        let digit = if b.is_ascii_digit() {
                            b - b'0'
                        } else if b.is_ascii_lowercase() {
                            b - b'W'
                        } else {
                            b - b'7'
                        };
                        argchr = (argchr.wrapping_mul(16)).wrapping_add(digit);
                        argbegin = unsafe { argbegin.add(1) };
                        i += 1;
                    }
                } else {
                    argchr = esc;
                    argbegin = unsafe { argbegin.add(1) };
                    argchr = match argchr {
                        b'a' => 7,
                        b'b' => 8,
                        b'f' => 12,
                        b'n' => 10,
                        b'r' => 13,
                        b't' => 9,
                        b'v' => 11,
                        _ => argchr,
                    };
                }
            } else {
                let mut i = 0;
                while i < 3
                    && (unsafe { *argbegin } as u32).wrapping_sub(b'0' as u32) < 8
                {
                    argchr = argchr.wrapping_mul(8).wrapping_add(unsafe { *argbegin } - b'0');
                    argbegin = unsafe { argbegin.add(1) };
                    i += 1;
                }
            }
        } else if (argchr as u32).wrapping_sub(129) < 0x1F
            || (argchr as u32).wrapping_sub(224) < 0x1D
        {
            let nb = unsafe { *argbegin };
            if (nb.wrapping_sub(64) as u32) < 0xBD && nb != 127 {
                unsafe {
                    *dbuf = argchr;
                    dbuf = dbuf.add(1);
                }
                argchr = nb;
                argbegin = unsafe { argbegin.add(1) };
            }
        }
        unsafe {
            *dbuf = argchr;
            dbuf = dbuf.add(1);
        }
    }
    if err == 0 {
        if unsafe { *argbegin } != b'"' {
            err = 3;
        } else if unsafe { *argbegin.add(1) } != 0 {
            err = 4;
        }
    }
    if err != 0 {
        unsafe {
            printf(
                msg_line_prefix(),
                (*e).fname,
                (*e).lno,
            );
            match err {
                1 => {
                    printf(b"invalid escape (%s)".as_ptr(), e_arg_in);
                }
                2 => {
                    printf(b"missing hexa-decimal(%s)".as_ptr(), e_arg_in);
                }
                3 => {
                    printf(b"invalid quote (%s)".as_ptr(), e_arg_in);
                }
                _ => {
                    printf(b"invalid extra chars (%s)".as_ptr(), e_arg_in);
                }
            }
            printf(b"\n\0".as_ptr());
            (*e).syntax_err += 1;
        }
        return core::ptr::null();
    }
    unsafe { *dbuf = 0 };
    dbuf_base
}

#[inline(never)]
fn do_alloc_mem_for_write(e: *mut NetCnfEnv, str_: *const u8) -> *mut u8 {
    let len = cstr_len(str_);
    let ptr = do_alloc_mem_inner(e, (len + 1) as u32, 0);
    if ptr.is_null() {
        return ptr;
    }
    cstr_copy(ptr, str_);
    ptr
}

#[inline(never)]
fn do_check_e_arg(e: *mut NetCnfEnv, e_arg: *const u8) -> *mut u8 {
    let parsed = do_netcnf_parse_string(e, e_arg);
    if parsed.is_null() {
        core::ptr::null_mut()
    } else {
        do_alloc_mem_for_write(e, parsed)
    }
}

#[inline(never)]
fn do_parse_number(e: *mut NetCnfEnv, e_arg: *const u8, n_result: *mut u32) -> i32 {
    let mut e_arg_1 = e_arg;
    let mut curbasex: u32 = 10;
    if unsafe { *e_arg } == b'0' && unsafe { *e_arg.add(1) } != 0 {
        e_arg_1 = unsafe { e_arg.add(1) };
        curbasex = 8;
        if unsafe { *e_arg.add(1) } == b'x' {
            e_arg_1 = unsafe { e_arg.add(2) };
            curbasex = 16;
        }
    }
    let mut curnum: u32 = 0;
    if unsafe { *e_arg_1 } != 0 {
        loop {
            let byte = unsafe { *e_arg_1 };
            let mut num = (byte as u32).wrapping_sub(b'0' as u32);
            if num >= 0xA {
                num = (byte as u32).wrapping_sub(b'W' as u32);
                if (byte as u32).wrapping_sub(b'a' as u32) >= 6 {
                    break;
                }
            }
            if num >= curbasex {
                break;
            }
            e_arg_1 = unsafe { e_arg_1.add(1) };
            curnum = curnum.wrapping_mul(curbasex).wrapping_add(num);
            if unsafe { *e_arg_1 } == 0 {
                unsafe { *n_result = curnum };
                return 0;
            }
        }
    }
    unsafe {
        printf(
            msg_line_prefix(),
            (*e).fname,
            (*e).lno,
        );
        printf(b"invalid digit (%s)".as_ptr(), e_arg);
        printf(b"\n\0".as_ptr());
        (*e).syntax_err += 1;
    }
    -1
}

#[inline(never)]
fn do_netcnfname2address_wrap(
    e: *mut NetCnfEnv,
    buf: *const u8,
    paddr: *mut NetCnfAddress,
) -> i32 {
    let errret = unsafe { sceNetCnfName2Address(paddr, buf) };
    if errret < 0 {
        unsafe {
            printf(
                msg_line_prefix(),
                (*e).fname,
                (*e).lno,
            );
            printf(b"sceNetCnfName2Address(%s) -> %d\n".as_ptr(), buf, errret);
            printf(b"\n\0".as_ptr());
            (*e).syntax_err += 1;
        }
        return -1;
    }
    0
}

#[inline(never)]
fn do_parse_phone_argument(
    e: *mut NetCnfEnv,
    opt_argc: i32,
    opt_argv: *const *const u8,
    p_result: *mut u32,
) -> i32 {
    let mut bitflags1: u32 = 0;
    let mut i = 0;
    while i < opt_argc {
        let arg = unsafe { *opt_argv.add(i as usize) };
        if cstr_eq(arg, b"phase\0".as_ptr()) {
            bitflags1 |= 1;
        } else if cstr_eq(arg, b"cp\0".as_ptr()) {
            bitflags1 |= 2;
        } else if cstr_eq(arg, b"auth\0".as_ptr()) {
            bitflags1 |= 4;
        } else if cstr_eq(arg, b"chat\0".as_ptr()) {
            bitflags1 |= 8;
        } else if cstr_eq(arg, b"private\0".as_ptr()) {
            bitflags1 |= 0x10;
        } else if cstr_eq(arg, b"dll\0".as_ptr()) {
            bitflags1 |= 0x20;
        } else if cstr_eq(arg, b"dump\0".as_ptr()) {
            bitflags1 |= 0x40;
        } else if cstr_eq(arg, b"timer\0".as_ptr()) {
            bitflags1 |= 0x10000;
        } else if cstr_eq(arg, b"event\0".as_ptr()) {
            bitflags1 |= 0x20000;
        } else {
            let mut numval: u32 = 0;
            if do_parse_number(e, arg, &mut numval) != 0 {
                return -1;
            }
        }
        i += 1;
    }
    unsafe { *p_result = bitflags1 };
    0
}

#[inline(never)]
fn do_check_interface_keyword(
    e: *mut NetCnfEnv,
    display_name_arg: *const u8,
    attach_ifc_arg: *const u8,
    attach_dev_arg: *const u8,
) -> i32 {
    let pair = do_alloc_mem_inner(e, core::mem::size_of::<NetCnfPair>() as u32, 2)
        as *mut NetCnfPair;
    if pair.is_null() {
        return -1;
    }
    unsafe {
        (*pair).display_name = do_check_e_arg(e, display_name_arg);
        if (*pair).display_name.is_null() {
            return -1;
        }
        (*pair).attach_ifc = do_check_e_arg(e, attach_ifc_arg);
        if (*pair).attach_ifc.is_null() {
            return -1;
        }
        if !attach_dev_arg.is_null() && *attach_dev_arg != 0 {
            (*pair).attach_dev = do_check_e_arg(e, attach_dev_arg);
            if (*pair).attach_dev.is_null() {
                return -1;
            }
        }
        let root = (*e).root;
        let pair_tail = (*root).pair_tail;
        (*pair).back = pair_tail;
        let link_target = if pair_tail.is_null() {
            root as *mut NetCnfPair
        } else {
            pair_tail
        };
        (*link_target).forw = pair;
        (*pair).forw = core::ptr::null_mut();
        (*root).pair_tail = pair;
    }
    0
}

#[inline(never)]
fn do_check_nameserver(
    e: *mut NetCnfEnv,
    ifc: *mut NetCnfInterface,
    opt_argc: i32,
    opt_argv: *const *const u8,
) -> i32 {
    if opt_argc < 3 {
        return 0;
    }
    let a1 = unsafe { *opt_argv.add(1) };
    let addordel = if cstr_eq(a1, b"add\0".as_ptr()) {
        1
    } else if cstr_eq(a1, b"del\0".as_ptr()) {
        2
    } else {
        return 0;
    };
    let mem = do_alloc_mem_inner(e, core::mem::size_of::<NameserverRec>() as u32, 2)
        as *mut NameserverRec;
    if mem.is_null() {
        return -1;
    }
    unsafe {
        (*mem).cmd.code = addordel;
        if do_netcnfname2address_wrap(e, *opt_argv.add(2), &mut (*mem).address) != 0 {
            return -1;
        }
        (*mem).cmd.back = (*ifc).cmd_tail;
        if !(*ifc).cmd_tail.is_null() {
            (*(*ifc).cmd_tail).forw = &mut (*mem).cmd;
        } else {
            (*ifc).cmd_head = &mut (*mem).cmd;
        }
        (*mem).cmd.forw = core::ptr::null_mut();
        (*ifc).cmd_tail = &mut (*mem).cmd;
    }
    0
}

#[inline(never)]
fn do_check_route(
    e: *mut NetCnfEnv,
    ifc: *mut NetCnfInterface,
    opt_argc: i32,
    opt_argv: *const *const u8,
) -> i32 {
    if opt_argc < 3 {
        return 0;
    }
    let a1 = unsafe { *opt_argv.add(1) };
    let addordel = if cstr_eq(a1, b"add\0".as_ptr()) {
        3
    } else if cstr_eq(a1, b"del\0".as_ptr()) {
        4
    } else {
        return 0;
    };
    let mem = do_alloc_mem_inner(e, core::mem::size_of::<RouteRec>() as u32, 2) as *mut RouteRec;
    if mem.is_null() {
        return -1;
    }
    let mut i = 2i32;
    unsafe {
        (*mem).cmd.code = addordel;
        let ai = *opt_argv.add(i as usize);
        if cstr_eq(ai, b"-net\0".as_ptr()) {
            i += 1;
            (*mem).re.flags &= !2;
        } else if cstr_eq(ai, b"-host\0".as_ptr()) {
            i += 1;
            (*mem).re.flags |= 2;
        }
    }
    if i >= opt_argc {
        return 0;
    }
    unsafe {
        if do_netcnfname2address_wrap(e, core::ptr::null(), &mut (*mem).re.dstaddr) != 0 {
            return -1;
        }
        if do_netcnfname2address_wrap(e, core::ptr::null(), &mut (*mem).re.gateway) != 0 {
            return -1;
        }
        if do_netcnfname2address_wrap(e, core::ptr::null(), &mut (*mem).re.genmask) != 0 {
            return -1;
        }
        let ai = *opt_argv.add(i as usize);
        if !cstr_eq(ai, b"default\0".as_ptr())
            && do_netcnfname2address_wrap(e, ai, &mut (*mem).re.dstaddr) != 0
        {
            return -1;
        }
    }
    i += 1;
    while i < opt_argc {
        let ai = unsafe { *opt_argv.add(i as usize) };
        if cstr_eq(ai, b"gw\0".as_ptr()) {
            if unsafe {
                do_netcnfname2address_wrap(e, *opt_argv.add((i + 1) as usize), &mut (*mem).re.gateway)
            } != 0
            {
                return -1;
            }
            unsafe {
                (*mem).re.flags |= 4;
            }
        } else if cstr_eq(ai, b"netmask\0".as_ptr()) {
            if unsafe {
                do_netcnfname2address_wrap(e, *opt_argv.add((i + 1) as usize), &mut (*mem).re.genmask)
            } != 0
            {
                return -1;
            }
        }
        i += 2;
    }
    unsafe {
        (*mem).cmd.back = (*ifc).cmd_tail;
        if !(*ifc).cmd_tail.is_null() {
            (*(*ifc).cmd_tail).forw = &mut (*mem).cmd;
        } else {
            (*ifc).cmd_head = &mut (*mem).cmd;
        }
        (*mem).cmd.forw = core::ptr::null_mut();
        (*ifc).cmd_tail = &mut (*mem).cmd;
    }
    0
}

#[inline(never)]
fn do_init_ifc_inner(ifc: *mut NetCnfInterface) {
    let base = ifc as *mut u8;
    for opt in OPT_ATTACH_CNF.iter() {
        if opt.key.is_null() {
            break;
        }
        match opt.typ {
            49 | 98 | 99 => unsafe {
                *base.add(opt.offset as usize) = 0xFF;
            },
            52 | 68 | 76 | 80 | 84 => unsafe {
                core::ptr::write_unaligned(
                    base.add(opt.offset as usize) as *mut u32,
                    0xFFFF_FFFF,
                );
            },
            _ => {}
        }
    }
}

#[inline(never)]
fn do_check_args(e: *mut NetCnfEnv, unknown_list: *mut NetCnfUnknownList) -> i32 {
    let mut lenx1: usize = 0;
    let mut i = 0;
    while i < unsafe { (*e).ac } {
        lenx1 += 3 + cstr_len(unsafe { (*e).av[i as usize] });
        i += 1;
    }
    let listtmp = do_alloc_mem_inner(
        e,
        (core::mem::size_of::<NetCnfUnknown>() + lenx1) as u32,
        2,
    ) as *mut NetCnfUnknown;
    if listtmp.is_null() {
        return -1;
    }
    let mut cpydst = unsafe { (listtmp as *mut u8).add(core::mem::size_of::<NetCnfUnknown>()) };
    let mut i = 0;
    while i < unsafe { (*e).ac } {
        let src = unsafe { (*e).av[i as usize] };
        let cpysz = cstr_len(src);
        unsafe {
            core::ptr::copy_nonoverlapping(src, cpydst, cpysz);
            *cpydst.add(cpysz) = if i < unsafe { (*e).ac } - 1 { 32 } else { 0 };
        }
        cpydst = unsafe { cpydst.add(cpysz + 1) };
        i += 1;
    }
    unsafe {
        (*listtmp).back = (*unknown_list).tail;
        if !(*unknown_list).tail.is_null() {
            (*(*unknown_list).tail).forw = listtmp;
        } else {
            (*unknown_list).head = listtmp;
        }
        (*listtmp).forw = core::ptr::null_mut();
        (*unknown_list).tail = listtmp;
    }
    0
}

#[inline(never)]
fn do_check_other_keywords(
    e: *mut NetCnfEnv,
    options: &'static [NetCnfOption],
    cnfdata: *mut u8,
    unknown_list: *mut NetCnfUnknownList,
) -> i32 {
    let av0 = unsafe { (*e).av[0] };
    let wasprefixed: i32 = if unsafe { *av0 } == b'-' { 1 } else { 0 };
    let keyname = unsafe { av0.add(wasprefixed as usize) };
    if unsafe { *keyname } != 0 {
        let mut opt_idx = 0usize;
        while !options[opt_idx].key.is_null()
            && !cstr_eq(keyname, options[opt_idx].key)
        {
            opt_idx += 1;
        }
        let options_hit = &options[opt_idx];
        if options_hit.key.is_null() {
            return do_check_args(e, unknown_list);
        }
        let offset = options_hit.offset as usize;
        let mut numval: u32 = 0;
        let ac = unsafe { (*e).ac };
        let av1 = |idx: i32| unsafe { (*e).av[idx as usize] };
        match options_hit.typ as u8 {
            b'1' => {
                numval = 0xFF;
                if wasprefixed == 0 && (ac < 2 || do_parse_number(e, av1(1), &mut numval) != 0) {
                    // fall through to syntax error below
                } else {
                    unsafe { *cnfdata.add(offset) = numval as u8 };
                    return 0;
                }
            }
            b'4' => {
                numval = 0xFFFF_FFFF;
                if wasprefixed == 0 && (ac < 2 || do_parse_number(e, av1(1), &mut numval) != 0) {
                } else {
                    unsafe {
                        core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, numval);
                    }
                    return 0;
                }
            }
            b'A' => {
                if wasprefixed == 0 {
                    if ac < 2 {
                        // fallthrough to syntax error
                    } else if cstr_eq(av1(1), msg_any()) {
                        numval = 0;
                    } else if cstr_eq(av1(1), b"pap\0".as_ptr()) {
                        numval = 1;
                    } else if cstr_eq(av1(1), b"chap\0".as_ptr()) {
                        numval = 2;
                    } else if cstr_eq(av1(1), b"pap/chap\0".as_ptr()) {
                        numval = 3;
                    } else if cstr_eq(av1(1), b"chap/pap\0".as_ptr()) {
                        numval = 4;
                    } else if do_parse_number(e, av1(1), &mut numval) != 0 {
                        return -1;
                    }
                    unsafe { *cnfdata.add(offset) = numval as u8 };
                }
                if cstr_eq(av0, b"want.auth\0".as_ptr()) {
                    unsafe { *cnfdata.add(171) = (wasprefixed == 0) as u8 };
                } else {
                    unsafe { *cnfdata.add(247) = (wasprefixed == 0) as u8 };
                }
                return 0;
            }
            b'C' => {
                if wasprefixed == 0 {
                    if ac < 2 || do_parse_number(e, av1(1), &mut numval) != 0 {
                    } else {
                        unsafe {
                            core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, numval);
                        }
                    }
                }
                if cstr_eq(av0, b"want.accm\0".as_ptr()) {
                    unsafe { *cnfdata.add(170) = (wasprefixed == 0) as u8 };
                } else {
                    unsafe { *cnfdata.add(246) = (wasprefixed == 0) as u8 };
                }
                return 0;
            }
            b'D' => {
                numval = 0xFFFF_FFFF;
                if wasprefixed == 0 {
                    if ac < 2 {
                    } else if cstr_eq(av1(1), b"tone\0".as_ptr()) {
                        numval = 0;
                    } else if cstr_eq(av1(1), b"pulse\0".as_ptr()) {
                        numval = 1;
                    } else if cstr_eq(av1(1), msg_any()) {
                        numval = 2;
                    } else if do_parse_number(e, av1(1), &mut numval) != 0 {
                        return -1;
                    }
                }
                unsafe {
                    core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, numval);
                }
                return 0;
            }
            b'L' => {
                numval = 0xFFFF_FFFF;
                if wasprefixed == 0 {
                    let argv_base = unsafe { (*e).av.as_ptr().add(1) };
                    if do_parse_phone_argument(e, ac - 1, argv_base, &mut numval) != 0 {
                        return -1;
                    }
                }
                unsafe {
                    core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, numval);
                }
                return 0;
            }
            b'M' => {
                if wasprefixed == 0 {
                    if ac < 2 || do_parse_number(e, av1(1), &mut numval) != 0 {
                    } else {
                        unsafe {
                            core::ptr::write_unaligned(
                                cnfdata.add(offset) as *mut u16,
                                numval as u16,
                            );
                        }
                    }
                }
                if cstr_eq(av0, b"want.mru\0".as_ptr()) {
                    unsafe { *cnfdata.add(169) = (wasprefixed == 0) as u8 };
                } else {
                    unsafe { *cnfdata.add(245) = (wasprefixed == 0) as u8 };
                }
                return 0;
            }
            b'P' => {
                numval = 0xFFFF_FFFF;
                if wasprefixed == 0 {
                    if ac < 2 {
                    } else if cstr_eq(av1(1), b"auto\0".as_ptr()) {
                        numval = 1;
                    } else if cstr_eq(av1(1), b"10\0".as_ptr()) {
                        numval = 2;
                    } else if cstr_eq(av1(1), b"10_fd\0".as_ptr()) {
                        numval = 3;
                    } else if cstr_eq(av1(1), b"10_fd_pause\0".as_ptr()) {
                        numval = 4;
                    } else if cstr_eq(av1(1), b"tx\0".as_ptr()) {
                        numval = 5;
                    } else if cstr_eq(av1(1), b"tx_fd\0".as_ptr()) {
                        numval = 6;
                    } else if cstr_eq(av1(1), b"tx_fd_pause\0".as_ptr()) {
                        numval = 7;
                    } else if do_parse_number(e, av1(1), &mut numval) != 0 {
                        return -1;
                    }
                }
                unsafe {
                    core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, numval);
                }
                return 0;
            }
            b'T' => {
                numval = 0xFFFF_FFFF;
                if wasprefixed == 0 {
                    if ac < 2 {
                    } else {
                        if cstr_eq(av1(1), msg_any()) {
                            numval = 0;
                        }
                        // Upstream bug preserved: the "any" check
                        // above is not chained with else-if, so
                        // "any" falls into parse_number and fails.
                        if cstr_eq(av1(1), b"eth\0".as_ptr()) {
                            numval = 1;
                        } else if cstr_eq(av1(1), b"ppp\0".as_ptr()) {
                            numval = 2;
                        } else if cstr_eq(av1(1), b"nic\0".as_ptr()) {
                            numval = 3;
                        } else if do_parse_number(e, av1(1), &mut numval) != 0 {
                            return -1;
                        }
                    }
                }
                unsafe {
                    core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, numval);
                }
                return 0;
            }
            b'b' => {
                unsafe { *cnfdata.add(offset) = (wasprefixed == 0) as u8 };
                return 0;
            }
            b'c' => {
                numval = 255;
                if wasprefixed == 0 {
                    if ac < 2 {
                    } else if cstr_eq(av1(1), b"no\0".as_ptr()) {
                        numval = 0;
                    } else if cstr_eq(av1(1), b"md5\0".as_ptr()) {
                        numval = 5;
                    } else if cstr_eq(av1(1), b"ms\0".as_ptr()) {
                        numval = 128;
                    } else if cstr_eq(av1(1), b"ms-v1\0".as_ptr()) {
                        numval = 128;
                    } else if cstr_eq(av1(1), b"ms-v2\0".as_ptr()) {
                        numval = 129;
                    } else if do_parse_number(e, av1(1), &mut numval) != 0 {
                        return -1;
                    }
                }
                unsafe { *cnfdata.add(offset) = numval as u8 };
                return 0;
            }
            b'p' => {
                if wasprefixed == 0 {
                    if ac < 2 {
                    } else {
                        let v = do_check_e_arg(e, av1(1));
                        unsafe {
                            *(cnfdata.add(offset) as *mut *mut u8) = v;
                        }
                        return if v.is_null() { -1 } else { 0 };
                    }
                } else {
                    unsafe {
                        core::ptr::write_unaligned(cnfdata.add(offset) as *mut u32, 0);
                    }
                    return 0;
                }
            }
            _ => {
                return unsafe {
                    printf(
                        b"netcnf: internal load err (%d, type=%c)\n\0".as_ptr(),
                        606,
                        options_hit.typ as i32,
                    )
                };
            }
        }
    }
    unsafe {
        printf(
            msg_line_prefix(),
            (*e).fname,
            (*e).lno,
        );
        printf(b"ac=%d".as_ptr(), (*e).ac);
        printf(b"\n\0".as_ptr());
        (*e).syntax_err += 1;
    }
    -1
}

type ReadCb = fn(*mut NetCnfEnv, *mut c_void) -> i32;

#[inline(never)]
fn do_handle_net_cnf(e: *mut NetCnfEnv, _userdata: *mut c_void) -> i32 {
    let av0 = unsafe { (*e).av[0] };
    let wasprefixed = (unsafe { *av0 } == b'-') as i32;
    let keyname = unsafe { av0.add(wasprefixed as usize) };
    if !cstr_eq(keyname, b"interface\0".as_ptr()) {
        if !cstr_eq(keyname, b"zero_prefix\0".as_ptr()) {
            let root = unsafe { (*e).root };
            return do_check_other_keywords(
                e,
                OPT_NET_CNF,
                root as *mut u8,
                unsafe { core::ptr::addr_of_mut!((*root).unknown_list) },
            );
        }
        unsafe {
            printf(
                msg_line_prefix(),
                (*e).fname,
                (*e).lno,
            );
            printf(b"obsoleted keyword (%s)".as_ptr(), keyname);
            printf(b"\n\0".as_ptr());
            (*e).syntax_err += 1;
        }
        return 0;
    }
    if wasprefixed != 0 {
        return 0;
    }
    if unsafe { (*e).ac } < 3 {
        unsafe {
            printf(
                msg_line_prefix(),
                (*e).fname,
                (*e).lno,
            );
            printf(b"ac=%d".as_ptr(), (*e).ac);
            printf(b"\n\0".as_ptr());
            (*e).syntax_err += 1;
        }
        return -1;
    }
    let dev_arg = if unsafe { (*e).ac } >= 4 {
        unsafe { (*e).av[3] }
    } else {
        core::ptr::null()
    };
    if do_check_interface_keyword(
        e,
        unsafe { (*e).av[1] },
        unsafe { (*e).av[2] },
        dev_arg,
    ) != 0
    {
        -1
    } else {
        0
    }
}

#[inline(never)]
fn do_handle_attach_cnf(e: *mut NetCnfEnv, userdata: *mut c_void) -> i32 {
    let ifc = userdata as *mut NetCnfInterface;
    let av0 = unsafe { (*e).av[0] };
    let wasprefixed = (unsafe { *av0 } == b'-') as i32;
    let keyname = unsafe { av0.add(wasprefixed as usize) };
    if cstr_starts(keyname, b"phone_number") {
        let mut keyasnum: i32 = 0;
        let digit_at = unsafe { *keyname.add(12) };
        if digit_at != 0 {
            if !digit_at.is_ascii_digit() || unsafe { *keyname.add(13) } != 0 {
                return 0;
            }
            keyasnum = (digit_at - b'0') as i32;
        }
        if wasprefixed != 0 {
            unsafe {
                (*ifc).phone_numbers[keyasnum as usize] = core::ptr::null_mut();
            }
            return 0;
        }
        if unsafe { (*e).ac } >= 2 {
            let v = do_check_e_arg(e, unsafe { (*e).av[1] });
            unsafe {
                (*ifc).phone_numbers[keyasnum as usize] = v;
            }
            return if v.is_null() { -1 } else { 0 };
        }
    } else if cstr_eq(keyname, b"nameserver\0".as_ptr()) {
        if wasprefixed == 0 {
            let argv_base = unsafe { (*e).av.as_ptr() };
            return do_check_nameserver(e, ifc, unsafe { (*e).ac }, argv_base);
        }
    } else if cstr_eq(keyname, b"route\0".as_ptr()) {
        if wasprefixed == 0 {
            let argv_base = unsafe { (*e).av.as_ptr() };
            return do_check_route(e, ifc, unsafe { (*e).ac }, argv_base);
        }
    } else if cstr_eq(keyname, b"zero_prefix\0".as_ptr())
        || cstr_eq(keyname, b"dial_cnf\0".as_ptr())
    {
        unsafe {
            printf(
                msg_line_prefix(),
                (*e).fname,
                (*e).lno,
            );
            printf(b"obsoleted keyword (%s)".as_ptr(), keyname);
            printf(b"\n\0".as_ptr());
            (*e).syntax_err += 1;
        }
    } else {
        return do_check_other_keywords(
            e,
            OPT_ATTACH_CNF,
            ifc as *mut u8,
            unsafe { core::ptr::addr_of_mut!((*ifc).unknown_list) },
        );
    }
    0
}

#[inline(never)]
fn do_handle_dial_cnf(e: *mut NetCnfEnv, userdata: *mut c_void) -> i32 {
    let dial = userdata as *mut NetCnfDial;
    let av0 = unsafe { (*e).av[0] };
    let wasprefixed = (unsafe { *av0 } == b'-') as i32;
    let keyname = unsafe { av0.add(wasprefixed as usize) };
    if !cstr_eq(keyname, b"dialing_type_string\0".as_ptr()) {
        return do_check_other_keywords(
            e,
            OPT_DIAL_CNF,
            dial as *mut u8,
            unsafe { core::ptr::addr_of_mut!((*dial).unknown_list) },
        );
    }
    if wasprefixed != 0 || unsafe { (*e).ac } < 2 {
        return 0;
    }
    unsafe {
        (*dial).tone_dial = do_check_e_arg(e, (*e).av[1]);
        if (*dial).tone_dial.is_null() {
            return -1;
        }
        if (*e).ac < 3 {
            return 0;
        }
        (*dial).pulse_dial = do_check_e_arg(e, (*e).av[2]);
        if (*dial).pulse_dial.is_null() {
            return -1;
        }
        if (*e).ac < 4 {
            return 0;
        }
        (*dial).any_dial = do_check_e_arg(e, (*e).av[3]);
        if (*dial).any_dial.is_null() {
            -1
        } else {
            0
        }
    }
}

#[inline(never)]
fn do_check_line_buffer(e: *mut NetCnfEnv, lbuf_end: *const u8, readcb: ReadCb, userdata: *mut c_void) -> i32 {
    let lbuf_base = unsafe { (*e).lbuf.as_mut_ptr() };
    let mut i = lbuf_end;
    while i > lbuf_base {
        let prev = unsafe { *i.sub(1) };
        if prev >= 0x21 {
            break;
        }
        i = unsafe { i.sub(1) };
    }
    unsafe { *i.cast_mut() = 0 };
    let mut j = lbuf_base;
    while unsafe { *j } != 0 && unsafe { *j }.is_ascii_whitespace() {
        j = unsafe { j.add(1) };
    }
    unsafe { (*e).ac = 0 };
    while unsafe { *j } != 0 && unsafe { (*e).ac } < 10 && unsafe { *j } != b'#' {
        unsafe { (*e).av[(*e).ac as usize] = j };
        let mut condtmp1: u32 = 0;
        if unsafe { *j } == b'#' {
            unsafe { *j = 0 };
            break;
        }
        if !unsafe { *j }.is_ascii_whitespace() {
            while unsafe { *j } != 0 {
                if unsafe { *j } == b'\\' {
                    if unsafe { *j.add(1) } != 0 {
                        j = unsafe { j.add(1) };
                    }
                } else {
                    condtmp1 = if unsafe { *j } == b'"' {
                        if condtmp1 != 0 { 0 } else { 1 }
                    } else if condtmp1 != 0 {
                        1
                    } else {
                        0
                    };
                }
                j = unsafe { j.add(1) };
                if condtmp1 == 0
                    && (unsafe { *j } == b'#' || unsafe { *j }.is_ascii_whitespace())
                {
                    break;
                }
            }
        }
        if unsafe { *j } == b'#' {
            unsafe { *j = 0 };
            break;
        }
        if unsafe { *j } != 0 {
            unsafe { *j = 0 };
            j = unsafe { j.add(1) };
        }
        while unsafe { *j } != 0 && unsafe { *j }.is_ascii_whitespace() {
            j = unsafe { j.add(1) };
        }
        unsafe { (*e).ac += 1 };
    }
    unsafe { *j = 0 };
    if unsafe { (*e).ac } <= 0 {
        0
    } else {
        readcb(e, userdata)
    }
}

#[inline(never)]
fn do_read_netcnf(e: *mut NetCnfEnv, netcnf_path: *const u8, netcnf_heap_ptr: *mut *mut u8, is_attach_cnf: i32) -> i32 {
    let result = if is_attach_cnf == 0 || unsafe { (*e).f_no_decode } != 0 {
        do_read_netcnf_no_decode(netcnf_path, netcnf_heap_ptr)
    } else {
        do_read_netcnf_decode(netcnf_path, netcnf_heap_ptr)
    };
    if result < 0 {
        unsafe { (*e).file_err += 1 };
    }
    result
}

#[inline(never)]
fn do_handle_netcnf_prerw(e: *mut NetCnfEnv, entry_buffer: *const u8) -> *const u8 {
    let lbuf = unsafe { (*e).lbuf.as_mut_ptr() };
    let result = do_handle_netcnf_dirname(unsafe { (*e).dir_name }, entry_buffer, lbuf);
    if result == lbuf {
        do_alloc_mem_for_write(e, result)
    } else {
        result
    }
}

#[inline(never)]
fn do_netcnf_read_related(
    e: *mut NetCnfEnv,
    path: *const u8,
    readcb: ReadCb,
    userdata: *mut c_void,
) -> i32 {
    if unsafe { (*e).f_verbose } != 0 {
        unsafe {
            printf(
                b"netcnf: dir=%s path=%s\n\0".as_ptr(),
                if (*e).dir_name.is_null() {
                    b"NULL\0".as_ptr()
                } else {
                    (*e).dir_name
                },
                if path.is_null() {
                    b"NULL\0".as_ptr()
                } else {
                    path
                },
            )
        };
    }
    let fullpath_owned;
    let fullpath: *const u8 = {
        let p = do_handle_netcnf_prerw(e, path);
        fullpath_owned = p;
        p
    };
    if fullpath.is_null() {
        return -1;
    }
    if unsafe { (*e).f_verbose } != 0 {
        unsafe {
            printf(b"netcnf: reading \"%s\" as ".as_ptr(), fullpath);
            if readcb as usize == do_handle_net_cnf as usize {
                printf(b"NET_CNF".as_ptr());
            } else if readcb as usize == do_handle_attach_cnf as usize {
                printf(b"ATTACH_CNF".as_ptr());
            } else if readcb as usize == do_handle_dial_cnf as usize {
                printf(b"DIAL_CNF".as_ptr());
            } else {
                printf(b"???".as_ptr());
            }
            printf(b"\n\0".as_ptr());
        }
    }
    unsafe { (*e).fname = fullpath };
    let is_attach = (readcb as usize == do_handle_attach_cnf as usize) as i32;
    let mut ptr: *mut u8 = core::ptr::null_mut();
    let read_res1 = do_read_netcnf(e, fullpath, &mut ptr, is_attach);
    if read_res1 < 0 {
        unsafe {
            printf(
                b"netcnf: can't load %s (%d)\n\0".as_ptr(),
                (*e).fname,
                read_res1,
            )
        };
        return -1;
    }
    unsafe { (*e).lno = 0 };
    let magic_ok = read_res1 >= 36
        && cstr_ncmp(ptr, msg_sony_magic(), 36);
    if unsafe { (*e).f_no_check_magic } == 0 && !magic_ok {
        unsafe {
            printf(msg_decoding_error());
            let mut i = 0;
            while i < read_res1 && i < 36 {
                let c = *ptr.add(i as usize);
                printf(
                    msg_percent_c(),
                    if (c as u32).wrapping_sub(32) < 0x5F {
                        c as i32
                    } else {
                        b'?' as i32
                    },
                );
                i += 1;
            }
            printf(b"\")\n\0".as_ptr());
        }
        do_free_heapmem(ptr);
        return -15;
    }
    let _ = fullpath_owned;
    let mut cur_linelen = 0i32;
    let lbuf_base = unsafe { (*e).lbuf.as_mut_ptr() };
    let mut lbuf = lbuf_base;
    let mut i = 0i32;
    while i < read_res1 {
        let c = unsafe { *ptr.add(i as usize) };
        if c == b'\n' {
            unsafe { (*e).lno += 1 };
            if lbuf > lbuf_base && unsafe { *lbuf.sub(1) } == b'\\' {
                lbuf = unsafe { lbuf.sub(1) };
            } else {
                cur_linelen += do_check_line_buffer(e, lbuf, readcb, userdata);
                lbuf = lbuf_base;
            }
        } else if lbuf < unsafe { lbuf_base.add(1023) } && c != b'\r' {
            unsafe {
                *lbuf = c;
                lbuf = lbuf.add(1);
            }
        }
        i += 1;
    }
    if lbuf > lbuf_base {
        cur_linelen += do_check_line_buffer(e, lbuf, readcb, userdata);
    }
    do_free_heapmem(ptr);
    cur_linelen
}

#[inline(never)]
fn do_netcnf_dial_related(e: *mut NetCnfEnv) -> i32 {
    let root = do_alloc_mem_inner(e, core::mem::size_of::<NetCnfRoot>() as u32, 2)
        as *mut NetCnfRoot;
    if root.is_null() {
        return -2;
    }
    unsafe {
        (*e).root = root;
        (*root).version = 3;
        (*root).redial_count = -1;
        (*root).redial_interval = -1;
        (*root).dialing_type = -1;
    }
    let arg = unsafe { (*e).arg_fname };
    do_netcnf_read_related(e, arg, do_handle_net_cnf, core::ptr::null_mut())
}

#[inline(never)]
fn do_netcnf_ifc_related(e: *mut NetCnfEnv) -> i32 {
    let ifc = do_alloc_mem_inner(e, core::mem::size_of::<NetCnfInterface>() as u32, 2)
        as *mut NetCnfInterface;
    if ifc.is_null() {
        return -2;
    }
    unsafe { (*e).ifc = ifc };
    do_init_ifc_inner(ifc);
    let arg = unsafe { (*e).arg_fname };
    do_netcnf_read_related(e, arg, do_handle_attach_cnf, ifc as *mut c_void)
}

#[inline(never)]
fn do_dialauth_related(ncid: *mut NetCnfInterface, ncis: *mut NetCnfInterface) {
    if ncis.is_null() {
        return;
    }
    let src_base = ncis as *mut u8;
    let dst_base = ncid as *mut u8;
    for opt in OPT_ATTACH_CNF.iter() {
        if opt.key.is_null() {
            break;
        }
        match opt.typ as u8 {
            b'1' | b'b' | b'c' => unsafe {
                let v = *src_base.add(opt.offset as usize);
                if v != 0xFF {
                    *dst_base.add(opt.offset as usize) = v;
                }
            },
            b'4' | b'D' | b'L' | b'P' | b'T' => unsafe {
                let v = core::ptr::read_unaligned(src_base.add(opt.offset as usize) as *const u32);
                if v != 0xFFFF_FFFF {
                    core::ptr::write_unaligned(dst_base.add(opt.offset as usize) as *mut u32, v);
                }
            },
            b'A' => unsafe {
                if cstr_eq(opt.key, b"want.auth\0".as_ptr()) {
                    if (*ncis).want.f_auth != 0 {
                        (*ncid).want.f_auth = 1;
                        (*ncid).want.auth = (*ncis).want.auth;
                    }
                } else if (*ncis).allow.f_auth != 0 {
                    (*ncid).allow.f_auth = 1;
                    (*ncid).allow.auth = (*ncis).allow.auth;
                }
            },
            b'C' => unsafe {
                if cstr_eq(opt.key, b"want.accm\0".as_ptr()) {
                    if (*ncis).want.f_accm != 0 {
                        (*ncid).want.f_accm = 1;
                        (*ncid).want.accm = (*ncis).want.accm;
                    }
                } else if (*ncis).allow.f_accm != 0 {
                    (*ncid).allow.f_accm = 1;
                    (*ncid).allow.accm = (*ncis).allow.accm;
                }
            },
            b'M' => unsafe {
                if cstr_eq(opt.key, b"want.mru\0".as_ptr()) {
                    if (*ncis).want.f_mru != 0 {
                        (*ncid).want.f_mru = 1;
                        (*ncid).want.mru = (*ncis).want.mru;
                    }
                } else if (*ncis).allow.f_mru != 0 {
                    (*ncid).allow.f_mru = 1;
                    (*ncid).allow.mru = (*ncis).allow.mru;
                }
            },
            b'p' => unsafe {
                let v = core::ptr::read_unaligned(src_base.add(opt.offset as usize) as *const u32);
                if v != 0 {
                    core::ptr::write_unaligned(dst_base.add(opt.offset as usize) as *mut u32, v);
                }
            },
            _ => {}
        }
    }
    let mut i = 0usize;
    while i < 10 {
        if !unsafe { (*ncis).phone_numbers[i] }.is_null() {
            unsafe {
                (*ncid).phone_numbers[i] = (*ncis).phone_numbers[i];
            }
        }
        i += 1;
    }
}

#[inline(never)]
fn do_merge_conf_inner(e: *mut NetCnfEnv) -> i32 {
    let root = unsafe { (*e).root };
    if root.is_null() {
        return -1;
    }
    let mut pair = unsafe { (*root).pair_head };
    while !pair.is_null() {
        unsafe {
            if (*pair).ctl.is_null() {
                (*pair).ctl = do_alloc_mem_inner(e, core::mem::size_of::<NetCnfCtl>() as u32, 2)
                    as *mut NetCnfCtl;
                if (*pair).ctl.is_null() {
                    return -2;
                }
            }
            if (*(*pair).ctl).dial.is_null() {
                (*(*pair).ctl).dial =
                    do_alloc_mem_inner(e, core::mem::size_of::<NetCnfDial>() as u32, 2)
                        as *mut NetCnfDial;
                if (*(*pair).ctl).dial.is_null() {
                    return -2;
                }
            }
            if (*(*pair).ctl).ifc.is_null() {
                (*(*pair).ctl).ifc =
                    do_alloc_mem_inner(e, core::mem::size_of::<NetCnfInterface>() as u32, 2)
                        as *mut NetCnfInterface;
                if (*(*pair).ctl).ifc.is_null() {
                    return -2;
                }
            }
            do_init_ifc_inner((*(*pair).ctl).ifc);
            let cifc = (*(*pair).ctl).ifc;
            (*cifc).chat_additional = (*root).chat_additional;
            (*cifc).redial_count = (*root).redial_count;
            (*cifc).redial_interval = (*root).redial_interval;
            (*cifc).outside_number = (*root).outside_number;
            (*cifc).outside_delay = (*root).outside_delay;
            (*cifc).dialing_type = (*root).dialing_type;
            do_dialauth_related(cifc, (*pair).ifc);
            let saved_type = (*(*pair).dev).typ;
            (*(*pair).dev).typ = -1;
            do_dialauth_related(cifc, (*pair).dev);
            (*(*pair).dev).typ = saved_type;
        }
        pair = unsafe { (*pair).forw };
    }
    0
}

#[inline(never)]
fn do_load_conf_inner(e: *mut NetCnfEnv) -> i32 {
    match unsafe { (*e).req } {
        1 => {
            let mut ifcres = do_netcnf_dial_related(e);
            if ifcres != 0 {
                return ifcres;
            }
            if unsafe { (*e).root }.is_null() {
                return -14;
            }
            let mut pair = unsafe { (*(*e).root).pair_head };
            if pair.is_null() {
                return -14;
            }
            if do_colon_pos(unsafe { (*e).arg_fname }) {
                unsafe {
                    (*e).dir_name = (*e).arg_fname;
                }
            }
            let mut retres1: i32 = 0;
            while !pair.is_null() {
                if !unsafe { (*pair).attach_ifc }.is_null() {
                    unsafe {
                        (*e).arg_fname = (*pair).attach_ifc;
                    }
                    ifcres = do_netcnf_ifc_related(e);
                    if ifcres != 0 {
                        unsafe { printf(b"netcnf: load_attach ifc(%d)\n\0".as_ptr(), ifcres) };
                        unsafe {
                            (*pair).ifc = core::ptr::null_mut();
                        }
                        if ((ifcres.wrapping_add(15)) as u32) < 2 {
                            unsafe {
                                (*pair).dev = core::ptr::null_mut();
                            }
                            break;
                        }
                        retres1 = -21;
                    } else {
                        unsafe {
                            (*pair).ifc = (*e).ifc;
                        }
                    }
                } else {
                    unsafe {
                        (*pair).ifc = core::ptr::null_mut();
                    }
                }
                if !unsafe { (*pair).attach_dev }.is_null() {
                    unsafe {
                        (*e).arg_fname = (*pair).attach_dev;
                    }
                    ifcres = do_netcnf_ifc_related(e);
                    if ifcres != 0 {
                        unsafe { printf(b"netcnf: load_attach dev(%d)\n\0".as_ptr(), ifcres) };
                        unsafe {
                            (*pair).dev = core::ptr::null_mut();
                        }
                        if ((ifcres.wrapping_add(15)) as u32) < 2 {
                            break;
                        }
                        retres1 = -21;
                    } else {
                        unsafe {
                            (*pair).dev = (*e).ifc;
                        }
                    }
                } else {
                    unsafe {
                        (*pair).dev = core::ptr::null_mut();
                    }
                }
                pair = unsafe { (*pair).forw };
            }
            if retres1 == -21 {
                -21
            } else {
                ifcres
            }
        }
        2 => do_netcnf_ifc_related(e),
        _ => -1,
    }
}

#[inline(never)]
fn do_colon_pos(s: *const u8) -> bool {
    let mut i = 0usize;
    loop {
        let c = unsafe { *s.add(i) };
        if c == b':' {
            return true;
        }
        if c == 0 {
            return false;
        }
        i += 1;
    }
}

#[inline(never)]
fn do_load_dial_inner(e: *mut NetCnfEnv, pair: *mut NetCnfPair) -> i32 {
    if unsafe { (*pair).ctl }.is_null() {
        return -1;
    }
    let dial = do_alloc_mem_inner(e, core::mem::size_of::<NetCnfDial>() as u32, 2)
        as *mut NetCnfDial;
    unsafe {
        (*(*pair).ctl).dial = dial;
    }
    if dial.is_null() {
        -2
    } else {
        let arg = unsafe { (*e).arg_fname };
        do_netcnf_read_related(e, arg, do_handle_dial_cnf, dial as *mut c_void)
    }
}

// ---------- env sprintf (do_netcnf_vsprintf_buffer) ----------

/// One vararg for `do_netcnf_sprintf_buffer`.
enum FmtArg {
    /// `%s` C string (may be null).
    Str(*const u8),
    /// `%S` escaped string (may be null).
    EscStr(*const u8),
    /// `%d`/`%x`/`%X`/`%o`/`%p` integer.
    Int(i32),
    /// `%u` unsigned integer.
    UInt(u32),
    /// `%c` character.
    Chr(i32),
}

#[inline(never)]
fn env_putc(e: *mut NetCnfEnv, c: u8) -> i32 {
    let p = unsafe { (*e).mem_ptr as *mut u8 };
    if p >= unsafe { (*e).mem_last as *mut u8 } {
        return -2;
    }
    unsafe {
        *p = c;
        (*e).mem_ptr = p.add(1) as *mut c_void;
    }
    0
}

#[inline(never)]
fn do_netcnf_sprintf_buffer(e: *mut NetCnfEnv, fmt: *const u8, args: &[FmtArg]) -> i32 {
    let mut argi = 0usize;
    let mut f = fmt;
    while unsafe { *f } != 0 {
        if unsafe { *f } == b'%' {
            f = unsafe { f.add(1) };
            let mut left_justify = false;
            if unsafe { *f } == b'-' {
                f = unsafe { f.add(1) };
                left_justify = true;
            }
            let mut pad: u8 = b' ';
            if unsafe { *f } == b'0' {
                pad = b'0';
                f = unsafe { f.add(1) };
            }
            let mut width: i32 = 0;
            while unsafe { *f }.is_ascii_digit() {
                width = width.wrapping_mul(10).wrapping_add((unsafe { *f } - b'0') as i32);
                f = unsafe { f.add(1) };
            }
            if unsafe { *f } == b'l' {
                f = unsafe { f.add(1) };
            }
            let spec = unsafe { *f };
            match spec {
                b'c' => {
                    let v = match args.get(argi) {
                        Some(FmtArg::Chr(c)) => *c,
                        Some(FmtArg::Int(c)) => *c,
                        _ => 0,
                    };
                    argi += 1;
                    if env_putc(e, v as u8) != 0 {
                        return -2;
                    }
                    f = unsafe { f.add(1) };
                    continue;
                }
                b'p' | b'X' | b'x' | b'd' | b'u' | b'o' | b'S' | b's' => {}
                _ => {
                    if env_putc(e, spec) != 0 {
                        return -2;
                    }
                    f = unsafe { f.add(1) };
                    continue;
                }
            }
            // String or numeric conversion.
            let mut strptr: *const u8 = core::ptr::null();
            let mut digits_buf = [0u8; 40];
            let mut digits_start: usize = 0;
            let mut digits_len: usize = 0;
            let mut sign = false;
            let is_string = spec == b's' || spec == b'S';
            if is_string {
                strptr = match args.get(argi) {
                    Some(FmtArg::Str(s)) => *s,
                    Some(FmtArg::EscStr(s)) => *s,
                    _ => core::ptr::null(),
                };
                argi += 1;
            } else {
                let (value, radix, upper): (u32, u32, bool) = match spec {
                    b'p' => {
                        pad = b'0';
                        if width < 8 {
                            width = 8;
                        }
                        let v = match args.get(argi) {
                            Some(FmtArg::Int(v)) => *v as u32,
                            Some(FmtArg::UInt(v)) => *v,
                            _ => 0,
                        };
                        argi += 1;
                        (v, 16, false)
                    }
                    b'X' => {
                        let v = match args.get(argi) {
                            Some(FmtArg::Int(v)) => *v as u32,
                            Some(FmtArg::UInt(v)) => *v,
                            _ => 0,
                        };
                        argi += 1;
                        (v, 16, true)
                    }
                    b'x' => {
                        let v = match args.get(argi) {
                            Some(FmtArg::Int(v)) => *v as u32,
                            Some(FmtArg::UInt(v)) => *v,
                            _ => 0,
                        };
                        argi += 1;
                        (v, 16, false)
                    }
                    b'o' => {
                        let v = match args.get(argi) {
                            Some(FmtArg::Int(v)) => *v as u32,
                            Some(FmtArg::UInt(v)) => *v,
                            _ => 0,
                        };
                        argi += 1;
                        (v, 8, false)
                    }
                    b'u' => {
                        let v = match args.get(argi) {
                            Some(FmtArg::UInt(v)) => *v,
                            Some(FmtArg::Int(v)) => *v as u32,
                            _ => 0,
                        };
                        argi += 1;
                        (v, 10, false)
                    }
                    _ => {
                        // 'd'
                        let sv = match args.get(argi) {
                            Some(FmtArg::Int(v)) => *v,
                            _ => 0,
                        };
                        argi += 1;
                        if sv < 0 {
                            sign = true;
                        }
                        (sv.unsigned_abs(), 10, false)
                    }
                };
                let _ = upper;
                let mut v = value;
                let start = digits_buf.len();
                loop {
                    let d = (v % radix) as u8;
                    let ch = if d < 10 {
                        b'0' + d
                    } else if upper {
                        b'A' + d - 10
                    } else {
                        b'a' + d - 10
                    };
                    digits_start = if digits_start == 0 { start - 1 } else { digits_start - 1 };
                    digits_buf[digits_start] = ch;
                    v /= radix;
                    if v == 0 {
                        break;
                    }
                }
                digits_len = digits_buf.len() - digits_start;
                strptr = unsafe { digits_buf.as_ptr().add(digits_start) };
            }
            if !strptr.is_null() {
                let slen = if is_string {
                    cstr_len(strptr)
                } else {
                    digits_len
                };
                let mut calc = width + if sign { 1 } else { 0 } - slen as i32;
                if pad == b'0' && sign {
                    if env_putc(e, b'-') != 0 {
                        return -2;
                    }
                }
                if !left_justify {
                    while calc > 0 {
                        if env_putc(e, pad) != 0 {
                            return -2;
                        }
                        calc -= 1;
                    }
                }
                if pad != b'0' && sign {
                    if env_putc(e, b'-') != 0 {
                        return -2;
                    }
                }
                if spec != b'S' {
                    let mut i = 0usize;
                    while i < slen {
                        if env_putc(e, unsafe { *strptr.add(i) }) != 0 {
                            return -2;
                        }
                        i += 1;
                    }
                } else {
                    // %S escaping (SJIS-pair bug fixed; see header).
                    let mut i = 0usize;
                    while i < slen {
                        let c = unsafe { *strptr.add(i) };
                        let is_lead = (c.wrapping_sub(0x81) as u32) < 0x1F
                            || (c.wrapping_sub(0xE0) as u32) < 0x1D;
                        let second_ok = i + 1 < slen && {
                            let nb = unsafe { *strptr.add(i + 1) };
                            (nb.wrapping_sub(64) as u32) < 0xBD && nb != 127
                        };
                        if !(is_lead && second_ok) {
                            if c == b'"' || c == b'\\' {
                                if env_putc(e, b'\\') != 0 {
                                    return -2;
                                }
                                if env_putc(e, c) != 0 {
                                    return -2;
                                }
                            } else if (c.wrapping_sub(b' ')) < b'_' {
                                if env_putc(e, c) != 0 {
                                    return -2;
                                }
                            } else {
                                if env_putc(e, b'\\') != 0 {
                                    return -2;
                                }
                                if env_putc(e, b'x') != 0 {
                                    return -2;
                                }
                                let hex = b"0123456789abcdef";
                                if env_putc(e, hex[(c >> 4) as usize]) != 0 {
                                    return -2;
                                }
                                if env_putc(e, hex[(c & 0xF) as usize]) != 0 {
                                    return -2;
                                }
                            }
                        } else {
                            if env_putc(e, c) != 0 {
                                return -2;
                            }
                            if env_putc(e, unsafe { *strptr.add(i + 1) }) != 0 {
                                return -2;
                            }
                            i += 1;
                        }
                        i += 1;
                    }
                }
                if left_justify {
                    while calc > 0 {
                        if env_putc(e, b' ') != 0 {
                            return -2;
                        }
                        calc -= 1;
                    }
                }
            }
            f = unsafe { f.add(1) };
        } else {
            if env_putc(e, unsafe { *f }) != 0 {
                return -2;
            }
            f = unsafe { f.add(1) };
        }
    }
    0
}

// ---------- write side ----------

#[inline(never)]
fn do_netcnf_other_write(
    e: *mut NetCnfEnv,
    options: &'static [NetCnfOption],
    cnfdata: *mut u8,
) -> i32 {
    for opt in options.iter() {
        if opt.key.is_null() {
            break;
        }
        let offset = opt.offset as usize;
        let mut result: i32 = 0;
        let mut lbuf: *const u8 = unsafe { (*e).lbuf.as_ptr() };
        match opt.typ as u8 {
            b'1' => unsafe {
                if *cnfdata.add(offset) == 255 {
                    lbuf = core::ptr::null();
                } else {
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s %d\n\0".as_ptr(),
                        &[
                            FmtArg::Str(opt.key),
                            FmtArg::Int(*cnfdata.add(offset) as i32),
                        ],
                    );
                    lbuf = core::ptr::null();
                }
            },
            b'4' => unsafe {
                let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const i32);
                if v < 0 {
                    lbuf = core::ptr::null();
                } else {
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s %d\n\0".as_ptr(),
                        &[FmtArg::Str(opt.key), FmtArg::Int(v)],
                    );
                    lbuf = core::ptr::null();
                }
            },
            b'A' => unsafe {
                let want_auth = cstr_eq(opt.key, b"want.auth\0".as_ptr());
                let flag = if want_auth {
                    *cnfdata.add(171)
                } else {
                    *cnfdata.add(247)
                };
                if flag == 0 {
                    lbuf = core::ptr::null();
                } else {
                    let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const i32) as u32;
                    lbuf = match v {
                        0 => msg_any(),
                        1 => b"pap\0".as_ptr(),
                        2 => b"chap\0".as_ptr(),
                        3 => b"pap/chap\0".as_ptr(),
                        4 => b"chap/pap\0".as_ptr(),
                        _ => lbuf,
                    };
                    if v > 4 {
                        // fallthrough hex-of-lbuf path below
                        let lb = (*e).lbuf.as_mut_ptr();
                        let mut w = BufWriter { dst: lb, pos: 0, cap: 1024 };
                        w.push_byte(b'0');
                        w.push_byte(b'x');
                        let mut tmp = [0u8; 8];
                        let mut val = v;
                        let mut n = 0;
                        if val == 0 {
                            w.push_byte(b'0');
                        } else {
                            while val != 0 {
                                let d = (val & 0xF) as u8;
                                tmp[n] = if d < 10 { b'0' + d } else { b'a' + d - 10 };
                                n += 1;
                                val >>= 4;
                            }
                            while n > 0 {
                                n -= 1;
                                w.push_byte(tmp[n]);
                            }
                        }
                        w.finish();
                        lbuf = lb;
                    }
                }
            },
            b'C' => unsafe {
                let want_accm = cstr_eq(opt.key, b"want.accm\0".as_ptr());
                let flag = if want_accm {
                    *cnfdata.add(170)
                } else {
                    *cnfdata.add(246)
                };
                if flag == 0 {
                    lbuf = core::ptr::null();
                } else {
                    let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const u32);
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s 0x%08x\n\0".as_ptr(),
                        &[FmtArg::Str(opt.key), FmtArg::UInt(v)],
                    );
                    lbuf = core::ptr::null();
                }
            },
            b'D' => unsafe {
                let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const u32);
                lbuf = match v {
                    0xFFFF_FFFF => core::ptr::null(),
                    0 => b"tone\0".as_ptr(),
                    1 => b"pulse\0".as_ptr(),
                    2 => msg_any(),
                    _ => lbuf,
                };
                if v != 0xFFFF_FFFF && v > 2 {
                    let lb = (*e).lbuf.as_mut_ptr();
                    let mut w = BufWriter { dst: lb, pos: 0, cap: 1024 };
                    w.push_byte(b'0');
                    w.push_byte(b'x');
                    let mut tmp = [0u8; 8];
                    let mut val = v;
                    let mut n = 0;
                    while val != 0 {
                        let d = (val & 0xF) as u8;
                        tmp[n] = if d < 10 { b'0' + d } else { b'a' + d - 10 };
                        n += 1;
                        val >>= 4;
                    }
                    while n > 0 {
                        n -= 1;
                        w.push_byte(tmp[n]);
                    }
                    w.finish();
                    lbuf = lb;
                }
            },
            b'L' => unsafe {
                let mut offs = core::ptr::read_unaligned(cnfdata.add(offset) as *const u32);
                if offs == 0xFFFF_FFFF {
                    lbuf = core::ptr::null();
                } else {
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s\0".as_ptr(),
                        &[FmtArg::Str(opt.key)],
                    );
                    if result < 0 {
                        return result;
                    }
                    let mut i = 0u32;
                    while i < 32 {
                        let name: *const u8 = match (1u32 << i) & offs {
                            1 => b"phase\0".as_ptr(),
                            2 => b"cp\0".as_ptr(),
                            4 => b"auth\0".as_ptr(),
                            8 => b"chat\0".as_ptr(),
                            0x10 => b"private\0".as_ptr(),
                            0x20 => b"dll\0".as_ptr(),
                            0x40 => b"dump\0".as_ptr(),
                            0x10000 => b"timer\0".as_ptr(),
                            0x20000 => b"event\0".as_ptr(),
                            _ => core::ptr::null(),
                        };
                        if !name.is_null() {
                            offs &= !(1u32 << i);
                            result = do_netcnf_sprintf_buffer(
                                e,
                                b" %s\0".as_ptr(),
                                &[FmtArg::Str(name)],
                            );
                            if result < 0 {
                                return result;
                            }
                        }
                        i += 1;
                    }
                    if offs != 0 {
                        result = do_netcnf_sprintf_buffer(
                            e,
                            b" 0x%x\0".as_ptr(),
                            &[FmtArg::UInt(offs)],
                        );
                        if result < 0 {
                            return result;
                        }
                    }
                    result = do_netcnf_sprintf_buffer(e, b"\n\0".as_ptr(), &[]);
                    lbuf = core::ptr::null();
                }
            },
            b'M' => unsafe {
                let want_mru = cstr_eq(opt.key, b"want.mru\0".as_ptr());
                let flag = if want_mru {
                    *cnfdata.add(169)
                } else {
                    *cnfdata.add(245)
                };
                if flag == 0 {
                    lbuf = core::ptr::null();
                } else {
                    let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const u16);
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s %d\n\0".as_ptr(),
                        &[FmtArg::Str(opt.key), FmtArg::Int(v as i32)],
                    );
                    lbuf = core::ptr::null();
                }
            },
            b'P' => unsafe {
                let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const u32);
                lbuf = match v {
                    0xFFFF_FFFF => core::ptr::null(),
                    1 => b"auto\0".as_ptr(),
                    2 => b"10\0".as_ptr(),
                    3 => b"10_fd\0".as_ptr(),
                    4 => b"10_fd_pause\0".as_ptr(),
                    5 => b"tx\0".as_ptr(),
                    6 => b"tx_fd\0".as_ptr(),
                    7 => b"tx_fd_pause\0".as_ptr(),
                    _ => lbuf,
                };
                if v != 0xFFFF_FFFF && v > 7 {
                    let lb = (*e).lbuf.as_mut_ptr();
                    let mut w = BufWriter { dst: lb, pos: 0, cap: 1024 };
                    w.push_byte(b'0');
                    w.push_byte(b'x');
                    let mut tmp = [0u8; 8];
                    let mut val = v;
                    let mut n = 0;
                    while val != 0 {
                        let d = (val & 0xF) as u8;
                        tmp[n] = if d < 10 { b'0' + d } else { b'a' + d - 10 };
                        n += 1;
                        val >>= 4;
                    }
                    while n > 0 {
                        n -= 1;
                        w.push_byte(tmp[n]);
                    }
                    w.finish();
                    lbuf = lb;
                }
            },
            b'T' => unsafe {
                let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const u32);
                lbuf = match v {
                    0xFFFF_FFFF => core::ptr::null(),
                    0 => msg_any(),
                    1 => b"eth\0".as_ptr(),
                    2 => b"ppp\0".as_ptr(),
                    3 => b"nic\0".as_ptr(),
                    _ => lbuf,
                };
                if v != 0xFFFF_FFFF && v > 3 {
                    let lb = (*e).lbuf.as_mut_ptr();
                    let mut w = BufWriter { dst: lb, pos: 0, cap: 1024 };
                    w.push_byte(b'0');
                    w.push_byte(b'x');
                    let mut tmp = [0u8; 8];
                    let mut val = v;
                    let mut n = 0;
                    while val != 0 {
                        let d = (val & 0xF) as u8;
                        tmp[n] = if d < 10 { b'0' + d } else { b'a' + d - 10 };
                        n += 1;
                        val >>= 4;
                    }
                    while n > 0 {
                        n -= 1;
                        w.push_byte(tmp[n]);
                    }
                    w.finish();
                    lbuf = lb;
                }
            },
            b'b' => unsafe {
                if *cnfdata.add(offset) == 255 {
                    lbuf = core::ptr::null();
                } else {
                    let byte = *cnfdata.add(offset);
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s%s\n\0".as_ptr(),
                        &[
                            FmtArg::Str(if byte != 0 {
                                b"\0".as_ptr()
                            } else {
                                b"-\0".as_ptr()
                            }),
                            FmtArg::Str(opt.key),
                        ],
                    );
                    lbuf = core::ptr::null();
                }
            },
            b'c' => unsafe {
                let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const i32) as u32;
                lbuf = match v {
                    0xFFFF_FFFF => core::ptr::null(),
                    0 => b"no\0".as_ptr(),
                    5 => b"md5\0".as_ptr(),
                    128 => b"ms-v1\0".as_ptr(),
                    129 => b"ms-v2\0".as_ptr(),
                    _ => lbuf,
                };
                if v != 0xFFFF_FFFF && v != 0 && v != 5 && v != 128 && v != 129 {
                    let lb = (*e).lbuf.as_mut_ptr();
                    let mut w = BufWriter { dst: lb, pos: 0, cap: 1024 };
                    w.push_byte(b'0');
                    w.push_byte(b'x');
                    let mut tmp = [0u8; 8];
                    let mut val = v;
                    let mut n = 0;
                    while val != 0 {
                        let d = (val & 0xF) as u8;
                        tmp[n] = if d < 10 { b'0' + d } else { b'a' + d - 10 };
                        n += 1;
                        val >>= 4;
                    }
                    while n > 0 {
                        n -= 1;
                        w.push_byte(tmp[n]);
                    }
                    w.finish();
                    lbuf = lb;
                }
            },
            b'p' => unsafe {
                let v = core::ptr::read_unaligned(cnfdata.add(offset) as *const u32);
                if v == 0 {
                    lbuf = core::ptr::null();
                } else {
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b"%s \"%S\"\n\0".as_ptr(),
                        &[
                            FmtArg::Str(opt.key),
                            FmtArg::EscStr(*(cnfdata.add(offset) as *const *const u8)),
                        ],
                    );
                    lbuf = core::ptr::null();
                }
            },
            _ => {
                return unsafe {
                    printf(
                        b"netcnf: internal save error (%d, type=%c)\n\0".as_ptr(),
                        302,
                        opt.typ,
                    )
                };
            }
        }
        if !lbuf.is_null() {
            result = do_netcnf_sprintf_buffer(
                e,
                b"%s %s\n\0".as_ptr(),
                &[FmtArg::Str(opt.key), FmtArg::Str(lbuf)],
            );
        }
        if result < 0 {
            return result;
        }
    }
    0
}

#[inline(never)]
fn do_netcnf_net_write(e: *mut NetCnfEnv, ifc: *mut NetCnfInterface) -> i32 {
    let mut cmd = unsafe { (*ifc).cmd_head };
    while !cmd.is_null() {
        let mut nameserverflag: i32 = -1;
        match unsafe { (*cmd).code } {
            1 => nameserverflag = 1,
            2 => nameserverflag = 0,
            3 => unsafe {
                let route = cmd as *const RouteRec;
                let mut result = do_netcnf_sprintf_buffer(
                    e,
                    b"route add -%s".as_ptr(),
                    &[FmtArg::Str(if (*route).re.flags & 2 != 0 {
                        b"host\0".as_ptr()
                    } else {
                        b"net\0".as_ptr()
                    })],
                );
                if result < 0 {
                    return result;
                }
                let lbuf = (*e).lbuf.as_mut_ptr();
                if sceNetCnfAddress2String(lbuf, 1024, &(*route).re.dstaddr) != 0 {
                    return -1;
                }
                result = do_netcnf_sprintf_buffer(
                    e,
                    b" %s".as_ptr(),
                    &[FmtArg::Str(lbuf)],
                );
                if result < 0 {
                    return result;
                }
                if (*route).re.flags & 4 != 0 {
                    if sceNetCnfAddress2String(lbuf, 1024, &(*route).re.gateway) != 0 {
                        return -1;
                    }
                    result = do_netcnf_sprintf_buffer(
                        e,
                        b" gw %s".as_ptr(),
                        &[FmtArg::Str(lbuf)],
                    );
                    if result < 0 {
                        return result;
                    }
                }
                if sceNetCnfAddress2String(lbuf, 1024, &(*route).re.genmask) != 0 {
                    return -1;
                }
                result = do_netcnf_sprintf_buffer(
                    e,
                    b" netmask %s".as_ptr(),
                    &[FmtArg::Str(lbuf)],
                );
                if result < 0 {
                    return result;
                }
                result = do_netcnf_sprintf_buffer(e, b"\n\0".as_ptr(), &[]);
                if result < 0 {
                    return result;
                }
            },
            4 => unsafe {
                let route = cmd as *const RouteRec;
                let lbuf = (*e).lbuf.as_mut_ptr();
                if sceNetCnfAddress2String(lbuf, 1024, &(*route).re.dstaddr) != 0 {
                    return -1;
                }
                let result = do_netcnf_sprintf_buffer(
                    e,
                    b"route del %s\n\0".as_ptr(),
                    &[FmtArg::Str(lbuf)],
                );
                if result < 0 {
                    return result;
                }
            },
            _ => return -1,
        }
        if nameserverflag != -1 {
            unsafe {
                let ns = cmd as *const NameserverRec;
                let lbuf = (*e).lbuf.as_mut_ptr();
                if sceNetCnfAddress2String(lbuf, 1024, &(*ns).address) != 0 {
                    return -1;
                }
                let result = do_netcnf_sprintf_buffer(
                    e,
                    b"nameserver %s %s\n\0".as_ptr(),
                    &[
                        FmtArg::Str(if nameserverflag != 0 {
                            b"add\0".as_ptr()
                        } else {
                            b"del\0".as_ptr()
                        }),
                        FmtArg::Str(lbuf),
                    ],
                );
                if result < 0 {
                    return result;
                }
            }
        }
        cmd = unsafe { (*cmd).forw };
    }
    0
}

#[inline(never)]
fn do_netcnf_phone_write(e: *mut NetCnfEnv, ifc: *mut NetCnfInterface) -> i32 {
    let mut i = 0usize;
    while i < 10 {
        let num = unsafe { (*ifc).phone_numbers[i] };
        if !num.is_null() {
            let result = do_netcnf_sprintf_buffer(
                e,
                msg_phone_fmt(),
                &[FmtArg::Int(i as i32), FmtArg::EscStr(num)],
            );
            if result < 0 {
                return result;
            }
        }
        i += 1;
    }
    0
}

#[inline(never)]
fn do_netcnf_unknown_write(e: *mut NetCnfEnv, unknown_list: *mut NetCnfUnknownList) -> i32 {
    let mut head = unsafe { (*unknown_list).head };
    while !head.is_null() {
        let text = unsafe { (head as *mut u8).add(core::mem::size_of::<NetCnfUnknown>()) };
        let result = do_netcnf_sprintf_buffer(
            e,
            b"%s\n\0".as_ptr(),
            &[FmtArg::Str(text)],
        );
        if result < 0 {
            return result;
        }
        head = unsafe { (*head).forw };
    }
    0
}

#[inline(never)]
fn do_write_netcnf(e: *mut NetCnfEnv, path_in: *const u8, is_attach_cnf: i32) -> i32 {
    let memsize = unsafe {
        ((*e).mem_ptr as *mut u8).offset_from((*e).mem_base as *mut u8)
    } as i32;
    if unsafe { (*e).f_verbose } != 0 {
        unsafe {
            printf(
                b"netcnf: dir=%s path=%s\n\0".as_ptr(),
                if (*e).dir_name.is_null() {
                    b"NULL\0".as_ptr()
                } else {
                    (*e).dir_name
                },
                if path_in.is_null() {
                    b"NULL\0".as_ptr()
                } else {
                    path_in
                },
            )
        };
    }
    let fullpath = do_handle_netcnf_prerw(e, path_in);
    if fullpath.is_null() {
        return -1;
    }
    if unsafe { (*e).f_verbose } != 0 {
        unsafe {
            printf(b"netcnf: writing \"%s\" as ".as_ptr(), fullpath);
            printf(
                if is_attach_cnf != 0 {
                    b"ATTACH_CNF".as_ptr()
                } else {
                    b"NET_CNF".as_ptr()
                },
            );
            printf(b"\n\0".as_ptr());
        }
    }
    if is_attach_cnf == 0 || unsafe { (*e).f_no_decode } != 0 {
        let fd = do_open_netcnf(fullpath, 1538, 511);
        if fd < 0 {
            unsafe { (*e).file_err += 1 };
            return if fd == -EIO { -18 } else { -3 };
        }
        let writeres =
            do_write_netcnf_no_encode(fd, unsafe { (*e).mem_base as *const u8 }, memsize);
        if memsize != writeres {
            unsafe { (*e).file_err += 1 };
            do_close_netcnf(fd);
            return if writeres == -EIO { -18 } else { -5 };
        }
        do_close_netcnf(fd);
    } else if do_write_netcnf_encode(fullpath, unsafe { (*e).mem_base as *const u8 }, memsize) < 0 {
        unsafe { (*e).file_err += 1 };
        return -1;
    }
    0
}

#[inline(never)]
fn do_export_netcnf_inner(
    e: *mut NetCnfEnv,
    arg_fname: *const u8,
    ifc: *mut NetCnfInterface,
) -> i32 {
    let memalign = unsafe {
        (((*e).mem_base as usize).wrapping_add(3)) & !3usize
    } as *mut c_void;
    unsafe {
        (*e).mem_base = memalign;
        (*e).mem_ptr = memalign;
    }
    let mut result = do_netcnf_sprintf_buffer(
        e,
        b"%s\n\n\0".as_ptr(),
        &[FmtArg::Str(msg_sony_magic())],
    );
    if result < 0 {
        return result;
    }
    if !ifc.is_null() {
        result = do_netcnf_other_write(e, OPT_ATTACH_CNF, ifc as *mut u8);
        if result < 0 {
            return result;
        }
        result = do_netcnf_phone_write(e, ifc);
        if result < 0 {
            return result;
        }
        result = do_netcnf_net_write(e, ifc);
        if result < 0 {
            return result;
        }
        result = do_netcnf_unknown_write(
            e,
            unsafe { core::ptr::addr_of_mut!((*ifc).unknown_list) },
        );
        if result < 0 {
            return result;
        }
        return do_write_netcnf(e, arg_fname, 1);
    }
    let mut pair = unsafe { (*(*e).root).pair_head };
    while !pair.is_null() {
        result = do_netcnf_sprintf_buffer(
            e,
            b"interface \"%S\" \"%S\" \"%S\"\n\0".as_ptr(),
            &[
                FmtArg::EscStr(unsafe { (*pair).display_name }),
                FmtArg::EscStr(unsafe { (*pair).attach_ifc }),
                FmtArg::EscStr(unsafe { (*pair).attach_dev }),
            ],
        );
        if result < 0 {
            return result;
        }
        pair = unsafe { (*pair).forw };
    }
    result = do_netcnf_other_write(e, OPT_NET_CNF, unsafe { (*e).root } as *mut u8);
    if result < 0 {
        return result;
    }
    result = do_netcnf_unknown_write(
        e,
        unsafe { core::ptr::addr_of_mut!((*(*e).root).unknown_list) },
    );
    if result < 0 {
        return result;
    }
    do_write_netcnf(e, arg_fname, 0)
}

#[inline(never)]
fn do_export_netcnf(e: *mut NetCnfEnv) -> i32 {
    let req = unsafe { (*e).req };
    if req != 1 && req != 2 {
        return -1;
    }
    let ifc = if req == 1 {
        core::ptr::null_mut()
    } else {
        unsafe { (*e).ifc }
    };
    let arg = unsafe { (*e).arg_fname };
    if do_export_netcnf_inner(e, arg, ifc) != 0 {
        -1
    } else {
        0
    }
}

// ---------- address + chat converters ----------

#[inline(never)]
fn addr_element(dst: *mut u8, mut srcbyte: i32) -> *mut u8 {
    let mut p = dst;
    let mut tmp = [0u8; 16];
    let mut n = 0usize;
    if srcbyte < 0 {
        unsafe {
            *p = b'-';
            p = p.add(1);
        }
        srcbyte = -srcbyte;
    }
    while srcbyte > 0 {
        tmp[n] = b'0' + (srcbyte % 10) as u8;
        n += 1;
        srcbyte /= 10;
    }
    while n > 0 {
        n -= 1;
        unsafe {
            *p = tmp[n];
            p = p.add(1);
        }
    }
    p
}

#[inline(never)]
fn do_address_to_string_inner(dst: *mut u8, srcint: u32) {
    unsafe {
        let mut elm = addr_element(dst, ((srcint >> 24) & 0xFF) as i32);
        *elm = b'.';
        elm = addr_element(elm.add(1), ((srcint >> 16) & 0xFF) as i32);
        *elm = b'.';
        elm = addr_element(elm.add(1), ((srcint >> 8) & 0xFF) as i32);
        *elm = b'.';
        elm = addr_element(elm.add(1), (srcint & 0xFF) as i32);
        *elm = 0;
    }
}

#[inline(never)]
fn do_name_2_address_inner(dst: *mut u32, buf_in: *const u8) -> i32 {
    let mut buf = buf_in;
    let mut tmpstk = [0u32; 4];
    let mut i: u32 = 0;
    let mut prefixchkn = 0i32;
    while prefixchkn < 4 {
        let mut base: u32 = 10;
        if unsafe { *buf } == b'0' {
            base = 8;
            buf = unsafe { buf.add(1) };
            let c = unsafe { *buf };
            if c == b'x' || c == b'X' {
                buf = unsafe { buf.add(1) };
                base = 16;
            }
        }
        i = 0;
        while unsafe { *buf }.is_ascii_hexdigit() {
            let bc = unsafe { *buf };
            let mut offsbase1: i32 = (bc - b'0') as i32;
            if !bc.is_ascii_digit() {
                offsbase1 = (bc - b'7') as i32;
                if !bc.is_ascii_uppercase() {
                    offsbase1 = (bc - b'W') as i32;
                }
            }
            if offsbase1 >= base as i32 {
                break;
            }
            i = i.wrapping_mul(base).wrapping_add(offsbase1 as u32);
            buf = unsafe { buf.add(1) };
        }
        if prefixchkn > 0 && tmpstk[(prefixchkn - 1) as usize] >= 0x100 {
            return 0;
        }
        tmpstk[prefixchkn as usize] = i;
        if unsafe { *buf } != b'.' {
            break;
        }
        buf = unsafe { buf.add(1) };
        prefixchkn += 1;
    }
    let lastc = unsafe { *buf };
    if lastc != 0 && lastc != b' ' {
        return 0;
    }
    match prefixchkn {
        0 => {}
        1 => {
            if (i >> 24) != 0 {
                return 0;
            }
            i |= tmpstk[0] << 24;
        }
        2 => {
            if (i >> 16) != 0 {
                return 0;
            }
            i |= (tmpstk[0] << 24) | (tmpstk[1] << 16);
        }
        3 => {
            if (i >> 8) != 0 {
                return 0;
            }
            i |= (tmpstk[0] << 24) | (tmpstk[1] << 16) | (tmpstk[2] << 8);
        }
        _ => return 0,
    }
    unsafe { *dst = i };
    1
}

#[inline(never)]
fn do_conv_a2s_inner(sp_in: *const u8, dp: *mut u8, len: i32) -> i32 {
    let mut len_minus_three = len - 3;
    let mut curindx1 = 0i32;
    if len_minus_three <= 0 {
        return -19;
    }
    let mut sp = sp_in;
    unsafe {
        *dp = b'"';
        *dp.add(1) = b'"';
        *dp.add(2) = b' ';
    }
    let mut dpp = unsafe { dp.add(3) };
    loop {
        while unsafe { *sp } == b' ' || unsafe { *sp } == b'\t' {
            sp = unsafe { sp.add(1) };
        }
        if unsafe { *sp } == 0 {
            break;
        }
        let c0 = unsafe { *sp };
        let c1 = unsafe { *sp.add(1) };
        if !((c0 == b'A' || c0 == b'a') && (c1 == b'T' || c1 == b't')) {
            return 0;
        }
        while unsafe { *sp } != 0 && unsafe { *sp } != b' ' && unsafe { *sp } != b'\t' {
            len_minus_three -= 1;
            if len_minus_three <= 0 {
                return -19;
            }
            let c = unsafe { *sp };
            if c == b'-' || c == b'\\' || c == b'"' || c == b'^' {
                len_minus_three -= 1;
                if len_minus_three <= 0 {
                    return -19;
                }
                unsafe {
                    *dpp = b'\\';
                    dpp = dpp.add(1);
                }
            }
            unsafe {
                *dpp = c;
                dpp = dpp.add(1);
            }
            sp = unsafe { sp.add(1) };
        }
        len_minus_three -= 4;
        if len_minus_three <= 0 {
            return -19;
        }
        unsafe {
            *dpp = b' ';
            *dpp.add(1) = b'O';
            *dpp.add(2) = b'K';
            *dpp.add(3) = b' ';
            dpp = dpp.add(4);
        }
        curindx1 += 1;
    }
    if curindx1 <= 0 {
        return 0;
    }
    if len_minus_three - 2 <= 0 {
        return -19;
    }
    unsafe {
        *dpp = b'\\';
        *dpp.add(1) = b'c';
        *dpp.add(2) = 0;
    }
    1
}

#[inline(never)]
fn do_conv_s2a_inner(sp_in: *const u8, dp_in: *mut u8, len_in: i32) -> i32 {
    let mut len = len_in;
    let mut curindx1 = 0i32;
    let mut sp = sp_in;
    while unsafe { *sp } == b' ' || unsafe { *sp } == b'\t' {
        sp = unsafe { sp.add(1) };
    }
    if unsafe { *sp } != b'"'
        || unsafe { *sp.add(1) } != b'"'
        || !(unsafe { *sp.add(2) } == b' ' || unsafe { *sp.add(2) } == b'\t')
    {
        return 0;
    }
    let mut sp1 = unsafe { sp.add(3) };
    let mut dp = dp_in;
    loop {
        while unsafe { *sp1 } == b' ' || unsafe { *sp1 } == b'\t' {
            sp1 = unsafe { sp1.add(1) };
        }
        let sp2 = sp1;
        let c = unsafe { *sp2 };
        if c == 0 || c == b'\\' {
            if !(c == b'\\' && unsafe { *sp2.add(1) } == b'c') {
                return 0;
            }
            let mut sp4 = unsafe { sp2.add(2) };
            while unsafe { *sp4 } == b' ' || unsafe { *sp4 } == b'\t' {
                sp4 = unsafe { sp4.add(1) };
            }
            if unsafe { *sp4 } != 0 {
                return -19;
            }
            if curindx1 <= 0 {
                return 0;
            }
            if len - 1 < 0 {
                return -19;
            }
            unsafe { *dp = 0 };
            return 1;
        }
        let c1 = unsafe { *sp2.add(1) };
        if !((c == b'A' || c == b'a') && (c1 == b'T' || c1 == b't')) {
            return 0;
        }
        if curindx1 > 0 {
            len -= 1;
            if len <= 0 {
                return -19;
            }
            unsafe {
                *dp = b' ';
                dp = dp.add(1);
            }
        }
        let mut p = unsafe { sp2.add(1) };
        if unsafe { *p.sub(1) } != b' ' {
            p = unsafe { p.sub(1) };
            while unsafe { *p } != b'\t' {
                len -= 1;
                if len <= 0 {
                    return -19;
                }
                let pc = unsafe { *p };
                if pc == b'\\' {
                    let n = unsafe { *p.add(1) };
                    if !(n == b'-' || n == b'\\' || n == b'"' || n == b'^') {
                        return 0;
                    }
                    p = unsafe { p.add(1) };
                }
                unsafe {
                    *dp = *p;
                    dp = dp.add(1);
                }
                p = unsafe { p.add(1) };
                let nc = unsafe { *p };
                if nc == 0 || nc == b' ' {
                    break;
                }
            }
        }
        let mut sp2b = p;
        while unsafe { *sp2b } == b' ' || unsafe { *sp2b } == b'\t' {
            sp2b = unsafe { sp2b.add(1) };
        }
        if unsafe { *sp2b } != b'O'
            || unsafe { *sp2b.add(1) } != b'K'
            || !(unsafe { *sp2b.add(2) } == b' ' || unsafe { *sp2b.add(2) } == b'\t')
        {
            return 0;
        }
        sp1 = unsafe { sp2b.add(3) };
        curindx1 += 1;
    }
}

#[inline(never)]
fn do_check_aolnet(auth_name: *const u8) -> i32 {
    if !cstr_starts(auth_name, b"aolnet/") {
        return 0;
    }
    let mut periodpos = auth_name;
    let mut i = 0i32;
    while !periodpos.is_null() {
        let mut found: *const u8 = core::ptr::null();
        let mut k = 0usize;
        loop {
            let c = unsafe { *periodpos.add(k) };
            if c == 0 {
                break;
            }
            if c == b'.' {
                found = unsafe { periodpos.add(k) };
                break;
            }
            k += 1;
        }
        periodpos = found;
        if !periodpos.is_null() {
            periodpos = unsafe { periodpos.add(1) };
        }
        i += 1;
        if periodpos.is_null() {
            break;
        }
    }
    if i != 5 {
        0
    } else {
        -20
    }
}

#[inline(never)]
fn do_check_authnet(argst: *mut u8, arged: *mut u8) -> i32 {
    let mut i = arged;
    while i > argst {
        let prev = unsafe { *i.sub(1) };
        if prev >= b'!' {
            break;
        }
        i = unsafe { i.sub(1) };
    }
    unsafe { *i = 0 };
    let mut j = argst;
    while unsafe { *j } != 0 && unsafe { *j }.is_ascii_whitespace() {
        j = unsafe { j.add(1) };
    }
    if cstr_starts(j, b"auth_name") {
        while unsafe { *j } != 0 && !unsafe { *j }.is_ascii_whitespace() {
            j = unsafe { j.add(1) };
        }
        while unsafe { *j } != 0 && unsafe { *j }.is_ascii_whitespace() {
            j = unsafe { j.add(1) };
        }
        if unsafe { *j } == b'"' {
            j = unsafe { j.add(1) };
        }
        let result = do_check_aolnet(j);
        if result < 0 {
            return result;
        }
    }
    0
}

#[inline(never)]
fn do_read_check_netcnf(
    netcnf_path: *const u8,
    typ: i32,
    no_check_magic: i32,
    no_decode: i32,
) -> i32 {
    match typ {
        0 | 2 => return 0,
        1 => {}
        _ => return -10,
    }
    let heap_slot = unsafe { core::ptr::addr_of_mut!((*g()).read_check_netcnf_heapptr) };
    let mut read_res2 = if no_decode != 0 {
        do_read_netcnf_no_decode(netcnf_path, heap_slot)
    } else {
        do_read_netcnf_decode(netcnf_path, heap_slot)
    };
    if read_res2 < 0 {
        return read_res2;
    }
    let heap = unsafe { *heap_slot };
    let heapmem = do_alloc_heapmem(1024);
    let mut errretres = 0i32;
    if heapmem.is_null() {
        do_free_heapmem(heap);
        return -2;
    }
    let mut cur = heap;
    let mut out = heapmem;
    if no_check_magic != 0
        && (read_res2 < 36
            || !cstr_ncmp(heap, msg_sony_magic(), 36))
    {
        unsafe {
            printf(msg_decoding_error());
            let mut i = 0;
            while i < read_res2 && i < 36 {
                let c = *cur.add(i as usize);
                printf(
                    msg_percent_c(),
                    if (c as u32).wrapping_sub(32) >= 0x5F {
                        b'?' as i32
                    } else {
                        c as i32
                    },
                );
                i += 1;
            }
            printf(b"\")\n\0".as_ptr());
        }
        errretres = -15;
    }
    if errretres == 0 && read_res2 > 0 {
        read_res2 -= 1;
        while read_res2 > 0 {
            let c = unsafe { *cur };
            if c == b'\n' {
                if out > heapmem && unsafe { *out.sub(1) } == b'\\' {
                    out = unsafe { out.sub(1) };
                } else {
                    unsafe { *out = 0 };
                    errretres = do_check_authnet(heapmem, out);
                    out = heapmem;
                    if errretres < 0 {
                        break;
                    }
                }
            } else if out < unsafe { heapmem.add(1023) } && c != b'\r' {
                unsafe {
                    *out = c;
                    out = out.add(1);
                }
            }
            cur = unsafe { cur.add(1) };
            read_res2 -= 1;
        }
    }
    if errretres == 0 && out > heapmem {
        errretres = do_check_authnet(heapmem, out);
    }
    do_free_heapmem(heap);
    do_free_heapmem(heapmem);
    errretres
}

#[inline(never)]
fn do_check_provider_inner(e: *mut NetCnfEnv, typ: i32) -> i32 {
    match typ {
        0 | 2 => 0,
        1 => {
            if e.is_null() || unsafe { (*e).ifc }.is_null() {
                return -14;
            }
            let auth_name = unsafe { (*(*e).ifc).auth_name };
            if !auth_name.is_null() {
                let result = do_check_aolnet(auth_name);
                if result < 0 {
                    return result;
                }
            }
            0
        }
        _ => -10,
    }
}

#[inline(never)]
fn do_handle_netcnf_dirname(
    fpath: *const u8,
    entry_buffer: *const u8,
    netcnf_file_path: *mut u8,
) -> *const u8 {
    if entry_buffer.is_null() || unsafe { *entry_buffer } == 0 {
        return core::ptr::null();
    }
    let mut i = 0usize;
    loop {
        let c = unsafe { *entry_buffer.add(i) };
        if c == b':' {
            return entry_buffer;
        }
        if c == 0 {
            break;
        }
        i += 1;
    }
    if fpath.is_null() || unsafe { *fpath } == 0 {
        return entry_buffer;
    }
    let flen = cstr_len(fpath) as i64;
    let mut m1 = flen - 2;
    let is_sep = |idx: i64| -> bool {
        if idx < 0 {
            return false;
        }
        let c = unsafe { *fpath.add(idx as usize) };
        c == b':' || c == b'/' || c == b'\\'
    };
    let entry_first = unsafe { *entry_buffer };
    if 0 < m1 || entry_first == b'/' || entry_first == b'\\' {
        while 0 < m1 && !is_sep(m1) {
            // upstream stops at ':' only in this branch
            if unsafe { *fpath.add(m1 as usize) } == b':' {
                break;
            }
            m1 -= 1;
        }
        if (0 <= m1 && is_sep(m1)) && m1 >= 0 {
            m1 += 1;
        }
    } else if 0 <= m1 && !is_sep(m1) {
        while 0 < m1 && !is_sep(m1) {
            m1 -= 1;
        }
        if is_sep(m1) {
            m1 += 1;
        }
    }
    let mut out = netcnf_file_path;
    let mut k = 0i64;
    while k < m1 {
        unsafe {
            *out = *fpath.add(k as usize);
            out = out.add(1);
        }
        k += 1;
    }
    let mut j = 0usize;
    loop {
        let c = unsafe { *entry_buffer.add(j) };
        if c == 0 {
            break;
        }
        unsafe {
            *out = c;
            out = out.add(1);
        }
        j += 1;
    }
    unsafe { *out = 0 };
    netcnf_file_path
}

// ---------- public exports ----------

#[no_mangle]
pub extern "C" fn sceNetCnfGetCount(fname: *const u8, typ: i32) -> i32 {
    sem_lock();
    let r = do_get_count_list_inner(fname, typ, core::ptr::null_mut());
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfGetList(
    fname: *const u8,
    typ: i32,
    p: *mut NetCnfList,
) -> i32 {
    sem_lock();
    let r = do_get_count_list_inner(fname, typ, p);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfLoadEntry(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    e: *mut NetCnfEnv,
) -> i32 {
    sem_lock();
    let r = do_load_entry_inner(fname, typ, usr_name, e);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfAddEntry(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    e: *mut NetCnfEnv,
) -> i32 {
    sem_lock();
    let (icon, iconsys, ncc) = unsafe {
        (
            (*g()).icon_value.as_ptr(),
            (*g()).iconsys_value.as_ptr(),
            (*g()).no_check_capacity,
        )
    };
    let r = do_add_entry_inner(fname, typ, usr_name, e, icon, iconsys, ncc);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfEditEntry(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    new_usr_name: *const u8,
    e: *mut NetCnfEnv,
) -> i32 {
    sem_lock();
    let (icon, iconsys, ncc) = unsafe {
        (
            (*g()).icon_value.as_ptr(),
            (*g()).iconsys_value.as_ptr(),
            (*g()).no_check_capacity,
        )
    };
    let r = do_edit_entry_inner(fname, typ, usr_name, new_usr_name, e, icon, iconsys, ncc);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfDeleteEntry(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
) -> i32 {
    sem_lock();
    let (icon, iconsys, ncc) = unsafe {
        (
            (*g()).icon_value.as_ptr(),
            (*g()).iconsys_value.as_ptr(),
            (*g()).no_check_capacity,
        )
    };
    let r = do_delete_entry_inner(fname, typ, usr_name, icon, iconsys, ncc);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfSetLatestEntry(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
) -> i32 {
    sem_lock();
    let r = do_set_latest_entry_inner(fname, typ, usr_name);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfAllocMem(e: *mut NetCnfEnv, size: i32, align: i32) -> *mut c_void {
    do_alloc_mem_inner(e, size as u32, align) as *mut c_void
}

#[no_mangle]
pub extern "C" fn sceNetCnfInitIFC(ifc: *mut NetCnfInterface) -> i32 {
    if !ifc.is_null() {
        unsafe {
            core::ptr::write_bytes(ifc as *mut u8, 0, core::mem::size_of::<NetCnfInterface>());
        }
        do_init_ifc_inner(ifc);
    }
    0
}

#[no_mangle]
pub extern "C" fn sceNetCnfLoadConf(e: *mut NetCnfEnv) -> i32 {
    do_load_conf_inner(e)
}

#[no_mangle]
pub extern "C" fn sceNetCnfLoadDial(e: *mut NetCnfEnv, pair: *mut NetCnfPair) -> i32 {
    do_load_dial_inner(e, pair)
}

#[no_mangle]
pub extern "C" fn sceNetCnfMergeConf(e: *mut NetCnfEnv) -> i32 {
    do_merge_conf_inner(e)
}

#[no_mangle]
pub extern "C" fn sceNetCnfName2Address(paddr: *mut NetCnfAddress, buf: *const u8) -> i32 {
    let mut tmp: u32 = 0;
    if !buf.is_null() && do_name_2_address_inner(&mut tmp, buf) == 0 {
        return -1;
    }
    if paddr.is_null() {
        return -1;
    }
    unsafe {
        core::ptr::write_bytes(paddr as *mut u8, 0, core::mem::size_of::<NetCnfAddress>());
        core::ptr::copy_nonoverlapping(&tmp as *const u32 as *const u8, (*paddr).data.as_mut_ptr(), 4);
    }
    0
}

#[no_mangle]
pub extern "C" fn sceNetCnfAddress2String(
    buf: *mut u8,
    len: i32,
    paddr: *const NetCnfAddress,
) -> i32 {
    if unsafe { (*paddr).reserved } != 0 {
        return -1;
    }
    let srcintx = unsafe {
        core::ptr::read_unaligned((*paddr).data.as_ptr() as *const u32)
    };
    let mut buf_tmp = [0u8; 24];
    do_address_to_string_inner(buf_tmp.as_mut_ptr(), srcintx);
    let buflen = (cstr_len(buf_tmp.as_ptr()) + 1) as u32;
    if (len as u32) < buflen {
        return -1;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(buf_tmp.as_ptr(), buf, buflen as usize);
    }
    0
}

#[no_mangle]
pub extern "C" fn sceNetCnfDeleteAll(dev: *const u8) -> i32 {
    sem_lock();
    let r = do_delete_all_inner(dev);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfCheckCapacity(fname: *const u8) -> i32 {
    sem_lock();
    let r = do_check_capacity_inner(fname);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfConvA2S(sp_: *mut u8, dp_: *mut u8, len: i32) -> i32 {
    let retres = do_conv_a2s_inner(sp_, dp_, len);
    if retres != 0 {
        return retres;
    }
    if len < (cstr_len(sp_) + 1) as i32 {
        return -19;
    }
    cstr_copy(dp_, sp_);
    0
}

#[no_mangle]
pub extern "C" fn sceNetCnfConvS2A(sp_: *mut u8, dp_: *mut u8, len: i32) -> i32 {
    let retres = do_conv_s2a_inner(sp_, dp_, len);
    if retres != 0 {
        return retres;
    }
    if len < (cstr_len(sp_) + 1) as i32 {
        return -19;
    }
    cstr_copy(dp_, sp_);
    0
}

#[no_mangle]
pub extern "C" fn sceNetCnfCheckSpecialProvider(
    fname: *const u8,
    typ: i32,
    usr_name: *const u8,
    e: *mut NetCnfEnv,
) -> i32 {
    sem_lock();
    let r = do_check_special_provider_inner(fname, typ, usr_name, e);
    sem_unlock();
    r
}

#[no_mangle]
pub extern "C" fn sceNetCnfSetCallback(pcallback: *const NetCnfCallback) {
    sem_lock();
    do_set_callback_inner(pcallback);
    sem_unlock();
}

// ---------- module entry ----------

extern "C" {
    /// `netcnf` v1.32 export table (defined in asm below).
    static _exp_netcnf: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_netcnf_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_netcnf))
}

#[no_mangle]
pub extern "C" fn _retonly() {}

#[inline(never)]
fn do_print_usage() {
    unsafe {
        printf(
            b"Usage: netcnf [<option>] icon=<icon-path> iconsys=<iconsys-path>\n\0".as_ptr(),
        );
        printf(b"  <option>:\n\0".as_ptr());
        printf(b"    -no_check_capacity        do not check capacity\n\0".as_ptr());
        printf(
            b"    -no_check_provider        do not check special provider\n\0".as_ptr(),
        );
    }
}

#[inline(never)]
fn do_module_load(ac: i32, av: *mut *mut u8) -> i32 {
    if ac < 3 {
        do_print_usage();
        return MODULE_NO_RESIDENT_END;
    }
    let semaparam = IopSema {
        attr: SA_THPRI,
        option: 0,
        initial: 1,
        max: 1,
    };
    let semid = unsafe { CreateSema(core::ptr::addr_of!(semaparam) as *const c_void) };
    unsafe {
        (*g()).semid = semid;
    }
    if semid <= 0 {
        unsafe { printf(b"netcnf: CreateSema (%d)\n\0".as_ptr(), semid) };
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        (*g()).icon_value[0] = 0;
        (*g()).iconsys_value[0] = 0;
    }
    let mut err = 0i32;
    let mut i = 1i32;
    while i < ac {
        let arg = unsafe { *av.add(i as usize) };
        if cstr_starts(arg, b"icon=") {
            let src = unsafe { arg.add(5) };
            do_safe_strcpy(unsafe { (*g()).icon_value.as_mut_ptr() }, 0x100, src, 0);
        } else if cstr_starts(arg, b"iconsys=") {
            let src = unsafe { arg.add(8) };
            do_safe_strcpy(unsafe { (*g()).iconsys_value.as_mut_ptr() }, 0x100, src, 0);
        } else if cstr_eq(arg, b"-no_check_capacity\0".as_ptr()) {
            unsafe {
                (*g()).no_check_capacity = 1;
            }
        } else if cstr_eq(arg, b"-no_check_provider\0".as_ptr()) {
            unsafe {
                (*g()).no_check_provider = 1;
            }
        } else {
            err = 1;
            break;
        }
        i += 1;
    }
    if unsafe { (*g()).icon_value[0] } == 0 || unsafe { (*g()).iconsys_value[0] } == 0 {
        err = 1;
    }
    if err == 0 {
        let heap_inited = do_init_heap();
        if heap_inited < 0 {
            unsafe { printf(b"netcnf: init_heap(%d)\n\0".as_ptr(), heap_inited) };
        } else {
            let regres = unsafe { RegisterLibraryEntries(exp_netcnf_ptr()) };
            if regres == 0 {
                // Upstream also sets ModuleInfo.newflags here;
                // the info pointer is not passed to iop_main.
                return MODULE_RESIDENT_END;
            }
            unsafe {
                printf(
                    b"netcnf: RegisterLibraryEntries(%d)\n\0".as_ptr(),
                    regres,
                )
            };
            do_delete_heap();
        }
    }
    if err == 1 {
        do_print_usage();
    }
    unsafe {
        DeleteSema((*g()).semid);
    }
    MODULE_NO_RESIDENT_END
}

#[inline(never)]
fn do_module_unload() -> i32 {
    let mut errstate = 0i32;
    let relres = unsafe { ReleaseLibraryEntries(exp_netcnf_ptr()) };
    if relres != 0 {
        unsafe {
            printf(
                b"netcnf: ReleaseLibraryEntries (%d)\n\0".as_ptr(),
                relres,
            )
        };
    } else {
        errstate = 1;
        let relres2 = unsafe { DeleteSema((*g()).semid) };
        if relres2 != 0 {
            unsafe { printf(b"netcnf: DeleteSema (%d)\n\0".as_ptr(), relres2) };
        } else {
            errstate = 2;
        }
    }
    if errstate == 2 {
        do_delete_heap();
        return MODULE_NO_RESIDENT_END;
    }
    if errstate == 1 {
        unsafe {
            RegisterLibraryEntries(exp_netcnf_ptr());
        }
    }
    MODULE_REMOVABLE_END
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    if argc >= 0 {
        do_module_load(argc, argv as *mut *mut u8)
    } else {
        do_module_unload()
    }
}

// netcnf v1.32 export table (generated from upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_netcnf\n",
    "_exp_netcnf:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0120\n",
    ".short 0\n",
    ".ascii \"netcnf\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceNetCnfGetCount\n",
    ".word sceNetCnfGetList\n",
    ".word sceNetCnfLoadEntry\n",
    ".word sceNetCnfAddEntry\n",
    ".word sceNetCnfDeleteEntry\n",
    ".word sceNetCnfSetLatestEntry\n",
    ".word sceNetCnfAllocMem\n",
    ".word sceNetCnfInitIFC\n",
    ".word sceNetCnfLoadConf\n",
    ".word sceNetCnfLoadDial\n",
    ".word sceNetCnfMergeConf\n",
    ".word sceNetCnfName2Address\n",
    ".word sceNetCnfAddress2String\n",
    ".word sceNetCnfEditEntry\n",
    ".word sceNetCnfDeleteAll\n",
    ".word sceNetCnfCheckCapacity\n",
    ".word sceNetCnfConvA2S\n",
    ".word sceNetCnfConvS2A\n",
    ".word sceNetCnfCheckSpecialProvider\n",
    ".word sceNetCnfSetCallback\n",
    ".word 0\n",
);
