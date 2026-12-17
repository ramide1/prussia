//! `SMAP_driver` IOP module (ps2sdk `iop/network/smap` port,
//! v2.26.0): the SMAP Ethernet chip driver —
//! EMAC3/PHY initialization and link management, TX/RX buffer
//! descriptor rings with SPD DMA FIFO transfers, and the
//! interrupt thread dispatching to the host stack through the
//! modular hook table (`SmapModularGetExportTable`, used by
//! our `netman`). Transliteration of smap.c + xfer.c +
//! ipstack.c + main.c.
//!
//! Flavors (upstream Makefile defines):
//! - default `smapmodular-netman`: hook-table registration;
//! - `netman`: upstream `smap.irx` — packets flow through the
//!   netman table (NetManTxPacketNext/DeQ, NetManNetProtStack*,
//!   NetManToggleNetIFLinkState), the device registers with
//!   NetManRegisterNetIF, and the plain `smap` v1.1 export
//!   table is emitted;
//! - `none` / `modular-none`: no bound consumer (hook
//!   registration refused / no default consumer).
//! The upstream `netdev` and `ps2ip` flavors are not built yet
//! (see Cargo.toml note).
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o smap.irx
//! target/iop/release/prussia_iop_smap`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CreateEventFlag, CreateThread, CpuResumeIntr, CpuSuspendIntr, DelayThread, DeleteEventFlag,
    DeleteThread, QueryIntrContext, SetAlarm, StartThread, TerminateThread, USec2SysClock,
    WaitEventFlag, iSetEventFlag, SetEventFlag, SysClock,
};
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    dmac_get_dpcr2 as _unused_dpcr2, SpdDmaTransfer, SpdGetEthernetID, SpdIntrDisable, SpdIntrEnable,
    SpdRegisterIntrHandler, dev9RegisterPostDmaCb, dev9RegisterPreDmaCb, DMAC_FROM_MEM, DMAC_TO_MEM,
};
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::IrxExportTable;
#[cfg(feature = "netman")]
use prussia_iop_rt::imports::{
    NetManNetProtStackAllocRxPacket, NetManNetProtStackEnQRxPacket, NetManRegisterNetIF,
    NetManToggleNetIFLinkState, NetManTxPacketDeQ, NetManTxPacketNext,
};
#[cfg(feature = "netdev")]
use prussia_iop_kernel::imports::{CancelAlarm, ChangeThreadPriority, ReleaseLibraryEntries};
#[cfg(feature = "netdev")]
use prussia_iop_rt::imports::{
    sceInetAllocPkt, sceInetFreePkt, sceInetPktDeQ, sceInetPktEnQ, sceInetPrintf,
    sceInetRegisterNetDevice, sceInetUnregisterNetDevice, SceInetDevOps, SceInetPkt,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("SMAP_driver", 2, 0x1A);

/// SPD register base (IOP).
const SPD_BASE: usize = 0xB000_0000;
/// SMAP register base.
const SMAP_BASE: usize = SPD_BASE + 0x100;
/// EMAC3 register base.
const EMAC3_BASE: usize = SMAP_BASE + 0x1F00;

/// Event bits.
const SMAP_EVENT_START: u32 = 0x01;
/// STOP.
const SMAP_EVENT_STOP: u32 = 0x02;
/// INTR.
const SMAP_EVENT_INTR: u32 = 0x04;
/// XMIT.
const SMAP_EVENT_XMIT: u32 = 0x08;
/// LINK_CHECK.
const SMAP_EVENT_LINK_CHECK: u32 = 0x10;
/// WEF_OR.
const WEF_OR: i32 = 1;
/// `NETMAN_NETIF_ETH_LINK_DISABLE_PAUSE` (netman.h).
#[cfg(feature = "netman")]
const NETMAN_NETIF_ETH_LINK_DISABLE_PAUSE: i32 = 0x40;
/// WEF_CLEAR.
const WEF_CLEAR: i32 = 0x10;

// netdev flavor constants (netdev.h).
/// `sceInetBus_NIC`.
#[cfg(feature = "netdev")]
const sceInetBus_NIC: u8 = 5;
/// `sceInetDevProtVer`.
#[cfg(feature = "netdev")]
const sceInetDevProtVer: u16 = 2;
/// `sceInetDevF_ARP`.
#[cfg(feature = "netdev")]
const sceInetDevF_ARP: i32 = 0x0010;
/// `sceInetDevF_Multicast`.
#[cfg(feature = "netdev")]
const sceInetDevF_Multicast: i32 = 0x0400;
/// `sceInetDevF_NIC`.
#[cfg(feature = "netdev")]
const sceInetDevF_NIC: i32 = 0x0080;
/// `sceInetDevEFP_StartDone`.
#[cfg(feature = "netdev")]
const sceInetDevEFP_StartDone: u32 = 0x0000_0001;
/// `sceInetDevEFP_Recv`.
#[cfg(feature = "netdev")]
const sceInetDevEFP_Recv: u32 = 0x0000_0004;
/// `sceInetNDIFT_ETHERNET`.
#[cfg(feature = "netdev")]
const sceInetNDIFT_ETHERNET: i32 = 0x0000_0001;
/// `sceInetNDCC_*` (`netdev.h`).
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_THPRI: u32 = 0x8000_0000;
#[cfg(feature = "netdev")]
const sceInetNDCC_SET_THPRI: u32 = 0x8100_0000;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_IF_TYPE: u32 = 0x8000_0100;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_PACKETS: u32 = 0x8001_0000;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_PACKETS: u32 = 0x8001_0001;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_BYTES: u32 = 0x8001_0002;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_BYTES: u32 = 0x8001_0003;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_ERRORS: u32 = 0x8001_0004;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_ERRORS: u32 = 0x8001_0005;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_DROPPED: u32 = 0x8001_0006;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_DROPPED: u32 = 0x8001_0007;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_BROADCAST_PACKETS: u32 = 0x8001_0008;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_BROADCAST_PACKETS: u32 = 0x8001_0009;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_BROADCAST_BYTES: u32 = 0x8001_000a;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_BROADCAST_BYTES: u32 = 0x8001_000b;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_MULTICAST_PACKETS: u32 = 0x8001_000c;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_MULTICAST_PACKETS: u32 = 0x8001_000d;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_MULTICAST_BYTES: u32 = 0x8001_000e;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_MULTICAST_BYTES: u32 = 0x8001_000f;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_MULTICAST: u32 = 0x8001_1000;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_COLLISIONS: u32 = 0x8001_1001;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_LENGTH_ER: u32 = 0x8001_1002;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_OVER_ER: u32 = 0x8001_1003;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_CRC_ER: u32 = 0x8001_1004;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_FRAME_ER: u32 = 0x8001_1005;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_FIFO_ER: u32 = 0x8001_1006;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_RX_MISSED_ER: u32 = 0x8001_1007;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_ABORTED_ER: u32 = 0x8001_1008;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_CARRIER_ER: u32 = 0x8001_1009;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_FIFO_ER: u32 = 0x8001_100a;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_HEARTBEAT_ER: u32 = 0x8001_100b;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_TX_WINDOW_ER: u32 = 0x8001_100c;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_NEGO_MODE: u32 = 0x8002_0000;
#[cfg(feature = "netdev")]
const sceInetNDCC_SET_NEGO_MODE: u32 = 0x8102_0000;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_NEGO_STATUS: u32 = 0x8002_0001;
#[cfg(feature = "netdev")]
const sceInetNDCC_GET_LINK_STATUS: u32 = 0x8003_0000;
#[cfg(feature = "netdev")]
const sceInetNDCC_SET_MULTICAST_LIST: u32 = 0x8104_0000;
/// `sceInetNDNEGO_*`.
#[cfg(feature = "netdev")]
const sceInetNDNEGO_10: i32 = 0x0001;
#[cfg(feature = "netdev")]
const sceInetNDNEGO_10_FD: i32 = 0x0002;
#[cfg(feature = "netdev")]
const sceInetNDNEGO_TX: i32 = 0x0004;
#[cfg(feature = "netdev")]
const sceInetNDNEGO_TX_FD: i32 = 0x0008;
#[cfg(feature = "netdev")]
const sceInetNDNEGO_PAUSE: i32 = 0x0040;
#[cfg(feature = "netdev")]
const sceInetNDNEGO_AUTO: i32 = 0x0080;

/// SMAP_INTR bits.
const SMAP_INTR_EMAC3: u32 = 1 << 6;
/// RXEND.
const SMAP_INTR_RXEND: u32 = 1 << 5;
/// TXEND.
const SMAP_INTR_TXEND: u32 = 1 << 4;
/// RXDNV.
const SMAP_INTR_RXDNV: u32 = 1 << 3;
/// TXDNV.
const SMAP_INTR_TXDNV: u32 = 1 << 2;
/// Mask all.
const DEV9_SMAP_ALL_INTR_MASK: u32 =
    SMAP_INTR_EMAC3 | SMAP_INTR_RXEND | SMAP_INTR_TXEND | SMAP_INTR_RXDNV | SMAP_INTR_TXDNV;
/// Mask2 (TXDNV handled separately).
const DEV9_SMAP_INTR_MASK2: u32 = SMAP_INTR_EMAC3 | SMAP_INTR_RXEND | SMAP_INTR_RXDNV;
/// Mask1.
const DEV9_SMAP_INTR_MASK: u32 = SMAP_INTR_EMAC3 | SMAP_INTR_RXEND | SMAP_INTR_RXDNV | SMAP_INTR_TXDNV;

/// `SmapModularHookTable_t` (smap_modular.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct HookTable {
    /// Version (must be 1).
    pub version: i32,
    /// Next TX packet: returns length or <=0.
    pub tx_packet_next: Option<extern "C" fn(*mut *mut c_void) -> i32>,
    /// Dequeue TX packet: nonzero = consumed.
    pub tx_packet_deq: Option<extern "C" fn(*mut *mut c_void) -> i32>,
    /// Link down callback.
    pub link_state_down: Option<extern "C" fn() -> i32>,
    /// Link up callback.
    pub link_state_up: Option<extern "C" fn() -> i32>,
    /// RX packet allocation: returns pbuf token.
    pub stack_alloc_rx_packet: Option<extern "C" fn(u16, *mut *mut c_void) -> *mut c_void>,
    /// Enqueue RX packet: nonzero = consumed.
    pub enq_rx_packet: Option<extern "C" fn(*mut c_void) -> i32>,
}

/// `SmapModularExportTable_t` (smap_modular.h).
#[repr(C)]
pub struct ExportTable {
    /// Version (1).
    pub version: i32,
    /// MAC address getter.
    pub get_mac_address: extern "C" fn(*mut u8) -> i32,
    /// Transmit trigger.
    pub xmit: extern "C" fn(),
    /// Debug dump.
    pub output_debug_information: extern "C" fn(),
    /// Hook registration.
    pub register_hook: extern "C" fn(*const HookTable, i32) -> i32,
    /// Pointer to RxBDIndex byte.
    pub rx_bd_index_ptr: *mut u8,
    /// Pointer to runtime stats.
    pub runtime_stats_ptr: *mut RuntimeStats,
}

/// `RuntimeStats` (layout shared with netman).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct RuntimeStats {
    /// RX dropped frames.
    pub rx_dropped_frame_count: u32,
    /// RX errors.
    pub rx_error_count: u32,
    /// RX overrun.
    pub rx_frame_overrun_count: u16,
    /// RX bad length.
    pub rx_frame_bad_length_count: u16,
    /// RX bad FCS.
    pub rx_frame_bad_fcs_count: u16,
    /// RX bad alignment.
    pub rx_frame_bad_alignment_count: u16,
    /// TX dropped.
    pub tx_dropped_frame_count: u32,
    /// TX errors.
    pub tx_error_count: u32,
    /// TX LOSSCR.
    pub tx_frame_loss_cr_count: u16,
    /// TX EDEFER.
    pub tx_frame_edefer_count: u16,
    /// TX collisions.
    pub tx_frame_collision_count: u16,
    /// TX underrun.
    pub tx_frame_underrun_count: u16,
    /// RX alloc failures.
    pub rx_alloc_fail: u16,
}

/// `RuntimeStats_NetDev` (`main.h`, netdev flavor).
#[cfg(feature = "netdev")]
#[repr(C)]
#[derive(Clone, Copy)]
pub struct RuntimeStatsNetDev {
    /// Per-bit RX error counters.
    pub m_RxErrorVarious: [u32; 16],
    /// Per-bit TX error counters.
    pub m_TxErrorVarious: [u32; 16],
    /// RX packets.
    pub m_Rx_Packets: u32,
    /// TX packets.
    pub m_Tx_Packets: u32,
    /// RX bytes.
    pub m_Rx_Bytes: u32,
    /// TX bytes.
    pub m_Tx_Bytes: u32,
    /// RX errors.
    pub m_Rx_Errors: u32,
    /// TX errors.
    pub m_Tx_Errors: u32,
    /// RX dropped.
    pub m_Rx_Dropped: u32,
    /// TX dropped.
    pub m_Tx_Dropped: u32,
    /// RX broadcast packets.
    pub m_Rx_Broadcast_Packets: u32,
    /// TX broadcast packets.
    pub m_Tx_Broadcast_Packets: u32,
    /// RX broadcast bytes.
    pub m_Rx_Broadcast_Bytes: u32,
    /// TX broadcast bytes.
    pub m_Tx_Broadcast_Bytes: u32,
    /// RX multicast packets.
    pub m_Rx_Multicast_Packets: u32,
    /// TX multicast packets.
    pub m_Tx_Multicast_Packets: u32,
    /// RX multicast bytes.
    pub m_Rx_Multicast_Bytes: u32,
    /// TX multicast bytes.
    pub m_Tx_Multicast_Bytes: u32,
    /// Multicast total.
    pub m_Multicast: u32,
    /// Collisions.
    pub m_Collisions: u32,
    /// RX length errors.
    pub m_Rx_Length_Er: u32,
    /// RX overrun errors.
    pub m_Rx_Over_Er: u32,
    /// RX CRC errors.
    pub m_Rx_Crc_Er: u32,
    /// RX frame errors.
    pub m_Rx_Frame_Er: u32,
    /// RX FIFO errors.
    pub m_Rx_Fifo_Er: u32,
    /// RX missed errors.
    pub m_Rx_Missed_Er: u32,
    /// TX aborted errors.
    pub m_Tx_Aborted_Er: u32,
    /// TX carrier errors.
    pub m_Tx_Carrier_Er: u32,
    /// TX FIFO errors.
    pub m_Tx_Fifo_Er: u32,
    /// TX heartbeat errors.
    pub m_Tx_Heartbeat_Er: u32,
    /// TX window errors.
    pub m_Tx_Window_Er: u32,
}

/// `SmapDriverData` (modular subset of fields).
struct DriverData {
    tx_buffer_space_available: u32,
    num_packets_in_tx: u8,
    tx_bd_index: u8,
    tx_dnv_bd_index: u8,
    rx_bd_index: u8,
    packet_to_send: *mut c_void,
    dev9_intr_event_flag: i32,
    intr_handler_thread_id: i32,
    smap_driver_starting: u8,
    smap_is_initialized: u8,
    net_dev_stop_flag: u8,
    enable_link_check_timer: u8,
    link_status: u8,
    /// NetMan netIF id (netman/dev flavors, upstream `NetIFID`).
    #[cfg(feature = "netman")]
    netif_id: i32,
    link_mode: u8,
    link_check_timer: SysClock,
    /// Kernel thread priority (`ThreadPriority`).
    thread_priority: i32,
    runtime_stats: RuntimeStats,
    /// netdev runtime counters (`RuntimeStats_NetDev`).
    #[cfg(feature = "netdev")]
    runtime_stats_netdev: RuntimeStatsNetDev,
    /// netdev device operations block (`m_devops`).
    #[cfg(feature = "netdev")]
    devops: SceInetDevOps,
    hook_table: [*const HookTable; 1],
    verbose: bool,
    auto_negotiation: bool,
    pin_strap: bool,
    configuration: u32,
}

static mut DATA: DriverData = DriverData {
    tx_buffer_space_available: 0,
    num_packets_in_tx: 0,
    tx_bd_index: 0,
    tx_dnv_bd_index: 0,
    rx_bd_index: 0,
    packet_to_send: core::ptr::null_mut(),
    dev9_intr_event_flag: -1,
    intr_handler_thread_id: -1,
    smap_driver_starting: 0,
    smap_is_initialized: 0,
    net_dev_stop_flag: 0,
    enable_link_check_timer: 0,
    link_status: 0,
    #[cfg(feature = "netman")]
    netif_id: 0,
    link_mode: 0,
    link_check_timer: SysClock { lo: 0, hi: 0 },
    thread_priority: 0x28,
    runtime_stats: RuntimeStats {
        rx_dropped_frame_count: 0,
        rx_error_count: 0,
        rx_frame_overrun_count: 0,
        rx_frame_bad_length_count: 0,
        rx_frame_bad_fcs_count: 0,
        rx_frame_bad_alignment_count: 0,
        tx_dropped_frame_count: 0,
        tx_error_count: 0,
        tx_frame_loss_cr_count: 0,
        tx_frame_edefer_count: 0,
        tx_frame_collision_count: 0,
        tx_frame_underrun_count: 0,
        rx_alloc_fail: 0,
    },
    #[cfg(feature = "netdev")]
    runtime_stats_netdev: unsafe { core::mem::zeroed() },
    #[cfg(feature = "netdev")]
    devops: unsafe { core::mem::zeroed() },
    hook_table: [core::ptr::null()],
    verbose: false,
    auto_negotiation: true,
    pin_strap: false,
    configuration: 0x5E0,
};

fn inner() -> *mut DriverData {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

// --- register helpers ---

#[inline(always)]
fn spd16(off: u32) -> *mut u16 {
    (SPD_BASE + off as usize) as *mut u16
}
fn sr16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(spd16(off)) }
}
fn sw16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(spd16(off), v) }
}
#[inline(always)]
fn smap8p(off: u32) -> *mut u8 {
    (SMAP_BASE + off as usize) as *mut u8
}
fn smap_r8(off: u32) -> u8 {
    unsafe { core::ptr::read_volatile(smap8p(off)) }
}
fn smap_w8(off: u32, v: u8) {
    unsafe { core::ptr::write_volatile(smap8p(off), v) }
}
#[inline(always)]
fn smap16p(off: u32) -> *mut u16 {
    (SMAP_BASE + off as usize) as *mut u16
}
fn smap_r16(off: u32) -> u16 {
    unsafe { core::ptr::read_volatile(smap16p(off)) }
}
fn smap_w16(off: u32, v: u16) {
    unsafe { core::ptr::write_volatile(smap16p(off), v) }
}
#[inline(always)]
fn smap32p(off: u32) -> *mut u32 {
    (SMAP_BASE + off as usize) as *mut u32
}
#[inline(always)]
fn emac3_16p(off: u32) -> *mut u16 {
    (EMAC3_BASE + off as usize) as *mut u16
}
/// EMAC3_GET32 (halfword-swapped read).
fn emac3_get32(off: u32) -> u32 {
    unsafe {
        let v = core::ptr::read_volatile((EMAC3_BASE + off as usize) as *const u32);
        ((v >> 16) & 0xFFFF) | ((v & 0xFFFF) << 16)
    }
}
/// EMAC3_SET32 (halfword-swapped write + readback).
fn emac3_set32(off: u32, val: u32) {
    unsafe {
        core::ptr::write_volatile(
            emac3_16p(off),
            ((val >> 16) & 0xFFFF) as u16,
        );
        core::ptr::write_volatile(emac3_16p(off + 2), (val & 0xFFFF) as u16);
    }
    let _ = emac3_get32(off);
}

/// SMAP BD entry.
#[repr(C)]
#[derive(Clone, Copy)]
struct SmapBd {
    ctrl_stat: u16,
    reserved: u16,
    length: u16,
    pointer: u16,
}

const SMAP_BD_MAX_ENTRY: usize = 64;

fn tx_bd(i: usize) -> *mut SmapBd {
    (SMAP_BASE + 0x2F00 + i * 8) as *mut SmapBd
}
fn rx_bd(i: usize) -> *mut SmapBd {
    (SMAP_BASE + 0x2F00 + 0x200 + i * 8) as *mut SmapBd
}

// BD bits
const SMAP_BD_TX_READY: u16 = 1 << 15;
/// TX_GENFCS.
const SMAP_BD_TX_GENFCS: u16 = 1 << 9;
/// TX_GENPAD.
const SMAP_BD_TX_GENPAD: u16 = 1 << 8;
/// TX_LOSSCR.
const SMAP_BD_TX_LOSSCR: u16 = 1 << 7;
/// TX_EDEFER.
const SMAP_BD_TX_EDEFER: u16 = 1 << 6;
/// TX_ECOLL.
const SMAP_BD_TX_ECOLL: u16 = 1 << 5;
/// TX_LCOLL.
const SMAP_BD_TX_LCOLL: u16 = 1 << 4;
/// TX_MCOLL.
const SMAP_BD_TX_MCOLL: u16 = 1 << 3;
/// TX_SCOLL.
const SMAP_BD_TX_SCOLL: u16 = 1 << 2;
/// TX_UNDERRUN.
const SMAP_BD_TX_UNDERRUN: u16 = 1 << 1;
/// RX_EMPTY.
const SMAP_BD_RX_EMPTY: u16 = 1 << 15;
/// RX_OVERRUN.
const SMAP_BD_RX_OVERRUN: u16 = 1 << 9;
/// RX_RUNTFRM.
const SMAP_BD_RX_RUNTFRM: u16 = 1 << 6;
/// RX_SHORTEVNT.
const SMAP_BD_RX_SHORTEVNT: u16 = 1 << 5;
/// RX_ALIGNERR.
const SMAP_BD_RX_ALIGNERR: u16 = 1 << 4;
/// RX_BADFCS.
const SMAP_BD_RX_BADFCS: u16 = 1 << 3;
/// RX_FRMTOOLONG.
const SMAP_BD_RX_FRMTOOLONG: u16 = 1 << 2;
/// RX_OUTRANGE.
const SMAP_BD_RX_OUTRANGE: u16 = 1 << 1;
/// RX_INRANGE.
const SMAP_BD_RX_INRANGE: u16 = 1 << 0;

// PHY registers
const PHY_BMCR: u32 = 0x00;
/// BMSR.
const PHY_BMSR: u32 = 0x01;
/// PHYIDR1.
const PHY_PHYIDR1: u32 = 0x02;
/// PHYIDR2.
const PHY_PHYIDR2: u32 = 0x03;
/// ANAR.
const PHY_ANAR: u32 = 0x04;
/// ANLPAR.
const PHY_ANLPAR: u32 = 0x05;
/// FCSCR.
const PHY_FCSCR: u32 = 0x14;
/// RECR.
const PHY_RECR: u32 = 0x15;
/// PHYCTRL.
const PHY_PHYCTRL: u32 = 0x19;
/// 10BTSCR.
const PHY_10BTSCR: u32 = 0x1A;
/// BMCR bits.
const BMCR_RST: u16 = 1 << 15;
/// LPBK.
const BMCR_LPBK: u16 = 1 << 14;
/// 100M.
const BMCR_100M: u16 = 1 << 13;
/// ANEN.
const BMCR_ANEN: u16 = 1 << 12;
/// RSAN.
const BMCR_RSAN: u16 = 1 << 9;
/// DUPM.
const BMCR_DUPM: u16 = 1 << 8;
/// BMSR_LINK.
const BMSR_LINK: u16 = 1 << 2;
/// BMSR_ANCP.
const BMSR_ANCP: u16 = 1 << 5;
/// IDR1 value (NS OUI 0x080017).
const PHY_IDR1_VAL: u16 = 0x2000;
/// IDR2 value mask.
const PHY_IDR2_MSK: u16 = 0xFFF0;
/// IDR2 expected (OUI-derived + model 2).
const PHY_IDR2_VAL: u16 = 0x5C20;
/// IDR2 rev mask.
const PHY_IDR2_REV_MSK: u16 = 0x000F;
/// ANAR bits.
const ANAR_TX_FD: u16 = 1 << 8;
/// ANAR_TX.
const ANAR_TX: u16 = 1 << 7;
/// ANAR_10_FD.
const ANAR_10_FD: u16 = 1 << 6;
/// ANAR_10.
const ANAR_10: u16 = 1 << 5;
/// 10BTSCR loopback disable.
const SCR_LOOPBACK_DIS: u16 = 1 << 8;
/// 10BTSCR_2.
const SCR_2: u16 = 1 << 2;

// --- PHY access ---

#[inline(never)]
fn smap_write_phy(address: u32, value: u16) {
    let phy_reg = (address & 0x1F) | (2 << 12) | ((1u32 & 0x1F) << 5) | ((value as u32) << 16);
    emac3_set32(0x5C, phy_reg);
    let mut i = 0;
    while emac3_get32(0x5C) & (1 << 15) == 0 {
        unsafe { DelayThread(1000) };
        i += 1;
        if i >= 100 {
            break;
        }
    }
}

#[inline(never)]
fn smap_read_phy(address: u32) -> u16 {
    let phy_reg = (address & 0x1F) | (1 << 12) | ((1u32 & 0x1F) << 5);
    emac3_set32(0x5C, phy_reg);
    let mut i = 0;
    let mut result: u16 = 0;
    loop {
        let v = emac3_get32(0x5C);
        if v & (1 << 15) != 0 {
            result = (v >> 16) as u16;
            break;
        }
        unsafe { DelayThread(1000) };
        i += 1;
        if i >= 100 {
            break;
        }
    }
    result
}

#[inline(never)]
fn restart_auto_negotiation(bmsr: u16) {
    unsafe {
        let d = inner();
        if (*d).verbose {
            let _ = bmsr;
        }
    }
    smap_write_phy(PHY_BMCR, BMCR_ANEN | BMCR_RSAN);
}


// --- PHY init (smap.c InitPHY) ---

#[inline(never)]
fn wait_for_link() -> i32 {
    unsafe {
        let d = inner();
        let mut i = 0;
        loop {
            DelayThread(200000);
            if (*d).net_dev_stop_flag != 0 {
                return 0;
            }
            i += 1;
            if smap_read_phy(PHY_BMSR) & BMSR_LINK != 0 {
                break;
            }
            if i >= 5 {
                (*d).link_status = 0;
            }
        }
        (*d).link_status = 1;
    }
    0
}

#[inline(never)]
fn init_phy() -> i32 {
    unsafe {
        let d = inner();
        let mut link_speed_100m = false;
        smap_write_phy(PHY_BMCR, BMCR_RST);
        let mut i = 0i32;
        loop {
            if smap_read_phy(PHY_BMCR) & BMCR_RST == 0 {
                break;
            }
            i += 1;
            if i <= 0 {
                return -1;
            }
            if (*d).net_dev_stop_flag != 0 {
                return 0;
            }
            DelayThread(1000);
        }
        if !(*d).auto_negotiation {
            link_speed_100m = ((*d).configuration & 0x180) != 0;
            let mut value: u16 = if link_speed_100m { 1 << 13 } else { 0 };
            if (*d).configuration & 0x140 != 0 {
                value |= BMCR_DUPM;
            }
            smap_write_phy(PHY_BMCR, value);
            wait_for_link();
        } else {
            if !(*d).pin_strap {
                let old_conf = (*d).configuration;
                smap_write_phy(PHY_BMCR, 0);
                let value = smap_read_phy(PHY_BMSR);
                if value & 0x4000 == 0 {
                    (*d).configuration &= !0x100;
                }
                if value & 0x2000 == 0 {
                    (*d).configuration &= !0x80;
                }
                if value & 0x1000 == 0 {
                    (*d).configuration &= !0x40;
                }
                if value & 0x0800 == 0 {
                    (*d).configuration &= !0x20;
                }
                let _ = old_conf;
                let anar_old = smap_read_phy(PHY_ANAR);
                let anar_new = (((*d).configuration & 0x5E0) as u16) | (anar_old & 0x1F);
                smap_write_phy(PHY_ANAR, anar_new);
                smap_write_phy(PHY_BMCR, BMCR_ANEN | BMCR_RSAN);
            } else if smap_read_phy(PHY_BMCR) & BMCR_ANEN == 0 {
                wait_for_link();
            }
            // auto-negotiation loop (upstream RepeatAutoNegoProcess)
            let mut done = false;
            let mut retries = 0;
            while retries < 3 && !done {
                let mut j = 0;
                while j < 3 {
                    DelayThread(1_000_000);
                    if (*d).net_dev_stop_flag != 0 {
                        return 0;
                    }
                    j += 1;
                }
                let value = smap_read_phy(PHY_BMSR);
                if value & (BMSR_ANCP | 0x10) == BMSR_ANCP {
                    let mut i = 0;
                    loop {
                        if smap_read_phy(PHY_BMSR) & BMSR_LINK != 0 {
                            break;
                        }
                        DelayThread(200000);
                        if (*d).net_dev_stop_flag != 0 {
                            return 0;
                        }
                        i += 1;
                        if i >= 20 {
                            break;
                        }
                    }
                    if i < 20 {
                        (*d).link_status = 1;
                        done = true;
                    } else {
                        restart_auto_negotiation(value);
                    }
                } else {
                    restart_auto_negotiation(value);
                }
                retries += 1;
            }
            if !done {
                // manual fallback: 100HDX then 10HDX
                smap_write_phy(PHY_BMCR, BMCR_100M);
                DelayThread(1_000_000);
                if (*d).net_dev_stop_flag != 0 {
                    return 0;
                }
                let mut i = 0;
                while smap_read_phy(PHY_BMSR) & BMSR_LINK == 0 {
                    DelayThread(100000);
                    if (*d).net_dev_stop_flag != 0 {
                        return 0;
                    }
                    i += 1;
                    if i >= 30 {
                        break;
                    }
                }
                if i >= 30 {
                    smap_write_phy(PHY_BMCR, 0); // 10M HDX (BMCR_10M = 0)
                    DelayThread(1_000_000);
                    if (*d).net_dev_stop_flag != 0 {
                        return 0;
                    }
                    let mut i = 0;
                    while smap_read_phy(PHY_BMSR) & BMSR_LINK == 0 {
                        DelayThread(100000);
                        if (*d).net_dev_stop_flag != 0 {
                            return 0;
                        }
                        i += 1;
                        if i >= 30 {
                            break;
                        }
                    }
                    if i < 30 {
                        (*d).link_status = 1;
                    }
                    // upstream loops back to RepeatAutoNegoProcess on
                    // double failure; bounded here by retries above.
                } else {
                    (*d).link_status = 1;
                }
            }
        }
        // register dump + PHY quirks
        let mut reg_dump = [0u16; 6];
        let mut k = 0;
        while k < 6 {
            reg_dump[k] = smap_read_phy(k as u32);
            k += 1;
        }
        if reg_dump[PHY_PHYIDR1 as usize] == PHY_IDR1_VAL
            && reg_dump[PHY_PHYIDR2 as usize] & PHY_IDR2_MSK == (PHY_IDR2_VAL & PHY_IDR2_MSK)
        {
            if (*d).auto_negotiation {
                let _ = smap_read_phy(PHY_FCSCR);
                let _ = smap_read_phy(PHY_RECR);
                DelayThread(500000);
                let value = smap_read_phy(PHY_FCSCR);
                let value2 = smap_read_phy(PHY_RECR);
                if value2 != 0 || value >= 0x11 {
                    smap_write_phy(PHY_BMCR, 0);
                    wait_for_link();
                }
            }
            if !(*d).auto_negotiation {
                if reg_dump[PHY_BMCR as usize] & (BMCR_DUPM | BMCR_100M) == 0 {
                    smap_write_phy(PHY_10BTSCR, SCR_LOOPBACK_DIS | SCR_2);
                }
            } else if reg_dump[PHY_ANAR as usize] & (ANAR_TX_FD | ANAR_TX | ANAR_10_FD | ANAR_10)
                == ANAR_10
            {
                smap_write_phy(PHY_10BTSCR, SCR_LOOPBACK_DIS | SCR_2);
            }
            if reg_dump[PHY_PHYIDR2 as usize] & PHY_IDR2_REV_MSK == 0 {
                smap_write_phy(0x13, 1);
                smap_write_phy(PHY_PHYCTRL, 0x1898);
                smap_write_phy(0x1F, 0);
                smap_write_phy(0x1D, 0x5040);
                smap_write_phy(0x1E, 0x8C);
                smap_write_phy(0x13, 0);
            }
        }
        // negotiated mode
        let bmcr = reg_dump[PHY_BMCR as usize];
        let anar = reg_dump[PHY_ANAR as usize];
        let anlpar = reg_dump[PHY_ANLPAR as usize];
        let (speed100, fdx, flow) = if bmcr & BMCR_ANEN != 0 {
            let v = anar & anlpar;
            let fdx = v & 0x140 != 0;
            (v & 0x180 != 0, fdx, fdx && (v & 0x400 != 0))
        } else {
            (
                (bmcr >> 13) & 1 != 0,
                (bmcr >> 8) & 1 != 0,
                ((*d).configuration >> 10) & 1 != 0,
            )
        };
        link_speed_100m = speed100;
        let _ = link_speed_100m;
        let mut result: u32 = if speed100 {
            if fdx { 8 } else { 4 }
        } else if fdx {
            2
        } else {
            1
        };
        (*d).link_mode = result as u8;
        if flow {
            (*d).link_mode |= 0x40;
        }
        let mut emac3_value = emac3_get32(0x04) & 0x67FF_FFFF;
        if fdx {
            emac3_value |= 1 << 31;
        }
        if flow {
            emac3_value |= (1 << 28) | (1 << 27);
        }
        emac3_set32(0x04, emac3_value);
        let _ = &mut result;
    }
    0
}

// --- TX completion accounting (smap.c HandleTxIntr) ---

#[inline(never)]
fn handle_tx_intr() -> i32 {
    unsafe {
        let d = inner();
        let mut result = 0;
        while (*d).num_packets_in_tx > 0 {
            let bd = tx_bd(((*d).tx_dnv_bd_index as usize) & (SMAP_BD_MAX_ENTRY - 1));
            let ctrl = (*bd).ctrl_stat;
            if ctrl & SMAP_BD_TX_READY == 0 {
                if ctrl & (SMAP_BD_TX_UNDERRUN | SMAP_BD_TX_LCOLL | SMAP_BD_TX_ECOLL | SMAP_BD_TX_EDEFER | SMAP_BD_TX_LOSSCR) != 0 {
                    let mut i = 0;
                    while i < 16 {
                        if (ctrl >> i) & 1 != 0 {
                            (*d).runtime_stats.tx_error_count += 1;
                            #[cfg(feature = "netdev")]
                            {
                                (*d).runtime_stats_netdev.m_TxErrorVarious[i as usize] += 1;
                            }
                        }
                        i += 1;
                    }
                    (*d).runtime_stats.tx_dropped_frame_count += 1;
                    #[cfg(feature = "netdev")]
                    {
                        (*d).runtime_stats_netdev.m_Tx_Errors += 1;
                    }
                    if ctrl & SMAP_BD_TX_LOSSCR != 0 {
                        (*d).runtime_stats.tx_frame_loss_cr_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Tx_Carrier_Er += 1;
                        }
                    }
                    if ctrl & SMAP_BD_TX_EDEFER != 0 {
                        (*d).runtime_stats.tx_frame_edefer_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Tx_Window_Er += 1;
                        }
                    }
                    if ctrl
                        & (SMAP_BD_TX_SCOLL | SMAP_BD_TX_MCOLL | SMAP_BD_TX_LCOLL | SMAP_BD_TX_ECOLL)
                        != 0
                    {
                        (*d).runtime_stats.tx_frame_collision_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Collisions += 1;
                        }
                    }
                    if ctrl & SMAP_BD_TX_UNDERRUN != 0 {
                        (*d).runtime_stats.tx_frame_underrun_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Tx_Fifo_Er += 1;
                        }
                    }
                } else {
                    break;
                }
            }
            result += 1;
            let len = (*tx_bd(((*d).tx_dnv_bd_index as usize) & (SMAP_BD_MAX_ENTRY - 1))).length as u32;
            (*d).tx_buffer_space_available += (len + 3) & !3;
            (*d).tx_dnv_bd_index = (*d).tx_dnv_bd_index.wrapping_add(1);
            (*d).num_packets_in_tx -= 1;
        }
        result
    }
}

// --- link-state common helpers (ipstack.c modular paths) ---

#[inline(never)]
fn common_link_state_down() {
    unsafe {
        #[cfg(feature = "netman")]
        {
            let d = inner();
            NetManToggleNetIFLinkState((*d).netif_id, 0);
            return;
        }
        #[cfg(feature = "netdev")]
        {
            // Upstream netdev flavor has no link-down notification.
            let _ = inner();
            return;
        }
        #[cfg(not(any(feature = "netman", feature = "netdev")))]
        {
            let d = inner();
            let ht = (*d).hook_table[0];
            if !ht.is_null() {
                if let Some(f) = (*ht).link_state_down {
                    if f() != 0 {
                        return;
                    }
                }
            }
        }
    }
}

#[inline(never)]
fn common_link_state_up() {
    unsafe {
        #[cfg(feature = "netman")]
        {
            let d = inner();
            NetManToggleNetIFLinkState((*d).netif_id, 1);
            return;
        }
        #[cfg(feature = "netdev")]
        {
            let d = inner();
            SetEventFlag((*d).devops.evfid, sceInetDevEFP_StartDone);
            return;
        }
        #[cfg(not(any(feature = "netman", feature = "netdev")))]
        {
            let d = inner();
            let ht = (*d).hook_table[0];
            if !ht.is_null() {
                if let Some(f) = (*ht).link_state_up {
                    if f() != 0 {
                        return;
                    }
                }
            }
        }
    }
}

#[inline(never)]
fn check_link_status() {
    unsafe {
        let d = inner();
        if smap_read_phy(PHY_BMSR) & BMSR_LINK == 0 {
            (*d).link_status = 0;
            common_link_state_down();
            init_phy();
            clear_packet_queue();
            if (*d).link_status != 0 {
                common_link_state_up();
            }
        }
    }
}

#[inline(never)]
fn clear_packet_queue() {
    unsafe {
        let d = inner();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let mut pbuf = (*d).packet_to_send;
        (*d).packet_to_send = core::ptr::null_mut();
        CpuResumeIntr(state);
        while !pbuf.is_null() {
            let mut data: *mut c_void = core::ptr::null_mut();
            #[cfg(feature = "netdev")]
            {
                (*d).runtime_stats_netdev.m_Tx_Dropped += 1;
            }
            if common_tx_packet_next(&mut data, &mut pbuf) <= 0 {
                break;
            }
            common_tx_packet_deq(&mut data, &mut pbuf);
        }
    }
}

extern "C" fn link_check_timer_cb(arg: *mut c_void) -> u32 {
    unsafe {
        let d = arg as *mut DriverData;
        iSetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_LINK_CHECK);
        (*d).link_check_timer.lo
    }
}

#[inline(never)]
fn timer_cb_ptr() -> extern "C" fn(*mut c_void) -> u32 {
    core::hint::black_box(link_check_timer_cb)
}

// --- interrupt thread (smap.c IntrHandlerThread) ---

extern "C" fn intr_handler_thread(_arg: *mut c_void) {
    unsafe {
        let d = inner();
        (*d).tx_buffer_space_available = 4096; // SMAP_TX_BUFSIZE
        (*d).num_packets_in_tx = 0;
        (*d).tx_bd_index = 0;
        (*d).tx_dnv_bd_index = 0;
        (*d).rx_bd_index = 0;
        (*d).packet_to_send = core::ptr::null_mut();
        let mut counter: i32 = 3;
        loop {
            let mut efbits: u32 = 0;
            let result = WaitEventFlag(
                (*d).dev9_intr_event_flag,
                SMAP_EVENT_START | SMAP_EVENT_STOP | SMAP_EVENT_INTR | SMAP_EVENT_XMIT | SMAP_EVENT_LINK_CHECK,
                WEF_OR | WEF_CLEAR,
                &mut efbits,
            );
            if result != 0 {
                break;
            }
            if efbits & SMAP_EVENT_STOP != 0 {
                if (*d).smap_is_initialized != 0 {
                    SpdIntrDisable(DEV9_SMAP_INTR_MASK2 as i32);
                    emac3_set32(0x00, 0);
                    (*d).net_dev_stop_flag = 0;
                    (*d).link_status = 0;
                    (*d).smap_is_initialized = 0;
                    (*d).smap_driver_starting = 0;
                    common_link_state_down();
                }
            }
            if efbits & SMAP_EVENT_START != 0 {
                if (*d).smap_is_initialized == 0 {
                    (*d).smap_driver_starting = 1;
                    SpdIntrEnable(DEV9_SMAP_INTR_MASK2 as i32);
                    if init_phy() != 0 {
                        break;
                    }
                    if (*d).net_dev_stop_flag != 0 {
                        (*d).net_dev_stop_flag = 0;
                        (*d).smap_driver_starting = 0;
                        continue;
                    }
                    emac3_set32(0x00, (1 << 28) | (1 << 27));
                    DelayThread(10000);
                    (*d).smap_is_initialized = 1;
                    (*d).smap_driver_starting = 0;
                    common_link_state_up();
                    if (*d).enable_link_check_timer == 0 {
                        USec2SysClock(1_000_000, &mut (*d).link_check_timer);
                        let tc = (*d).link_check_timer;
                        SetAlarm(&tc, timer_cb_ptr(), d as *mut c_void);
                        (*d).enable_link_check_timer = 1;
                    }
                }
            }
            if (*d).smap_is_initialized != 0 {
                let mut packet_count: u32 = 0;
                if efbits & SMAP_EVENT_INTR != 0 {
                    let intr_reg = (sr16(0x28) as u32) & DEV9_SMAP_INTR_MASK;
                    if intr_reg != 0 {
                        if intr_reg & SMAP_INTR_EMAC3 != 0 {
                            smap_w16(0x28, SMAP_INTR_EMAC3 as u16);
                            emac3_set32(0x14, (1 << 6) | (1 << 7) | (1 << 8));
                        }
                        if intr_reg & SMAP_INTR_RXEND != 0 {
                            smap_w16(0x28, SMAP_INTR_RXEND as u16);
                            packet_count = handle_rx_intr() as u32;
                        }
                        if intr_reg & SMAP_INTR_RXDNV != 0 {
                            smap_w16(0x28, SMAP_INTR_RXDNV as u16);
                            (*d).runtime_stats.rx_frame_overrun_count += 1;
                            #[cfg(feature = "netdev")]
                            {
                                (*d).runtime_stats_netdev.m_Rx_Over_Er += 1;
                            }
                        }
                        if intr_reg & SMAP_INTR_TXDNV != 0 {
                            smap_w16(0x28, SMAP_INTR_TXDNV as u16);
                            handle_tx_intr();
                            efbits |= SMAP_EVENT_XMIT;
                        }
                    }
                }
                if efbits & SMAP_EVENT_XMIT != 0 {
                    handle_tx_reqs();
                }
                handle_tx_intr();
                SpdIntrEnable(DEV9_SMAP_INTR_MASK2 as i32);
                if (*d).num_packets_in_tx > 0 {
                    emac3_set32(0x08, 1 << 31);
                    SpdIntrEnable(SMAP_INTR_TXDNV as i32);
                }
                if packet_count != 0 {
                    counter = 3;
                    continue;
                }
                if efbits & SMAP_EVENT_LINK_CHECK != 0 {
                    counter -= 1;
                    if counter <= 0 {
                        check_link_status();
                    }
                }
            }
        }
    }
}

extern "C" fn dev9_intr_cb(_flag: i32) -> i32 {
    unsafe {
        let d = inner();
        SpdIntrDisable(DEV9_SMAP_ALL_INTR_MASK as i32);
        iSetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_INTR);
    }
    0
}

extern "C" fn dev9_intr_cb_ptr() -> extern "C" fn(i32) -> i32 {
    dev9_intr_cb
}

extern "C" fn dev9_pre_dma_cb(bcr: i32, dir: i32) {
    let slice_count = (bcr >> 16) as u16;
    if dir != DMAC_TO_MEM {
        smap_w16(0xF08, slice_count);
        smap_w8(0xF00, 1 << 1);
    } else {
        smap_w16(0xF38, slice_count);
        smap_w8(0xF30, 1 << 1);
    }
}

extern "C" fn dev9_post_dma_cb(_bcr: i32, dir: i32) {
    if dir != DMAC_TO_MEM {
        while smap_r8(0xF00) & (1 << 1) != 0 {}
    } else {
        while smap_r8(0xF30) & (1 << 1) != 0 {}
    }
}

/// `SMAPXmit`: kick the TX path (link-down clears queue upstream).
#[no_mangle]
pub extern "C" fn SMAPXmit() {
    unsafe {
        let d = inner();
        if (*d).link_status != 0 {
            if QueryIntrContext() != 0 {
                iSetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_XMIT);
            } else {
                SetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_XMIT);
            }
        } else {
            clear_packet_queue();
        }
    }
}

#[inline(never)]
extern "C" fn smap_start() -> i32 {
    unsafe {
        let d = inner();
        SetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_START);
    }
    0
}

#[inline(never)]
extern "C" fn smap_stop() {
    unsafe {
        let d = inner();
        SetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_STOP);
        (*d).net_dev_stop_flag = 1;
    }
}

/// `SMAPGetMACAddress` (export table entry).
#[no_mangle]
pub extern "C" fn SMAPGetMACAddress(buffer: *mut u8) -> i32 {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let hi = emac3_get32(0x1C);
        let lo = emac3_get32(0x20);
        CpuResumeIntr(state);
        *buffer = (hi >> 8) as u8;
        *buffer.add(1) = hi as u8;
        *buffer.add(2) = (lo >> 24) as u8;
        *buffer.add(3) = (lo >> 16) as u8;
        *buffer.add(4) = (lo >> 8) as u8;
        *buffer.add(5) = lo as u8;
    }
    0
}

#[inline(never)]
extern "C" fn output_debug_information() {
    // Upstream body is gated by SMAP_ENABLE_DEBUG_INFORMATION
    // (disabled in default builds); kept as a no-op.
}

/// `SMapRegisterHook` (modular export).
#[no_mangle]
pub extern "C" fn SMapRegisterHook(hooktbl: *const HookTable, priority: i32) -> i32 {
    // smap-none flavor: no consumer hooks are accepted.
    #[cfg(feature = "none")]
    {
        let _ = (hooktbl, priority);
        return 1;
    }
    if priority != 0 {
        return 1;
    }
    unsafe {
        let d = inner();
        if !hooktbl.is_null() && (*hooktbl).version != 1 {
            return 1;
        }
        (*d).hook_table[0] = hooktbl;
    }
    0
}


// --- transfer engine (xfer.c) ---

#[inline(never)]
fn smap_dma_transfer(buffer: *mut c_void, size: u32, direction: i32) -> i32 {
    let num_blocks = size >> 6;
    if num_blocks > 0 {
        if unsafe { SpdDmaTransfer(1, buffer, ((num_blocks << 16) | 0x10) as i32, direction) } >= 0 {
            return (num_blocks << 6) as i32;
        }
        return 0;
    }
    0
}

#[inline(never)]
fn copy_from_fifo(buffer: *mut c_void, length: u32, rx_bd_ptr: u16) {
    unsafe {
        if buffer.is_null() {
            return;
        }
        smap_w16(0xF34, rx_bd_ptr); // RXFIFO_RD_PTR
        if (buffer as usize) & 3 == 0 {
            let result = smap_dma_transfer(buffer, length, DMAC_TO_MEM);
            let mut i = result;
            while (i as u32) < length {
                core::ptr::write_volatile(
                    (buffer as *mut u32).add(i as usize / 4),
                    core::ptr::read_volatile(smap32p(0x1100)),
                );
                i += 4;
            }
        } else {
            let mut p = buffer as *mut u8;
            let mut i = 0u32;
            while i < length {
                let v = core::ptr::read_volatile(smap32p(0x1100));
                *p = v as u8;
                *p.add(1) = (v >> 8) as u8;
                *p.add(2) = (v >> 16) as u8;
                *p.add(3) = (v >> 24) as u8;
                p = p.add(4);
                i += 4;
            }
        }
    }
}

#[inline(never)]
fn copy_to_fifo(buffer: *const u8, length: u32) {
    unsafe {
        if buffer.is_null() {
            return;
        }
        if (buffer as usize) & 3 == 0 {
            let result = smap_dma_transfer(buffer as *mut c_void, length, DMAC_FROM_MEM);
            let mut i = result;
            while (i as u32) < length {
                core::ptr::write_volatile(
                    smap32p(0x1000),
                    core::ptr::read_volatile((buffer as *const u32).add(i as usize / 4)),
                );
                i += 4;
            }
        } else {
            let mut p = buffer;
            let mut i = 0u32;
            while i < length {
                let v = (*p as u32)
                    | ((*p.add(1) as u32) << 8)
                    | ((*p.add(2) as u32) << 16)
                    | ((*p.add(3) as u32) << 24);
                core::ptr::write_volatile(smap32p(0x1000), v);
                p = p.add(4);
                i += 4;
            }
        }
    }
}

/// Modular TX-next via hook table (ipstack.c).
#[inline(never)]
fn common_tx_packet_next(data: *mut *mut c_void, pbuf: *mut *mut c_void) -> i32 {
    unsafe {
        #[cfg(feature = "netman")]
        {
            let _ = pbuf;
            return NetManTxPacketNext(data);
        }
        #[cfg(feature = "netdev")]
        {
            return netdev_tx_packet_next(data, pbuf);
        }
        #[cfg(not(any(feature = "netman", feature = "netdev")))]
        {
            let d = inner();
            let ht = (*d).hook_table[0];
            if !ht.is_null() {
                if let Some(f) = (*ht).tx_packet_next {
                    let res = f(data);
                    if res > 0 {
                        return res;
                    }
                }
            }
            let _ = pbuf;
        }
    }
    0
}

#[inline(never)]
fn common_tx_packet_deq(data: *mut *mut c_void, pbuf: *mut *mut c_void) {
    unsafe {
        #[cfg(feature = "netman")]
        {
            let _ = (data, pbuf);
            NetManTxPacketDeQ();
            return;
        }
        #[cfg(feature = "netdev")]
        {
            let d = inner();
            let _ = data;
            sceInetFreePkt(&mut (*d).devops, *pbuf as *mut SceInetPkt);
            return;
        }
        #[cfg(not(any(feature = "netman", feature = "netdev")))]
        {
            let _ = pbuf;
            let d = inner();
            let ht = (*d).hook_table[0];
            if !ht.is_null() {
                if let Some(f) = (*ht).tx_packet_deq {
                    if f(data) != 0 {
                        return;
                    }
                }
            }
        }
    }
}

#[inline(never)]
fn common_alloc_rx_packet(length_rounded: u16, payload: *mut *mut c_void) -> *mut c_void {
    unsafe {
        #[cfg(feature = "netman")]
        {
            return NetManNetProtStackAllocRxPacket(length_rounded as u32, payload);
        }
        #[cfg(feature = "netdev")]
        {
            let d = inner();
            let pkt = sceInetAllocPkt(&mut (*d).devops, length_rounded as i32);
            if !pkt.is_null() && !payload.is_null() {
                *payload = (*pkt).wp as *mut c_void;
            }
            return pkt as *mut c_void;
        }
        #[cfg(not(any(feature = "netman", feature = "netdev")))]
        {
            let d = inner();
            let ht = (*d).hook_table[0];
            if !ht.is_null() {
                if let Some(f) = (*ht).stack_alloc_rx_packet {
                    let res = f(length_rounded, payload);
                    if !res.is_null() {
                        return res;
                    }
                }
            }
            core::ptr::null_mut()
        }
    }
}

#[inline(never)]
fn common_enq_rx_packet(pbuf: *mut c_void, length: u16) {
    unsafe {
        #[cfg(feature = "netman")]
        {
            let _ = length;
            NetManNetProtStackEnQRxPacket(pbuf);
            return;
        }
        #[cfg(feature = "netdev")]
        {
            let d = inner();
            let pkt = pbuf as *mut SceInetPkt;
            (*pkt).wp = (*pkt).rp.add(length as usize);
            sceInetPktEnQ(&mut (*d).devops.rcvq, pkt);
            return;
        }
        #[cfg(not(any(feature = "netman", feature = "netdev")))]
        {
            let _ = length;
            let d = inner();
            let ht = (*d).hook_table[0];
            if !ht.is_null() {
                if let Some(f) = (*ht).enq_rx_packet {
                    if f(pbuf) != 0 {
                        return;
                    }
                }
            }
        }
    }
}

#[inline(never)]
fn handle_rx_intr() -> i32 {
    unsafe {
        let d = inner();
        let mut num_received = 0;
        while smap_r8(0xF3C) > 0 {
            let bd = rx_bd(((*d).rx_bd_index as usize) % SMAP_BD_MAX_ENTRY);
            let ctrl_stat = (*bd).ctrl_stat;
            if ctrl_stat & SMAP_BD_RX_EMPTY == 0 {
                let length = (*bd).length;
                let length_rounded = (length + 3) & !3;
                let pointer = (*bd).pointer;
                if ctrl_stat
                    & (SMAP_BD_RX_INRANGE
                        | SMAP_BD_RX_OUTRANGE
                        | SMAP_BD_RX_FRMTOOLONG
                        | SMAP_BD_RX_BADFCS
                        | SMAP_BD_RX_ALIGNERR
                        | SMAP_BD_RX_SHORTEVNT
                        | SMAP_BD_RX_RUNTFRM
                        | SMAP_BD_RX_OVERRUN)
                    != 0
                {
                    let mut i = 0;
                    while i < 16 {
                        if (ctrl_stat >> i) & 1 != 0 {
                            (*d).runtime_stats.rx_error_count += 1;
                            #[cfg(feature = "netdev")]
                            {
                                (*d).runtime_stats_netdev.m_RxErrorVarious[i as usize] += 1;
                            }
                        }
                        i += 1;
                    }
                    (*d).runtime_stats.rx_dropped_frame_count += 1;
                    #[cfg(feature = "netdev")]
                    {
                        (*d).runtime_stats_netdev.m_Rx_Errors += 1;
                    }
                    if ctrl_stat & SMAP_BD_RX_OVERRUN != 0 {
                        (*d).runtime_stats.rx_frame_overrun_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Rx_Over_Er += 1;
                        }
                    }
                    if ctrl_stat
                        & (SMAP_BD_RX_INRANGE
                            | SMAP_BD_RX_OUTRANGE
                            | SMAP_BD_RX_FRMTOOLONG
                            | SMAP_BD_RX_SHORTEVNT
                            | SMAP_BD_RX_RUNTFRM)
                        != 0
                    {
                        (*d).runtime_stats.rx_frame_bad_length_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Rx_Length_Er += 1;
                        }
                    }
                    if ctrl_stat & SMAP_BD_RX_BADFCS != 0 {
                        (*d).runtime_stats.rx_frame_bad_fcs_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Rx_Crc_Er += 1;
                        }
                    }
                    if ctrl_stat & SMAP_BD_RX_ALIGNERR != 0 {
                        (*d).runtime_stats.rx_frame_bad_alignment_count += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Rx_Frame_Er += 1;
                        }
                    }
                    smap_w16(0xF34, pointer + length_rounded);
                } else {
                    let mut payload: *mut c_void = core::ptr::null_mut();
                    let pbuf = common_alloc_rx_packet(length_rounded, &mut payload);
                    if !pbuf.is_null() {
                        copy_from_fifo(payload, length as u32, pointer);
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Rx_Packets += 1;
                            (*d).runtime_stats_netdev.m_Rx_Bytes += length as u32;
                            if *((payload) as *const u8) & 1 != 0 {
                                (*d).runtime_stats_netdev.m_Multicast += 1;
                                if core::ptr::read_unaligned(payload as *const u32) == u32::MAX
                                    && core::ptr::read_unaligned((payload as *const u16).add(2))
                                        == 0xFFFF
                                {
                                    (*d).runtime_stats_netdev.m_Rx_Broadcast_Packets += 1;
                                    (*d).runtime_stats_netdev.m_Rx_Broadcast_Bytes += length as u32;
                                } else {
                                    (*d).runtime_stats_netdev.m_Rx_Multicast_Packets += 1;
                                    (*d).runtime_stats_netdev.m_Rx_Multicast_Bytes += length as u32;
                                }
                            }
                        }
                        common_enq_rx_packet(pbuf, length);
                        num_received += 1;
                    } else {
                        (*d).runtime_stats.rx_alloc_fail += 1;
                        #[cfg(feature = "netdev")]
                        {
                            (*d).runtime_stats_netdev.m_Rx_Dropped += 1;
                        }
                        smap_w16(0xF34, pointer + length_rounded);
                    }
                }
                smap_w8(0xF40, 0);
                (*bd).ctrl_stat = SMAP_BD_RX_EMPTY;
                (*d).rx_bd_index = (*d).rx_bd_index.wrapping_add(1);
            } else {
                break;
            }
        }
        #[cfg(feature = "netdev")]
        if num_received != 0 {
            SetEventFlag((*d).devops.evfid, sceInetDevEFP_Recv);
        }
        num_received
    }
}

#[inline(never)]
fn handle_tx_reqs() -> i32 {
    unsafe {
        let d = inner();
        let mut result = 0;
        loop {
            let mut data: *mut c_void = core::ptr::null_mut();
            let mut pbuf: *mut c_void = core::ptr::null_mut();
            let length = common_tx_packet_next(&mut data, &mut pbuf);
            if length < 1 {
                return result;
            }
            (*d).packet_to_send = pbuf;
            if (*d).num_packets_in_tx as usize >= SMAP_BD_MAX_ENTRY {
                return result;
            }
            let size_rounded = ((length as u32) + 3) & !3;
            if (*d).tx_buffer_space_available < size_rounded {
                return result;
            }
            #[cfg(feature = "netdev")]
            {
                if *(data as *const u8) & 1 != 0 {
                    if core::ptr::read_unaligned(data as *const u32) == u32::MAX
                        && core::ptr::read_unaligned((data as *const u16).add(2)) == 0xFFFF
                    {
                        (*d).runtime_stats_netdev.m_Tx_Broadcast_Packets += 1;
                        (*d).runtime_stats_netdev.m_Tx_Broadcast_Bytes += length as u32;
                    } else {
                        (*d).runtime_stats_netdev.m_Tx_Multicast_Packets += 1;
                        (*d).runtime_stats_netdev.m_Tx_Multicast_Bytes += length as u32;
                    }
                }
            }
            let bd_data_ptr = smap_r16(0xF04) + 0x1000;
            let bd = tx_bd(((*d).tx_bd_index as usize) % SMAP_BD_MAX_ENTRY);
            copy_to_fifo(data as *const u8, length as u32);
            result += 1;
            (*bd).length = length as u16;
            (*bd).pointer = bd_data_ptr;
            smap_w8(0xF10, 0);
            (*bd).ctrl_stat = SMAP_BD_TX_READY | SMAP_BD_TX_GENFCS | SMAP_BD_TX_GENPAD;
            (*d).tx_bd_index = (*d).tx_bd_index.wrapping_add(1);
            (*d).num_packets_in_tx = (*d).num_packets_in_tx.wrapping_add(1);
            (*d).tx_buffer_space_available -= size_rounded;
            #[cfg(feature = "netdev")]
            {
                (*d).runtime_stats_netdev.m_Tx_Bytes += length as u32;
                (*d).runtime_stats_netdev.m_Tx_Packets += 1;
            }
            (*d).packet_to_send = core::ptr::null_mut();
            common_tx_packet_deq(&mut data, &mut pbuf);
        }
    }
}


// --- netdev flavor (ipstack.c / smap.c BUILDING_SMAP_NETDEV) ---

/// `SMAPCommonTxPacketNext` netdev path: dequeue a packet from the
/// netdev send queue.
#[cfg(feature = "netdev")]
#[inline(never)]
unsafe fn netdev_tx_packet_next(data: *mut *mut c_void, pbuf: *mut *mut c_void) -> i32 {
    let d = inner();

    loop {
        let pkt = sceInetPktDeQ(&mut (*d).devops.sndq);

        if pkt.is_null() {
            return 0;
        }
        let rp = (*pkt).rp;
        let length = ((*pkt).wp as usize).wrapping_sub(rp as usize) as u32;

        if length == 0 || (rp as usize) & 3 != 0 {
            sceInetPrintf(b"smap: dropped\n\0".as_ptr());
            (*d).runtime_stats_netdev.m_Tx_Dropped += 1;
            (*d).runtime_stats_netdev.m_Tx_Bytes += length;
            (*d).runtime_stats_netdev.m_Tx_Packets += 1;
            sceInetFreePkt(&mut (*d).devops, pkt);
            continue;
        }
        *pbuf = pkt as *mut c_void;
        *data = rp as *mut c_void;
        return length as i32;
    }
}

/// `SMAPStart` netdev signature (`int (*start)(void *priv, int flags)`).
#[cfg(feature = "netdev")]
#[inline(never)]
extern "C" fn smap_start_netdev(_priv: *mut c_void, _flags: i32) -> i32 {
    unsafe {
        let d = inner();
        SetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_START);
    }
    0
}

/// `SMAPStop` netdev signature.
#[cfg(feature = "netdev")]
#[inline(never)]
extern "C" fn smap_stop_netdev(_priv: *mut c_void, _flags: i32) -> i32 {
    unsafe {
        let d = inner();
        SetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_STOP);
        (*d).net_dev_stop_flag = 1;
    }
    0
}

/// `SMAPXmit_NetDev` (`SMAPXmit_NetDev(&SmapDriverData, 0)` is the
/// exported `SMAPXmit`).
#[cfg(feature = "netdev")]
#[inline(never)]
extern "C" fn smap_xmit_netdev(_priv: *mut c_void, _flags: i32) -> i32 {
    SMAPXmit();
    0
}

/// `do_set_multicast_list_helper` (`smap.c`, netdev flavor).
#[cfg(feature = "netdev")]
unsafe fn do_set_multicast_list_helper(in_out_ptr: *mut u8, in_out_len: i32) -> i32 {
    let mut group_hash: [u16; 4] = [0; 4];

    if in_out_len >= 0 {
        let length_div_6 = in_out_len / 6;

        if in_out_len != 6 * length_div_6 {
            return -512;
        }
        if !in_out_ptr.is_null() {
            let mut p = in_out_ptr;
            let mut k = 0;
            while k < length_div_6 {
                if (*p & 1) != 0 {
                    let mut cur_group_1: u32 = 0xFFFF_FFFF;
                    let mut cur_group_2: u32 = 0;

                    for _ in 0..4 {
                        let mut cur_item = *p;

                        p = p.add(1);
                        for _ in 0..6 {
                            cur_group_2 = cur_group_1 << 1;
                            if (((((cur_group_1 & 0x8000_0000) != 0) as u32) ^ (cur_item as u32))
                                & 1)
                                != 0
                            {
                                cur_group_2 ^= 0x04C1_1DB7;
                            }
                            cur_group_1 = cur_group_2;
                            cur_item >>= 1;
                        }
                    }
                    group_hash[(cur_group_2 >> 30) as usize] |=
                        1u16 << ((cur_group_2 >> 26) & 0xF);
                } else {
                    p = p.add(6);
                }
                k += 1;
            }
        }
    } else {
        if !in_out_ptr.is_null() {
            return -512;
        }
        group_hash = [0xFFFF; 4];
    }
    emac3_set32(0x40, group_hash[3] as u32);
    emac3_set32(0x44, group_hash[2] as u32);
    emac3_set32(0x48, group_hash[1] as u32);
    emac3_set32(0x4C, group_hash[0] as u32);
    0
}

/// `SMAPIoctl` netdev signature (`int (*control)(void *priv, int code,
/// void *ptr, int len)`).
#[cfg(feature = "netdev")]
#[inline(never)]
extern "C" fn smap_ioctl_netdev(
    _priv: *mut c_void,
    command: i32,
    in_out_ptr: *mut c_void,
    in_out_len: i32,
) -> i32 {
    unsafe {
        let d = inner();
        let mut bufasint: i32 = 0;
        let mut result: i32 = -512;
        let mut tmpoutptr: *const c_void = core::ptr::null();

        match command as u32 {
            sceInetNDCC_GET_IF_TYPE => result = sceInetNDIFT_ETHERNET,
            sceInetNDCC_GET_NEGO_STATUS => {
                result = 0;
                if (*d).link_status as i32 > 0 {
                    result = (*d).link_mode as i32;
                }
            }
            sceInetNDCC_GET_LINK_STATUS => result = (*d).link_status as i32,
            sceInetNDCC_GET_THPRI => result = (*d).thread_priority,
            sceInetNDCC_SET_THPRI => {
                if !in_out_ptr.is_null() && in_out_len == 4 {
                    result = -403;
                    core::ptr::copy_nonoverlapping(
                        in_out_ptr as *const u8,
                        &mut bufasint as *mut i32 as *mut u8,
                        4,
                    );
                    if ((bufasint - 9) as u32) < 0x73 {
                        (*d).thread_priority = bufasint;
                        result =
                            ChangeThreadPriority((*d).intr_handler_thread_id, bufasint);
                    }
                }
            }
            sceInetNDCC_GET_NEGO_MODE => {
                bufasint = 0;
                if (*d).auto_negotiation {
                    bufasint |= sceInetNDNEGO_AUTO;
                }
                if (*d).configuration & 0x400 != 0 {
                    bufasint |= sceInetNDNEGO_PAUSE;
                }
                if (*d).configuration & 0x100 != 0 {
                    bufasint |= sceInetNDNEGO_TX_FD;
                }
                if (*d).configuration & 0x80 != 0 {
                    bufasint |= sceInetNDNEGO_TX;
                }
                if (*d).configuration & 0x40 != 0 {
                    bufasint |= sceInetNDNEGO_10_FD;
                }
                if (*d).configuration & 0x20 != 0 {
                    bufasint |= sceInetNDNEGO_10;
                }
                tmpoutptr = &bufasint as *const i32 as *const c_void;
            }
            sceInetNDCC_SET_NEGO_MODE => {
                if !in_out_ptr.is_null() && in_out_len == 4 {
                    let mut tmpconfig: u32 = 0;

                    core::ptr::copy_nonoverlapping(
                        in_out_ptr as *const u8,
                        &mut bufasint as *mut i32 as *mut u8,
                        4,
                    );
                    (*d).auto_negotiation = (bufasint as u32 & sceInetNDNEGO_AUTO as u32) != 0;
                    if (bufasint as u32 & sceInetNDNEGO_PAUSE as u32) != 0 {
                        tmpconfig |= 0x400;
                    }
                    if (bufasint as u32 & sceInetNDNEGO_TX_FD as u32) != 0 {
                        tmpconfig |= 0x100;
                    }
                    if (bufasint as u32 & sceInetNDNEGO_TX as u32) != 0 {
                        tmpconfig |= 0x80;
                    }
                    if (bufasint as u32 & sceInetNDNEGO_10_FD as u32) != 0 {
                        tmpconfig |= 0x40;
                    }
                    if (bufasint as u32 & sceInetNDNEGO_10 as u32) != 0 {
                        tmpconfig |= 0x20;
                    }
                    (*d).configuration = tmpconfig;
                    result = 0;
                }
            }
            sceInetNDCC_GET_MULTICAST => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Multicast) as *const c_void
            }
            sceInetNDCC_GET_COLLISIONS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Collisions) as *const c_void
            }
            sceInetNDCC_GET_RX_LENGTH_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Length_Er) as *const c_void
            }
            sceInetNDCC_GET_RX_OVER_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Over_Er) as *const c_void
            }
            sceInetNDCC_GET_RX_CRC_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Crc_Er) as *const c_void
            }
            sceInetNDCC_GET_RX_FRAME_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Frame_Er) as *const c_void
            }
            sceInetNDCC_GET_RX_FIFO_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Fifo_Er) as *const c_void
            }
            sceInetNDCC_GET_RX_MISSED_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Missed_Er) as *const c_void
            }
            sceInetNDCC_GET_TX_ABORTED_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Aborted_Er) as *const c_void
            }
            sceInetNDCC_GET_TX_CARRIER_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Carrier_Er) as *const c_void
            }
            sceInetNDCC_GET_TX_FIFO_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Fifo_Er) as *const c_void
            }
            sceInetNDCC_GET_TX_HEARTBEAT_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Heartbeat_Er) as *const c_void
            }
            sceInetNDCC_GET_TX_WINDOW_ER => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Window_Er) as *const c_void
            }
            sceInetNDCC_GET_RX_PACKETS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Packets) as *const c_void
            }
            sceInetNDCC_GET_TX_PACKETS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Packets) as *const c_void
            }
            sceInetNDCC_GET_RX_BYTES => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Bytes) as *const c_void
            }
            sceInetNDCC_GET_TX_BYTES => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Bytes) as *const c_void
            }
            sceInetNDCC_GET_RX_ERRORS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Errors) as *const c_void
            }
            sceInetNDCC_GET_TX_ERRORS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Errors) as *const c_void
            }
            sceInetNDCC_GET_RX_DROPPED => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Dropped) as *const c_void
            }
            sceInetNDCC_GET_TX_DROPPED => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Dropped) as *const c_void
            }
            sceInetNDCC_GET_RX_BROADCAST_PACKETS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Broadcast_Packets)
                    as *const c_void
            }
            sceInetNDCC_GET_TX_BROADCAST_PACKETS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Broadcast_Packets)
                    as *const c_void
            }
            sceInetNDCC_GET_RX_BROADCAST_BYTES => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Broadcast_Bytes)
                    as *const c_void
            }
            sceInetNDCC_GET_TX_BROADCAST_BYTES => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Broadcast_Bytes)
                    as *const c_void
            }
            sceInetNDCC_GET_RX_MULTICAST_PACKETS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Multicast_Packets)
                    as *const c_void
            }
            sceInetNDCC_GET_TX_MULTICAST_PACKETS => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Multicast_Packets)
                    as *const c_void
            }
            sceInetNDCC_GET_RX_MULTICAST_BYTES => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Rx_Multicast_Bytes)
                    as *const c_void
            }
            sceInetNDCC_GET_TX_MULTICAST_BYTES => {
                tmpoutptr = core::ptr::addr_of!((*d).runtime_stats_netdev.m_Tx_Multicast_Bytes)
                    as *const c_void
            }
            sceInetNDCC_SET_MULTICAST_LIST => {
                result = do_set_multicast_list_helper(in_out_ptr as *mut u8, in_out_len)
            }
            _ => {}
        }

        if !tmpoutptr.is_null() && !in_out_ptr.is_null() && in_out_len == 4 {
            core::ptr::copy_nonoverlapping(tmpoutptr as *const u8, in_out_ptr as *mut u8, 4);
            result = 0;
        }
        result
    }
}

/// `smap_deinit` (`smap.c`, netdev flavor).
#[cfg(feature = "netdev")]
#[inline(never)]
unsafe fn smap_deinit() -> i32 {
    let d = inner();

    if ((*d).smap_driver_starting != 0 || (*d).smap_is_initialized != 0)
        && (*d).net_dev_stop_flag == 0
    {
        sceInetPrintf(b"smap: can't unload (busy)\n\0".as_ptr());
        return 2;
    }
    sceInetUnregisterNetDevice(&mut (*d).devops);
    TerminateThread((*d).intr_handler_thread_id);
    DeleteThread((*d).intr_handler_thread_id);
    DeleteEventFlag((*d).dev9_intr_event_flag);
    if !(*d).packet_to_send.is_null() {
        sceInetFreePkt(&mut (*d).devops, (*d).packet_to_send as *mut SceInetPkt);
    }
    if (*d).enable_link_check_timer != 0 {
        CancelAlarm(timer_cb_ptr(), d as *mut c_void);
    }
    dev9RegisterPreDmaCb(1, None);
    dev9RegisterPostDmaCb(1, None);
    let mut i = 2;
    while i < 7 {
        SpdRegisterIntrHandler(i, None);
        i += 1;
    }
    SpdIntrDisable(DEV9_SMAP_INTR_MASK2 as i32);
    emac3_set32(0x00, 0);
    1
}

// --- setup / init (smap.c smap_init, SetupNetDev modular core) ---

#[inline(never)]
fn setup_net_dev() -> i32 {
    unsafe {
        let d = inner();
        #[cfg(feature = "netdev")]
        {
            (*d).devops.module_name = b"smap\0".as_ptr();
            (*d).devops.vendor_name = b"SCE\0".as_ptr();
            (*d).devops.device_name = b"Ethernet (Network Adaptor)\0".as_ptr();
            (*d).devops.bus_type = sceInetBus_NIC;
            (*d).devops.prot_ver = sceInetDevProtVer;
            (*d).devops.flags = sceInetDevF_ARP | sceInetDevF_Multicast | sceInetDevF_NIC;
            (*d).devops.start = Some(smap_start_netdev);
            (*d).devops.stop = Some(smap_stop_netdev);
            (*d).devops.xmit = Some(smap_xmit_netdev);
            (*d).devops.impl_ver = 0;
            (*d).devops.priv_ = d as *mut c_void;
            (*d).devops.control = Some(smap_ioctl_netdev);
            (*d).devops.mtu = 1500;
            let mac_hi = emac3_get32(0x1C);
            let mac_lo = emac3_get32(0x20);
            (*d).devops.hw_addr[0] = (mac_hi >> 8) as u8;
            (*d).devops.hw_addr[1] = mac_hi as u8;
            (*d).devops.hw_addr[2] = (mac_lo >> 24) as u8;
            (*d).devops.hw_addr[3] = (mac_lo >> 16) as u8;
            (*d).devops.hw_addr[4] = (mac_lo >> 8) as u8;
            (*d).devops.hw_addr[5] = mac_lo as u8;
        }
        let ev = IopEvent {
            attr: 0,
            option: 0,
            bits: 0,
        };
        (*d).dev9_intr_event_flag = CreateEventFlag(core::ptr::addr_of!(ev) as *const c_void);
        if (*d).dev9_intr_event_flag < 0 {
            return -6;
        }
        let param = IopThread {
            attr: 0x0200_0000,
            option: 0,
            func: intr_handler_thread as *const c_void,
            stack_size: 0x1000,
            priority: (*d).thread_priority as u32,
        };
        (*d).intr_handler_thread_id =
            CreateThread(&param as *const IopThread as *mut c_void);
        if (*d).intr_handler_thread_id < 0 {
            DeleteEventFlag((*d).dev9_intr_event_flag);
            return (*d).intr_handler_thread_id;
        }
        let r = StartThread(
            (*d).intr_handler_thread_id,
            core::ptr::addr_of_mut!(*d) as *mut c_void,
        );
        if r < 0 {
            DeleteThread((*d).intr_handler_thread_id);
            DeleteEventFlag((*d).dev9_intr_event_flag);
            return r;
        }
        // upstream registers the network interface after the
        // interrupt thread is running (smap.c, BUILDING_SMAP_NETMAN).
        #[cfg(feature = "netdev")]
        {
            let r = sceInetRegisterNetDevice(&mut (*d).devops);
            if r < 0 {
                sceInetPrintf(b"smap: sceInetRegisterNetDevice -> %d\n\0".as_ptr(), r);
                TerminateThread((*d).intr_handler_thread_id);
                DeleteThread((*d).intr_handler_thread_id);
                DeleteEventFlag((*d).dev9_intr_event_flag);
                return -6;
            }
        }
        #[cfg(feature = "netman")]
        {
            (*d).netif_id = NetManRegisterNetIF(netman_netif_ptr() as *const c_void);
            if (*d).netif_id < 0 {
                TerminateThread((*d).intr_handler_thread_id);
                DeleteThread((*d).intr_handler_thread_id);
                DeleteEventFlag((*d).dev9_intr_event_flag);
                return -6;
            }
        }
    }
    0
}

/// `struct NetManNetIF` (netman.h) for the netman flavor.
#[cfg(feature = "netman")]
#[repr(C)]
struct NetManNetIF {
    /// Interface name (NUL-padded to 16 bytes).
    name: [u8; 16],
    /// Flags.
    flags: u16,
    /// netMan-assigned id.
    id: i16,
    /// init callback.
    init: extern "C" fn() -> i32,
    /// deinit callback.
    deinit: extern "C" fn(),
    /// xmit callback.
    xmit: extern "C" fn(),
    /// ioctl callback.
    ioctl: extern "C" fn(u32, *mut c_void, u32, *mut c_void, u32) -> i32,
    /// Event flag id.
    event_flag_id: i32,
}

#[cfg(feature = "netman")]
static mut NETMAN_NETIF: NetManNetIF = NetManNetIF {
    name: *b"SMAP\0\0\0\0\0\0\0\0\0\0\0\0",
    flags: 0,
    id: 0,
    init: smap_start,
    deinit: smap_stop,
    xmit: SMAPXmit,
    ioctl: smap_ioctl_netman,
    event_flag_id: 0,
};

/// `black_box` accessor: the struct address must be materialized
/// with a single HI/LO pair for srxfixup IRX1.
#[cfg(feature = "netman")]
#[inline(never)]
fn netman_netif_ptr() -> *mut NetManNetIF {
    core::hint::black_box(core::ptr::addr_of_mut!(NETMAN_NETIF))
}

/// `SMAPGetLinkStatus` (smap.c, netman flavor).
#[cfg(feature = "netman")]
#[inline(never)]
fn smap_get_link_status() -> i32 {
    unsafe {
        let d = inner();
        if (*d).smap_is_initialized != 0 && (*d).link_status != 0 {
            return 1;
        }
    }
    0
}

/// `SMAPGetLinkMode` (smap.c, netman flavor).
#[cfg(feature = "netman")]
#[inline(never)]
fn smap_get_link_mode() -> i32 {
    unsafe {
        let d = inner();
        let mut result = -1;
        if (*d).smap_is_initialized != 0 && (*d).link_status != 0 {
            let value = (*d).link_mode;
            if value & 0x08 != 0 {
                result = 2; // NETMAN_NETIF_ETH_LINK_MODE_100M_FDX
            }
            if value & 0x04 != 0 {
                result = 3; // 100M_HDX
            }
            if value & 0x02 != 0 {
                result = 0; // 10M_FDX
            }
            if value & 0x01 != 0 {
                result = 1; // 10M_HDX
            }
            if value & 0x40 == 0 {
                result |= NETMAN_NETIF_ETH_LINK_DISABLE_PAUSE;
            }
        }
        result
    }
}

/// `SMAPSetLinkMode` (smap.c, netman flavor).
#[cfg(feature = "netman")]
#[inline(never)]
fn smap_set_link_mode(mode: i32) -> i32 {
    unsafe {
        let d = inner();
        let mut result;
        if (*d).smap_is_initialized != 0 {
            let base_mode = mode & !NETMAN_NETIF_ETH_LINK_DISABLE_PAUSE;
            if base_mode != 0 {
                (*d).auto_negotiation = false;
                match base_mode {
                    0x10 => {
                        (*d).configuration = 0x020;
                        result = 0;
                    }
                    0x20 => {
                        (*d).configuration = 0x040;
                        result = 0;
                    }
                    0x08 => {
                        (*d).configuration = 0x080;
                        result = 0;
                    }
                    0x04 => {
                        (*d).configuration = 0x100;
                        result = 0;
                    }
                    _ => result = -1,
                }
            } else {
                // NETMAN_NETIF_ETH_LINK_MODE_AUTO (0).
                (*d).configuration = 0x1E0;
                (*d).auto_negotiation = true;
                result = 0;
            }
            if result == 0 {
                if mode & NETMAN_NETIF_ETH_LINK_DISABLE_PAUSE == 0 {
                    (*d).configuration |= 0x400;
                }
                SetEventFlag((*d).dev9_intr_event_flag, SMAP_EVENT_STOP | SMAP_EVENT_START);
                (*d).net_dev_stop_flag = 1;
            }
        } else {
            result = -6; // -ENXIO
        }
        result
    }
}

/// `SMAPIoctl` transliteration for the netman flavor (smap.c).
#[cfg(feature = "netman")]
#[inline(never)]
extern "C" fn smap_ioctl_netman(
    command: u32,
    args: *mut c_void,
    _args_len: u32,
    output: *mut c_void,
    _length: u32,
) -> i32 {
    unsafe {
        let d = inner();
        match command {
            // NETMAN_NETIF_IOCTL_ETH_GET_MAC: 6 bytes of MAC.
            0x1000 => SMAPGetMACAddress(output as *mut u8),
            // ETH_GET_LINK_MODE.
            0x1001 => smap_get_link_mode(),
            // ETH_GET_RX_EOVERRUN_CNT.
            0x1002 => (*d).runtime_stats.rx_frame_overrun_count as i32,
            // ETH_GET_RX_EBADLEN_CNT.
            0x1003 => (*d).runtime_stats.rx_frame_bad_length_count as i32,
            // ETH_GET_RX_EBADFCS_CNT.
            0x1004 => (*d).runtime_stats.rx_frame_bad_fcs_count as i32,
            // ETH_GET_RX_EBADALIGN_CNT.
            0x1005 => (*d).runtime_stats.rx_frame_bad_alignment_count as i32,
            // ETH_GET_TX_ELOSSCR_CNT.
            0x1006 => (*d).runtime_stats.tx_frame_loss_cr_count as i32,
            // ETH_GET_TX_EEDEFER_CNT.
            0x1007 => (*d).runtime_stats.tx_frame_edefer_count as i32,
            // ETH_GET_TX_ECOLL_CNT.
            0x1008 => (*d).runtime_stats.tx_frame_collision_count as i32,
            // ETH_GET_TX_EUNDERRUN_CNT.
            0x1009 => (*d).runtime_stats.tx_frame_underrun_count as i32,
            // ETH_GET_STATUS: struct NetManEthStatus { u8 LinkStatus,
            // u8 LinkMode; NetManEthRuntimeStats stats; }.
            0x100A => {
                let out = output as *mut u8;
                if out.is_null() {
                    -1
                } else {
                    *out = smap_get_link_status() as u8;
                    *out.add(1) = smap_get_link_mode() as u8;
                    let st = out.add(2) as *mut RuntimeStats;
                    core::ptr::write_volatile(st, core::ptr::read_volatile(core::ptr::addr_of!((*d).runtime_stats)));
                    0
                }
            }
            // ETH_SET_LINK_MODE (input = int mode).
            0x100B => {
                if args.is_null() {
                    -1
                } else {
                    smap_set_link_mode(*(args as *const i32))
                }
            }
            // GET_LINK_STATUS.
            0x3000 => smap_get_link_status(),
            // GET_TX_DROPPED_COUNT.
            0x3001 => (*d).runtime_stats.tx_dropped_frame_count as i32,
            // GET_RX_DROPPED_COUNT.
            0x3002 => (*d).runtime_stats.rx_dropped_frame_count as i32,
            _ => -1,
        }
    }
}


#[inline(never)]
fn str_eq(a: *const u8, b: &[u8]) -> bool {
    unsafe {
        let mut i = 0;
        loop {
            let ca = *a.add(i);
            let cb = if i < b.len() { b[i] } else { 0 };
            if ca != cb {
                return false;
            }
            if ca == 0 {
                return true;
            }
            i += 1;
        }
    }
}

#[inline(always)]
fn is_digit(c: u8) -> bool {
    c >= b'0' && c <= b'9'
}

#[inline(never)]
fn parse_configuration(cmd: *const u8, out: *mut u32) -> i32 {
    unsafe {
        let mut digit_start = cmd;
        let mut base: u32 = 10;
        if *cmd == b'0' {
            if *cmd.add(1) != 0 {
                if *cmd.add(1) == b'x' {
                    digit_start = digit_start.add(2);
                    base = 16;
                } else {
                    digit_start = digit_start.add(1);
                }
            }
        }
        if *digit_start == 0 {
            return -1;
        }
        let mut result = 0u32;
        let mut p = digit_start;
        loop {
            let character = *p;
            if character == 0 {
                break;
            }
            let value = if character.wrapping_sub(b'0') < 10 {
                (character - b'0') as u32
            } else if character.wrapping_sub(b'a') < 6 {
                (character - b'a') as u32 + 10
            } else {
                return -1;
            };
            let value = value;
            if value >= base {
                return -1;
            }
            result = result * base + value;
            p = p.add(1);
        }
        *out = result;
    }
    0
}

#[inline(never)]
fn smap_init() -> i32 {
    unsafe {
        let d = inner();
        (*d).link_status = 0xFF; // -1 as u8 (upstream sets -1)
        if sr16(0x04) & 0x0001 == 0 {
            // SPD_CAPS_SMAP
            return -1;
        }
        if sr16(0x02) < 0x11 {
            return -6;
        }
        SpdIntrDisable(DEV9_SMAP_ALL_INTR_MASK as i32);
        smap_w8(0xF00, 1);
        let mut i = 9;
        loop {
            if smap_r8(0xF00) & 1 == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return -2;
            }
            DelayThread(1000);
        }
        smap_w8(0xF30, 1);
        let mut i = 9;
        loop {
            if smap_r8(0xF30) & 1 == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return -3;
            }
            DelayThread(1000);
        }
        emac3_set32(0x00, 1 << 29);
        let mut i = 9;
        loop {
            if emac3_get32(0x00) & (1 << 29) == 0 {
                break;
            }
            i -= 1;
            if i <= 0 {
                return -4;
            }
            DelayThread(1000);
        }
        smap_w8(0x02, 0); // BD_MODE = 0 (little endian default)
        let mut j = 0;
        while j < SMAP_BD_MAX_ENTRY {
            let bd = tx_bd(j);
            (*bd).ctrl_stat = 0;
            (*bd).reserved = 0;
            (*bd).length = 0;
            (*bd).pointer = 0;
            j += 1;
        }
        let mut j = 0;
        while j < SMAP_BD_MAX_ENTRY {
            let bd = rx_bd(j);
            (*bd).ctrl_stat = SMAP_BD_RX_EMPTY;
            (*bd).reserved = 0;
            (*bd).length = 0;
            (*bd).pointer = 0;
            j += 1;
        }
        smap_w16(0x28, DEV9_SMAP_ALL_INTR_MASK as u16);
        let mut eeprom_data = [0u16; 4];
        let result = SpdGetEthernetID(eeprom_data.as_mut_ptr());
        if result < 0 {
            return if result == -1 { -7 } else { -4 };
        }
        let checksum16: u16 = eeprom_data[0]
            .wrapping_add(eeprom_data[1])
            .wrapping_add(eeprom_data[2]);
        if eeprom_data[0] == 0 && eeprom_data[1] == 0 && eeprom_data[2] == 0 {
            return -5;
        }
        if checksum16 != eeprom_data[3] {
            return -5;
        }
        emac3_set32(
            0x04,
            (1u32 << 31) | (1u32 << 24) | (1u32 << 22) | (2u32 << 20) | (1u32 << 18)
                | (1u32 << 15),
        );
        emac3_set32(0x0C, (7u32 << 27) | (15u32 << 16));
        emac3_set32(
            0x10,
            (1u32 << 31) | (1u32 << 30) | (1u32 << 22) | (1u32 << 20) | (1u32 << 19),
        );
        emac3_set32(0x14, (1u32 << 6) | (1u32 << 7) | (1u32 << 8));
        emac3_set32(0x18, (1u32 << 6) | (1u32 << 7) | (1u32 << 8));
        let mac_hi = ((eeprom_data[0] >> 8) | (eeprom_data[0] << 8)) as u32;
        emac3_set32(0x1C, mac_hi);
        let mac_lo_hi = ((eeprom_data[1] >> 8) | (eeprom_data[1] << 8)) as u32;
        let mac_lo_lo = ((eeprom_data[2] >> 8) | (eeprom_data[2] << 8)) as u32;
        emac3_set32(0x20, (mac_lo_hi << 16) | mac_lo_lo);
        emac3_set32(0x2C, 0xFFFF);
        emac3_set32(0x40, 0);
        emac3_set32(0x44, 0);
        emac3_set32(0x48, 0);
        emac3_set32(0x4C, 0);
        emac3_set32(0x58, 4);
        emac3_set32(0x60, 12u32 << 27);
        emac3_set32(0x64, (16u32 << 23) | (128u32 << 7));
        let mut i = 2;
        while i < 7 {
            SpdRegisterIntrHandler(i, Some(dev9_intr_cb_ptr()));
            i += 1;
        }
        dev9RegisterPreDmaCb(1, Some(dev9_pre_dma_cb));
        dev9RegisterPostDmaCb(1, Some(dev9_post_dma_cb));
        setup_net_dev()
    }
}

// --- modular export table ---

static mut EXPORT_TABLE: ExportTable = ExportTable {
    version: 1,
    get_mac_address: SMAPGetMACAddress,
    xmit: SMAPXmit,
    output_debug_information: output_debug_information,
    register_hook: SMapRegisterHook,
    rx_bd_index_ptr: core::ptr::null_mut(),
    runtime_stats_ptr: core::ptr::null_mut(),
};

/// `SmapModularGetExportTable` (smapmodu ordinal 4).
#[no_mangle]
pub extern "C" fn SmapModularGetExportTable() -> *const ExportTable {
    unsafe {
        let d = inner();
        let t = core::ptr::addr_of_mut!(EXPORT_TABLE);
        (*t).rx_bd_index_ptr = core::ptr::addr_of_mut!((*d).rx_bd_index);
        (*t).runtime_stats_ptr = core::ptr::addr_of_mut!((*d).runtime_stats);
        t as *const ExportTable
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

#[cfg(not(any(feature = "netman", feature = "netdev")))]
extern "C" {
    /// `smapmodu` v1.1 export table (defined in asm below).
    static _exp_smapmodu: IrxExportTable;
}
#[cfg(any(feature = "netman", feature = "netdev"))]
extern "C" {
    /// `smap` v1.1 export table (defined in asm below).
    static _exp_smap: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    #[cfg(any(feature = "netman", feature = "netdev"))]
    unsafe {
        return core::hint::black_box(core::ptr::addr_of!(_exp_smap));
    }
    #[cfg(not(any(feature = "netman", feature = "netdev")))]
    unsafe {
        core::hint::black_box(core::ptr::addr_of!(_exp_smapmodu))
    }
}

/// Module entry (upstream modular `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    unsafe {
        let d = inner();
        #[cfg(feature = "netdev")]
        if argc < 0 {
            let result = smap_deinit();
            if result == MODULE_NO_RESIDENT_END {
                ReleaseLibraryEntries(exp_ptr());
            }
            return result;
        }
        // argument parsing (smap_init upstream handles argv in
        // NETMAN/NETDEV flavors by skipping argv[0]; modular
        // passes argc/argv through smap_init's own loop which
        // starts at argv[0]... upstream modular _start calls
        // smap_init(argc, argv) with full argv; smap_init's
        // loop starts at argv[0] for modular. We parse from
        // index 1 to stay safe with the module name.)
        let mut ac = argc;
        let mut av = argv as *const *const u8;
        ac -= 1;
        av = av.add(1);
        while ac > 0 {
            let a = *av;
            if a.is_null() {
                break;
            }
            if str_eq(a, b"-verbose") {
                (*d).verbose = true;
            } else if str_eq(a, b"-auto") {
                (*d).auto_negotiation = true;
            } else if str_eq(a, b"-no_auto") {
                (*d).auto_negotiation = false;
            } else if str_eq(a, b"-strap") {
                (*d).pin_strap = true;
            } else if str_eq(a, b"-no_strap") {
                (*d).pin_strap = false;
            } else {
                // thpri=/thstack=/conf handled minimally:
                // numeric configuration words are accepted.
                let mut conf: u32 = 0;
                if parse_configuration(a, &mut conf) == 0 {
                    (*d).configuration = conf;
                }
            }
            ac -= 1;
            av = av.add(1);
        }
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if smap_init() < 0 {
            return MODULE_NO_RESIDENT_END;
        }
        #[cfg(not(feature = "netdev"))]
        smap_start();
        MODULE_RESIDENT_END
    }
}

// smap v1.1 export table (upstream exports.tab, netman/netdev
// flavors: four _retonly slots, no real exports).
#[cfg(any(feature = "netman", feature = "netdev"))]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_smap\n",
    "_exp_smap:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"smap\\0\0\0\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);

// smapmodu v1.1 export table (upstream exports.tab modular).
#[cfg(not(any(feature = "netman", feature = "netdev")))]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_smapmodu\n",
    "_exp_smapmodu:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"smapmodu\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word SmapModularGetExportTable\n",
    ".word 0\n",
);
