//! `INET_AN986_driver` IOP module (ps2sdk `iop/network/an986`
//! port; default flavor IRX v1.75, `uepcb` feature = the
//! arcade System246 UE-PCB flavor v1.80): ADMtek Pegasus /
//! Pegasus II USB-Ethernet adapter driver.
//!
//! Registers a usbd LDD named `an986`; on probe match it
//! allocates the per-device private block through
//! `sceInetAllocMem`, spawns the worker thread that programs
//! the chip (EEPROM MAC read, PHY negotiation, GPIO), and
//! registers a `sceInetDevOps` device with the netdev
//! provider (our `prussia_iop_netman` netdev table) with
//! start/stop/xmit/control callbacks. Bulk-IN completions
//! validate the Pegasus status byte(s), account counters,
//! enqueue packets to the protocol stack and signal
//! `sceInetDevEFP_Recv`; the worker thread polls PHY/link
//! state on an alarm cadence. Argument parsing
//! (`-verbose`, `-list`, `-p`/`-P vidpid`, `thpri=`,
//! `thstack=`, `AUTOLOAD`/`TESTLOAD`) follows upstream,
//! including the packed `_start` return codes.
//!
//! Transliterated from ps2sdk `an986.c` (Academic Free
//! License 2.0), including upstream quirks (the `+2` packet
//! prefix handling on Standard vs UEPCB framing, the extra
//! `block.count--` style counter handling in the tx path is
//! NOT present here — counters follow the source exactly).
//! Deviations (documented): `sceInetAllocMem` is implemented
//! for real in our netdev provider (ps2sdk's stub returns
//! NULL, which would fail every attach); the private block
//! is zero-initialized by the provider allocator wrapper;
//! frame pointers are raw-pointer indexed instead of
//! bounds-checked.
//!
//! Runtime needs a real Pegasus AN986-class USB-Ethernet
//! adapter plus an LWIP/tcpip stack on top of netdev to move
//! frames (Prussia's ps2ips stack talks to SMAP directly);
//! registration/queue behavior is load-verified only.
//!
//! Build (from this directory): `cargo build --release`
//! (default) or `cargo build --release --features uepcb`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::eventflag::EventFlagConfig;
use prussia_iop_kernel::imports::{
    CancelAlarm, CpuResumeIntr, CpuSuspendIntr, CreateEventFlag, CreateThread, DelayThread,
    DeleteEventFlag, DeleteThread, RegisterLibraryEntries, ReleaseLibraryEntries, SetAlarm,
    SetEventFlag, StartThread, SysClock, TerminateThread, USec2SysClock, WaitEventFlag,
};
use prussia_iop_kernel::thread::{IopThread, Thread};
use prussia_iop_rt::imports::{
    printf, sceInetAllocMem, sceInetAllocPkt, sceInetFreeMem, sceInetFreePkt, sceInetPktDeQ,
    sceInetPktEnQ, sceInetRegisterNetDevice, sceInetUnregisterNetDevice,
    sceUsbdGetDeviceLocation, sceUsbdGetPrivateData, sceUsbdOpenPipe, sceUsbdOpenPipeAligned,
    sceUsbdRegisterLdd, sceUsbdScanStaticDescriptor, sceUsbdSetPrivateData, sceUsbdTransferPipe,
    sceUsbdUnregisterLdd, LddOps, SceInetDevOps, SceInetPkt, UsbConfigDescriptor,
    UsbDeviceDescriptor, UsbDeviceRequest, UsbEndpointDescriptor, UsbInterfaceDescriptor,
    UsbdDoneCallback,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

#[cfg(feature = "uepcb")]
irx_id!("INET_AN986_driver", 1, 80);
#[cfg(not(feature = "uepcb"))]
irx_id!("INET_AN986_driver", 1, 75);

const KE_ILLEGAL_PRIORITY: i32 = -400;
const DT_DEVICE: u8 = 1;
const DT_CONFIG: u8 = 2;
const DT_STRING: u8 = 3;
const DT_INTERFACE: u8 = 4;
const DT_ENDPOINT: u8 = 5;
const USB_DIR_IN: u8 = 0x80;
const REQ_SET_CONFIGURATION: u8 = 9;
const USB_RC_IOREQ: i32 = 0x112;
const XFER_BULK: u8 = 2;
const XFER_INT: u8 = 3;
const EFP_START_DONE: u32 = 0x0000_0001;
const EFP_PLUG_OUT: u32 = 0x0000_0002;
const EFP_RECV: u32 = 0x0000_0004;

macro_rules! vprintf {
    ($($arg:tt)*) => {
        if idata_verbose() != 0 {
            unsafe { printf($($arg)*) };
        }
    };
}

/// `struct an986_priv` (size ~900 bytes; allocated via
/// `sceInetAllocMem` at runtime).
#[repr(C)]
struct An986Priv {
    magic_cur: i32,
    is_pegasus2: i32,
    thid: i32,
    efid: i32,
    cfgval: i32,
    ef_wait_retval: i32,
    done_related: i32,
    ctrl_pipe: i32,
    bulk_in_pipe: i32,
    bulk_out_pipe: i32,
    int_in_pipe: i32,
    usb_xfer_buf: [u8; 0x10C],
    devops: SceInetDevOps,
    hwaddr_tmp: [u8; 8],
    val_for_inet_stop: i32,
    start_stop_flag: i32,
    val_for_inet_start: i32,
    timer_active: i32,
    sysclk: SysClock,
    link_status: i32,
    nego_status: i32,
    val_for_alarm_cb: i32,
    usb_ctrl_buf: [u16; 2],
    cnt_for_bulk_xfer: i32,
    rx_packets: i32,
    tx_packets: i32,
    rx_bytes: i32,
    tx_bytes: i32,
    rx_errors: i32,
    tx_errors: i32,
    rx_dropped: i32,
    tx_dropped: i32,
    multicast: i32,
    collisions: i32,
    err_rx_length: i32,
    err_rx_over: i32,
    err_rx_crc: i32,
    err_rx_frame: i32,
    err_rx_fifo: i32,
    err_rx_missed: i32,
    err_tx_aborted: i32,
    err_tx_carrier: i32,
    err_tx_fifo: i32,
    err_tx_heartbeat: i32,
    err_tx_window: i32,
}

/// `struct an986_devinfo`.
#[repr(C)]
struct DevInfo {
    chip: u8,
    vendor_id: i32,
    vendor_name: &'static [u8],
    product_id: i32,
    product_name: &'static [u8],
}

#[cfg(feature = "uepcb")]
const DEVINFO: &[DevInfo] = &[
    DevInfo {
        chip: b'P',
        vendor_id: 0x07a6,
        vendor_name: b"ADMtek\0",
        product_id: 0x8513,
        product_name: b"PegasusIII\0",
    },
    DevInfo {
        chip: b'P',
        vendor_id: 0x0b9a,
        vendor_name: b"namco\0",
        product_id: 0x0500,
        product_name: b"System246 UE PCB\0",
    },
];
#[cfg(not(feature = "uepcb"))]
const DEVINFO: &[DevInfo] = &[
    DevInfo { chip: b'k', vendor_id: 0x03e8, vendor_name: b"AOX\0", product_id: 0x0008, product_name: b"101\0" },
    DevInfo { chip: b'p', vendor_id: 0x0411, vendor_name: b"Melco\0", product_id: 0x0001, product_name: b"LUA-TX\0" },
    DevInfo { chip: b'p', vendor_id: 0x0411, vendor_name: b"Melco\0", product_id: 0x0005, product_name: b"LUA-TX\0" },
    DevInfo { chip: b'P', vendor_id: 0x0411, vendor_name: b"Melco\0", product_id: 0x0009, product_name: b"LUA2-TX\0" },
    DevInfo { chip: b'-', vendor_id: 0x0411, vendor_name: b"Melco\0", product_id: 0x0012, product_name: b"LUA-KTX\0" },
    DevInfo { chip: b'-', vendor_id: 0x0423, vendor_name: b"CATC\0", product_id: 0x000a, product_name: b"NetMate\0" },
    DevInfo { chip: b'-', vendor_id: 0x0423, vendor_name: b"CATC\0", product_id: 0x000c, product_name: b"NetMate2\0" },
    DevInfo { chip: b'k', vendor_id: 0x04bb, vendor_name: b"I-O Data\0", product_id: 0x0901, product_name: b"ET/T\0" },
    DevInfo { chip: b'p', vendor_id: 0x04bb, vendor_name: b"I-O Data\0", product_id: 0x0904, product_name: b"ET/TX\0" },
    DevInfo { chip: b'k', vendor_id: 0x0506, vendor_name: b"3Com\0", product_id: 0x03e8, product_name: b"3C19250\0" },
    DevInfo { chip: b'k', vendor_id: 0x0557, vendor_name: b"ATEN\0", product_id: 0x2002, product_name: b"UC-10T\0" },
    DevInfo { chip: b'k', vendor_id: 0x0557, vendor_name: b"ATEN\0", product_id: 0x4000, product_name: b"DSB-650\0" },
    DevInfo { chip: b'k', vendor_id: 0x0565, vendor_name: b"Peracom\0", product_id: 0x0002, product_name: b"Enet\0" },
    DevInfo { chip: b'k', vendor_id: 0x0565, vendor_name: b"Peracom\0", product_id: 0x0005, product_name: b"Enet2\0" },
    DevInfo { chip: b'k', vendor_id: 0x056e, vendor_name: b"Elecom\0", product_id: 0x4000, product_name: b"LD-USB/T\0" },
    DevInfo { chip: b'p', vendor_id: 0x056e, vendor_name: b"Elecom\0", product_id: 0x4002, product_name: b"LD-USB/TX\0" },
    DevInfo { chip: b'P', vendor_id: 0x056e, vendor_name: b"Elecom\0", product_id: 0x4005, product_name: b"LD-USBL/TX\0" },
    DevInfo { chip: b'k', vendor_id: 0x05e9, vendor_name: b"KLSI\0", product_id: 0x0008, product_name: b"KL5KUSB101B\0" },
    DevInfo { chip: b'p', vendor_id: 0x05e9, vendor_name: b"KLSI\0", product_id: 0x0009, product_name: b"Pegasus\0" },
    DevInfo { chip: b'k', vendor_id: 0x066b, vendor_name: b"Linksys\0", product_id: 0x2202, product_name: b"USB10T\0" },
    DevInfo { chip: b'p', vendor_id: 0x066b, vendor_name: b"Linksys\0", product_id: 0x2203, product_name: b"USB100TX\0" },
    DevInfo { chip: b'p', vendor_id: 0x066b, vendor_name: b"Linksys\0", product_id: 0x2204, product_name: b"USB100TX\0" },
    DevInfo { chip: b'p', vendor_id: 0x066b, vendor_name: b"Linksys\0", product_id: 0x2206, product_name: b"USB\0" },
    DevInfo { chip: b'P', vendor_id: 0x066b, vendor_name: b"Linksys\0", product_id: 0x400b, product_name: b"USB100TX B\0" },
    DevInfo { chip: b'k', vendor_id: 0x06e1, vendor_name: b"ADS\0", product_id: 0x0008, product_name: b"USBS-10B\0" },
    DevInfo { chip: b'k', vendor_id: 0x0707, vendor_name: b"SMC\0", product_id: 0x0100, product_name: b"2202\0" },
    DevInfo { chip: b'p', vendor_id: 0x0707, vendor_name: b"SMC\0", product_id: 0x0200, product_name: b"2202\0" },
    DevInfo { chip: b'p', vendor_id: 0x07a6, vendor_name: b"ADMtek\0", product_id: 0x0986, product_name: b"Pegasus\0" },
    DevInfo { chip: b'P', vendor_id: 0x07a6, vendor_name: b"ADMtek\0", product_id: 0x8511, product_name: b"PegasusII\0" },
    DevInfo { chip: b'k', vendor_id: 0x07aa, vendor_name: b"Corega\0", product_id: 0x0001, product_name: b"USB-T\0" },
    DevInfo { chip: b'p', vendor_id: 0x07aa, vendor_name: b"Corega\0", product_id: 0x0004, product_name: b"USB-TX\0" },
    DevInfo { chip: b'P', vendor_id: 0x07aa, vendor_name: b"Corega\0", product_id: 0x000d, product_name: b"USB-TXS\0" },
    DevInfo { chip: b'p', vendor_id: 0x07b8, vendor_name: b"D-Link\0", product_id: 0xabc1, product_name: b"DU-E10\0" },
    DevInfo { chip: b'k', vendor_id: 0x07b8, vendor_name: b"D-Link\0", product_id: 0x4000, product_name: b"DU-E10\0" },
    DevInfo { chip: b'p', vendor_id: 0x07b8, vendor_name: b"D-Link\0", product_id: 0x4002, product_name: b"DU-E100\0" },
    DevInfo { chip: b'P', vendor_id: 0x07b8, vendor_name: b"D-Link\0", product_id: 0x4102, product_name: b"DU-E100 B1\0" },
    DevInfo { chip: b'p', vendor_id: 0x083a, vendor_name: b"Accton\0", product_id: 0x1046, product_name: b"USB10/100\0" },
    DevInfo { chip: b'k', vendor_id: 0x0846, vendor_name: b"NetGear\0", product_id: 0x1001, product_name: b"EA101\0" },
    DevInfo { chip: b'p', vendor_id: 0x08dd, vendor_name: b"Billionton\0", product_id: 0x0986, product_name: b"USB100N\0" },
    DevInfo { chip: b'p', vendor_id: 0x08dd, vendor_name: b"Billionton\0", product_id: 0x0987, product_name: b"USBLP-100\0" },
    DevInfo { chip: b'p', vendor_id: 0x08dd, vendor_name: b"Billionton\0", product_id: 0x0988, product_name: b"USBEL-100\0" },
    DevInfo { chip: b'P', vendor_id: 0x08dd, vendor_name: b"Billionton\0", product_id: 0x8511, product_name: b"USBE-100\0" },
    DevInfo { chip: b'k', vendor_id: 0x13d2, vendor_name: b"Shark\0", product_id: 0x0400, product_name: b"Pocket\0" },
    DevInfo { chip: b'-', vendor_id: 0x1485, vendor_name: b"PSION DACOM\0", product_id: 0x0002, product_name: b"Gold Port\0" },
    DevInfo { chip: b'p', vendor_id: 0x15e8, vendor_name: b"SOHOware\0", product_id: 0x9100, product_name: b"NUB100\0" },
    DevInfo { chip: b'k', vendor_id: 0x1645, vendor_name: b"Entrega\0", product_id: 0x0005, product_name: b"E45\0" },
    DevInfo { chip: b'k', vendor_id: 0x2001, vendor_name: b"D-Link\0", product_id: 0x4000, product_name: b"DSB-650C\0" },
    DevInfo { chip: b'p', vendor_id: 0x2001, vendor_name: b"D-Link\0", product_id: 0x4001, product_name: b"DSB-650TX\0" },
    DevInfo { chip: b'p', vendor_id: 0x2001, vendor_name: b"D-Link\0", product_id: 0x4002, product_name: b"DSB-650TX\0" },
    DevInfo { chip: b'p', vendor_id: 0x2001, vendor_name: b"D-Link\0", product_id: 0x4003, product_name: b"DSB-650TX-PNA\0" },
    DevInfo { chip: b'P', vendor_id: 0x2001, vendor_name: b"D-Link\0", product_id: 0x400b, product_name: b"DSB-650TX B1\0" },
    DevInfo { chip: b'p', vendor_id: 0x2001, vendor_name: b"D-Link\0", product_id: 0xabc1, product_name: b"DSB-650\0" },
];

#[cfg(not(feature = "uepcb"))]
const VERSION_STR: &[u8] = b"Version 1.75.0\0";

/// `struct an986_idata`.
#[repr(C)]
struct An986Idata {
    ldd: LddOps,
    thpri: i32,
    thstack: i32,
    magic_count: i32,
    verbose: i32,
    resident_flag: i32,
    load_mode: i32,
}

static mut IDATA: An986Idata = An986Idata {
    ldd: LddOps {
        next: core::ptr::null_mut(),
        prev: core::ptr::null_mut(),
        name: core::ptr::null(),
        probe: None,
        connect: None,
        disconnect: None,
        reserved1: 0,
        reserved2: 0,
        reserved3: 0,
        reserved4: 0,
        reserved5: 0,
        gp: core::ptr::null_mut(),
    },
    thpri: 0,
    thstack: 0,
    magic_count: 0,
    verbose: 0,
    resident_flag: 0,
    load_mode: 0,
};

static mut CUSTOM_DEVINFO: DevInfo = DevInfo {
    chip: b'-',
    vendor_id: 0,
    vendor_name: b"Unknown\0",
    product_id: 0,
    product_name: b"Unknown\0",
};

#[inline(never)]
fn idata() -> *mut An986Idata {
    core::hint::black_box(core::ptr::addr_of_mut!(IDATA))
}

#[inline(never)]
fn idata_verbose() -> i32 {
    unsafe { (*idata()).verbose }
}

#[inline(never)]
fn custom_devinfo() -> *mut DevInfo {
    core::hint::black_box(core::ptr::addr_of_mut!(CUSTOM_DEVINFO))
}

// Single-site format helpers: a literal materialized at two
// sites of one function emits two `lui` for one symbol and
// breaks srxfixup HI16/LO16 pairing (see hdck notes).
#[inline(never)]
fn msg_iface_prefix() -> *const u8 {
    core::hint::black_box(b"%s: \0".as_ptr())
}

#[inline(never)]
fn msg_nl() -> *const u8 {
    core::hint::black_box(b"\n\0".as_ptr())
}

#[inline(never)]
fn msg_an986_name() -> *const u8 {
    core::hint::black_box(b"an986\0".as_ptr())
}

#[inline(never)]
fn msg_100btx() -> *const u8 {
    core::hint::black_box(b"100BaseTX\0".as_ptr())
}

#[inline(never)]
fn msg_10bt() -> *const u8 {
    core::hint::black_box(b"10BaseT\0".as_ptr())
}

#[inline(never)]
fn msg_full() -> *const u8 {
    core::hint::black_box(b"Full\0".as_ptr())
}

#[inline(never)]
fn msg_half() -> *const u8 {
    core::hint::black_box(b"Half\0".as_ptr())
}

#[cfg(feature = "uepcb")]
#[inline(never)]
fn msg_eeprom_line() -> *const u8 {
    core::hint::black_box(b"%d %x %x\n\0".as_ptr())
}

#[inline(never)]
fn xfer_buf(priv_: *mut An986Priv) -> *mut u8 {
    unsafe { (*priv_).usb_xfer_buf.as_mut_ptr() }
}

// --- usbd_macro equivalents ---

#[inline(never)]
fn control_transfer(
    ep_id: i32,
    reqtyp: u8,
    req: u8,
    val: i32,
    index: i32,
    leng: i32,
    dataptr: *mut c_void,
    done_cb: UsbdDoneCallback,
    arg: *mut c_void,
) -> i32 {
    let dev_req = UsbDeviceRequest {
        requesttype: reqtyp,
        request: req,
        value: val as u16,
        index: index as u16,
        length: leng as u16,
    };
    unsafe {
        sceUsbdTransferPipe(
            ep_id,
            dataptr,
            dev_req.length as u32,
            core::ptr::addr_of!(dev_req) as *mut c_void,
            done_cb as *const c_void as *mut c_void,
            arg,
        )
    }
}

#[inline(never)]
fn bulk_transfer(
    ep_id: i32,
    dataptr: *mut c_void,
    len: i32,
    done_cb: UsbdDoneCallback,
    arg: *mut c_void,
) -> i32 {
    unsafe {
        sceUsbdTransferPipe(
            ep_id,
            dataptr,
            len as u32,
            core::ptr::null_mut(),
            done_cb as *const c_void as *mut c_void,
            arg,
        )
    }
}

#[inline(never)]
fn set_configuration(ep_id: i32, cfgval: i32, done_cb: UsbdDoneCallback, arg: *mut c_void) -> i32 {
    control_transfer(ep_id, 0, REQ_SET_CONFIGURATION, cfgval, 0, 0, core::ptr::null_mut(), done_cb, arg)
}

// --- eventflag helpers ---

#[inline(never)]
fn ef_wait_wrap(priv_: *mut An986Priv, efbits: u32) -> i32 {
    let mut efres: u32 = 0;
    let efret = unsafe { WaitEventFlag((*priv_).efid, efbits, 0x01 | 0x10, &mut efres) };
    if efret != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"WaitEventFlag (%d)".as_ptr(), efret);
        vprintf!(msg_nl());
        return -1;
    }
    unsafe { (*priv_).ef_wait_retval }
}

#[inline(never)]
fn ef_set_wrap(priv_: *mut An986Priv, wait_retval: i32, efbits: u32) {
    unsafe {
        (*priv_).ef_wait_retval = wait_retval;
        let efret = SetEventFlag((*priv_).efid, efbits);
        if efret != 0 {
            if idata_verbose() != 0 {
                printf(
                    msg_iface_prefix(),
                    (*priv_).devops.interface.as_ptr(),
                );
                printf(b"SetEventFlag (%d)".as_ptr(), efret);
                printf(msg_nl());
            }
        }
    }
}

#[inline(never)]
extern "C" fn an986_done(efbits: i32, doneval: i32, userdata: *mut c_void) {
    // Upstream names the usbd callback (result, count) as
    // (efbits, doneval): the result becomes the wait return.
    let priv_ = userdata as *mut An986Priv;
    if efbits != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"%s: -> 0x%x\n\0".as_ptr(), b"an986_done\0".as_ptr(), efbits);
        vprintf!(msg_nl());
    }
    unsafe {
        (*priv_).done_related = doneval;
    }
    ef_set_wrap(priv_, efbits, 4);
}

// --- control transfers ---

#[inline(never)]
fn control_in_xfer(priv_: *mut An986Priv, xferoffs: i32, xferlen: i32) -> i32 {
    let buf = xfer_buf(priv_);
    let xferret = control_transfer(
        unsafe { (*priv_).ctrl_pipe },
        USB_DIR_IN | 0x40,
        0xF0,
        0,
        xferoffs,
        if xferlen < 2 { 2 } else { xferlen },
        unsafe { buf.add(xferoffs as usize) } as *mut c_void,
        an986_done,
        priv_ as *mut c_void,
    );
    if xferret != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"sceUsbdControlTransfer -> 0x%x".as_ptr(), xferret);
        vprintf!(msg_nl());
        return -1;
    }
    ef_wait_wrap(priv_, 4)
}

#[inline(never)]
fn control_out_xfer(priv_: *mut An986Priv, xferoffs: i32, xferlen: i32) -> i32 {
    let buf = xfer_buf(priv_);
    let xferret = control_transfer(
        unsafe { (*priv_).ctrl_pipe },
        0x40,
        0xF1,
        0,
        xferoffs,
        if xferlen < 2 { 2 } else { xferlen },
        unsafe { buf.add(xferoffs as usize) } as *mut c_void,
        an986_done,
        priv_ as *mut c_void,
    );
    if xferret != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"sceUsbdControlTransfer -> 0x%x".as_ptr(), xferret);
        vprintf!(msg_nl());
        return -1;
    }
    ef_wait_wrap(priv_, 4)
}

#[inline(never)]
fn control_inout_xfer(priv_: *mut An986Priv, linkval: u8, xval: u8, outptr: *mut u16) -> i32 {
    let buf = xfer_buf(priv_);
    unsafe {
        *buf.add(0x25) = linkval & 0x1F;
        *buf.add(0x26) = 0;
        *buf.add(0x27) = 0;
        *buf.add(0x28) = (xval & 0x1F) | 0x40;
    }
    let mut retres = control_out_xfer(priv_, 0x25, 4);
    if retres != 0 {
        return retres;
    }
    loop {
        retres = control_in_xfer(priv_, 0x28, 1);
        if retres != 0 {
            return retres;
        }
        if unsafe { *buf.add(0x28) } & 0x80 != 0 {
            break;
        }
        unsafe { DelayThread(10000) };
    }
    retres = control_in_xfer(priv_, 0x25, 4);
    if retres != 0 {
        return retres;
    }
    unsafe {
        *outptr = (*buf.add(0x26) as u16) | ((*buf.add(0x27) as u16) << 8);
    }
    0
}

// --- packet paths ---

#[inline(never)]
extern "C" fn an986_rx_done(result: i32, acount: i32, userdata: *mut c_void) {
    let pkt = userdata as *mut SceInetPkt;
    let priv_ = unsafe { (*pkt).m_reserved1 } as *mut An986Priv;
    if result != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"%s: -> 0x%x\n\0".as_ptr(), b"an986_rx_done\0".as_ptr(), result);
        vprintf!(msg_nl());
    }
    unsafe {
        (*priv_).rx_packets += 1;
        (*pkt).m_reserved1 = core::ptr::null_mut();
        if (*priv_).start_stop_flag != 0 || (*priv_).val_for_inet_stop != 0 {
            sceInetFreePkt(&mut (*priv_).devops, pkt);
        } else if acount < 68 {
            (*priv_).rx_errors += 1;
            sceInetFreePkt(&mut (*priv_).devops, pkt);
        } else {
            // UEPCB frames carry a 2-byte length prefix at rp;
            // the status byte is at rp[rp_xe-2]. Standard frames
            // carry it at rp[acount-2] (rp was advanced by 2).
            #[cfg(feature = "uepcb")]
            let (rp_cur, xe) = unsafe {
                let xe = (((*(*pkt).rp.add(1) as i32) << 8) + (*(*pkt).rp as i32));
                let cur = *(*pkt).rp.wrapping_add((xe - 2) as usize);
                (cur, xe)
            };
            #[cfg(not(feature = "uepcb"))]
            let rp_cur = *(*pkt).rp.wrapping_add((acount - 2) as usize);
            (*priv_).multicast += if rp_cur & 1 != 0 { 1 } else { 0 };
            (*priv_).err_rx_length += if rp_cur & 2 != 0 { 1 } else { 0 };
            (*priv_).err_rx_length += if rp_cur & 4 != 0 { 1 } else { 0 };
            (*priv_).err_rx_crc += if rp_cur & 8 != 0 { 1 } else { 0 };
            (*priv_).err_rx_frame += if rp_cur & 0x10 != 0 { 1 } else { 0 };
            if rp_cur & 0x1E != 0 {
                (*priv_).rx_errors += 1;
                sceInetFreePkt(&mut (*priv_).devops, pkt);
            } else {
                #[cfg(feature = "uepcb")]
                {
                    (*priv_).rx_bytes += xe - 8;
                    (*pkt).wp = (*pkt).wp.wrapping_add((xe - 6) as usize);
                    (*pkt).rp = (*pkt).rp.wrapping_add(2);
                }
                #[cfg(not(feature = "uepcb"))]
                {
                    (*priv_).rx_bytes += acount - 8;
                    (*pkt).wp = (*pkt).wp.wrapping_add((acount - 8) as usize);
                }
                sceInetPktEnQ(&mut (*priv_).devops.rcvq, pkt);
                SetEventFlag((*priv_).devops.evfid, EFP_RECV);
            }
        }
    }
    bulk_xfer(priv_);
    unsafe {
        (*priv_).val_for_alarm_cb = 10;
    }
}

#[inline(never)]
fn bulk_xfer(priv_: *mut An986Priv) {
    #[cfg(feature = "uepcb")]
    let alloc_size = (core::mem::size_of::<SceInetPkt>() + 1500 + 2) as i32;
    #[cfg(not(feature = "uepcb"))]
    let alloc_size = (core::mem::size_of::<SceInetPkt>() + 1500) as i32;
    let pkt = unsafe { sceInetAllocPkt(&mut (*priv_).devops, alloc_size) };
    if pkt.is_null() {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"sceInetAllocPkt(%d) - no space".as_ptr(), alloc_size);
        vprintf!(msg_nl());
        let mut state: i32 = 0;
        unsafe {
            CpuSuspendIntr(&mut state);
            (*priv_).cnt_for_bulk_xfer += 1;
            CpuResumeIntr(state);
        }
        return;
    }
    unsafe {
        (*pkt).m_reserved1 = priv_ as *mut c_void;
    }
    #[cfg(feature = "uepcb")]
    let xferret = bulk_transfer(
        unsafe { (*priv_).bulk_in_pipe },
        unsafe { (*pkt).wp } as *mut c_void,
        (core::mem::size_of::<SceInetPkt>() + 1500) as i32,
        an986_rx_done,
        pkt as *mut c_void,
    );
    #[cfg(not(feature = "uepcb"))]
    let xferret = {
        unsafe {
            (*pkt).rp = (*pkt).rp.wrapping_add(2);
            (*pkt).wp = (*pkt).wp.wrapping_add(2);
        }
        bulk_transfer(
            unsafe { (*priv_).bulk_in_pipe },
            unsafe { (*pkt).wp } as *mut c_void,
            (core::mem::size_of::<SceInetPkt>() + 1500 - 2) as i32,
            an986_rx_done,
            pkt as *mut c_void,
        )
    };
    if xferret != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"sceUsbdBulkTransfer -> 0x%x\n".as_ptr(), xferret);
        vprintf!(msg_nl());
        #[cfg(feature = "uepcb")]
        unsafe {
            printf(b"sceUsbdBulkTransfer -> 0x%x\n\0".as_ptr(), xferret);
        }
        unsafe { sceInetFreePkt(&mut (*priv_).devops, pkt) };
    }
}

#[inline(never)]
extern "C" fn an986_tx_done(result: i32, _acount: i32, userdata: *mut c_void) {
    let pkt = userdata as *mut SceInetPkt;
    let priv_ = unsafe { (*pkt).m_reserved1 } as *mut An986Priv;
    if result != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"%s: -> 0x%x\n\0".as_ptr(), b"an986_tx_done\0".as_ptr(), result);
        vprintf!(msg_nl());
    }
    unsafe {
        (*pkt).m_reserved1 = core::ptr::null_mut();
        sceInetFreePkt(&mut (*priv_).devops, pkt);
    }
}

#[inline(never)]
extern "C" fn alarm_cb(userdata: *mut c_void) -> u32 {
    let priv_ = userdata as *mut An986Priv;
    unsafe {
        let v = (*priv_).val_for_alarm_cb;
        (*priv_).val_for_alarm_cb = v - if v > 0 { 1 } else { 0 };
        (*priv_).sysclk.lo
    }
}

// --- netdev callbacks ---

#[inline(never)]
extern "C" fn an986_inet_start(userdata: *mut c_void, _unused: i32) -> i32 {
    let priv_ = userdata as *mut An986Priv;
    unsafe {
        (*priv_).start_stop_flag = 0;
        if (*priv_).val_for_inet_start != 0 {
            SetEventFlag((*priv_).devops.evfid, EFP_START_DONE);
        } else {
            ef_set_wrap(priv_, 0, 2);
        }
    }
    0
}

#[inline(never)]
extern "C" fn an986_inet_stop(userdata: *mut c_void, _unused: i32) -> i32 {
    let priv_ = userdata as *mut An986Priv;
    unsafe {
        (*priv_).start_stop_flag = 1;
        if (*priv_).val_for_inet_stop == 0 {
            return 0;
        }
        TerminateThread((*priv_).thid);
        DeleteThread((*priv_).thid);
        DeleteEventFlag((*priv_).efid);
        if (*priv_).timer_active != 0 {
            CancelAlarm(alarm_cb, priv_ as *mut c_void);
        }
        sceInetUnregisterNetDevice(&mut (*priv_).devops);
        sceInetFreeMem(&mut (*priv_).devops, priv_ as *mut c_void);
    }
    0
}

#[inline(never)]
extern "C" fn an986_inet_xmit(userdata: *mut c_void, _unused: i32) -> i32 {
    let priv_ = userdata as *mut An986Priv;
    let mut dropped: i32;
    let mut xferret: i32 = -1;
    let pkt = unsafe { sceInetPktDeQ(&mut (*priv_).devops.sndq) };
    dropped = if pkt.is_null() { 1 } else { 0 };
    dropped = if dropped == 0
        && (unsafe { (*priv_).start_stop_flag } != 0
            || unsafe { (*priv_).val_for_inet_stop } != 0
            || unsafe { (*priv_).link_status } == 0)
    {
        1
    } else {
        dropped
    };
    let mut pktsz: u32 = 0;
    if dropped == 0 {
        pktsz = unsafe { (*pkt).wp.offset_from((*pkt).rp) } as u32;
        dropped = if pktsz.wrapping_sub(60) >= 1455 { 1 } else { 0 };
    }
    if dropped == 0 {
        unsafe {
            (*pkt).rp = (*pkt).rp.wrapping_sub(2);
        }
        dropped = if (unsafe { (*pkt).rp } as usize) & 3 != 0 { 1 } else { 0 };
    }
    if dropped == 0 {
        // Upstream: store len, then pktsz += 2 + !((u8)pktsz & 0x3F)
        // (the cast reads the pre-add length).
        let orig_len = pktsz;
        unsafe {
            *((*pkt).rp as *mut u16) = pktsz as u16;
            (*priv_).tx_packets += 1;
            (*priv_).tx_bytes += pktsz as i32;
            (*pkt).m_reserved1 = priv_ as *mut c_void;
        }
        pktsz = orig_len
            .wrapping_add(2)
            .wrapping_add(if (orig_len as u8) & 0x3F == 0 { 1 } else { 0 });
        loop {
            xferret = bulk_transfer(
                unsafe { (*priv_).bulk_out_pipe },
                unsafe { (*pkt).rp.wrapping_add(2) } as *mut c_void,
                pktsz as i32,
                an986_tx_done,
                pkt as *mut c_void,
            );
            if xferret == 0 {
                break;
            }
            if xferret != USB_RC_IOREQ {
                vprintf!(
                    msg_iface_prefix(),
                    unsafe { (*priv_).devops.interface.as_ptr() }
                );
                vprintf!(b"sceUsbdBulkTransfer -> 0x%x".as_ptr(), xferret);
                vprintf!(msg_nl());
                dropped = 1;
                break;
            }
            unsafe { DelayThread(10000) };
        }
    }
    if dropped != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"dropped".as_ptr());
        vprintf!(msg_nl());
        unsafe {
            (*priv_).tx_dropped += 1;
            sceInetFreePkt(&mut (*priv_).devops, pkt);
        }
    }
    unsafe {
        (*priv_).val_for_alarm_cb = 10;
    }
    xferret
}

#[inline(never)]
fn inet_multicast_list_handler(priv_: *mut An986Priv, ptr: *mut u8, len: i32) -> i32 {
    let buf = xfer_buf(priv_);
    unsafe {
        core::ptr::write_bytes(buf.add(0x08), 0, 8);
    }
    if len >= 0 {
        if len != 6 * (len / 6) {
            return -512;
        }
        if !ptr.is_null() {
            let mut p = ptr;
            let mut k = 0i32;
            while k < len / 6 {
                if unsafe { *p } & 1 != 0 {
                    let mut valcr2: u32 = 0xFFFF_FFFF;
                    let mut i = 0;
                    while i < 6 {
                        let mut j = 0;
                        while j < 8 {
                            let mut xcurval = valcr2 >> 1;
                            let bit = unsafe { ((*p >> j) as u8 ^ valcr2 as u8) & 1 };
                            if bit != 0 {
                                xcurval ^= 0xEDB8_8320;
                            }
                            valcr2 = xcurval;
                            j += 1;
                        }
                        p = unsafe { p.add(1) };
                        i += 1;
                    }
                    let xcurval = valcr2;
                    unsafe {
                        *buf.add(((xcurval & 0x3F) >> 3) as usize + 8) |= 1u8 << (xcurval & 7);
                    }
                } else {
                    p = unsafe { p.add(6) };
                }
                k += 1;
            }
        }
    } else if !ptr.is_null() {
        return -512;
    } else {
        unsafe {
            core::ptr::write_bytes(buf.add(0x08), 0xFF, 8);
        }
    }
    control_out_xfer(priv_, 0x08, 8)
}

#[inline(never)]
extern "C" fn an986_inet_control(userdata: *mut c_void, code: i32, ptr: *mut c_void, len: i32) -> i32 {
    const GET_THPRI: i32 = 0x8000_0000u32 as i32;
    const SET_THPRI: i32 = 0x8100_0000u32 as i32;
    const GET_IF_TYPE: i32 = 0x8000_0100u32 as i32;
    let priv_ = userdata as *mut An986Priv;
    let mut retres: i32 = -512;
    let mut src: *const i32 = core::ptr::null();
    match code as u32 {
        0x8000_0000 => retres = unsafe { (*idata()).thpri },
        0x8000_0100 => retres = 1,
        0x8001_0000 => src = unsafe { core::ptr::addr_of!((*priv_).rx_packets) },
        0x8001_0001 => src = unsafe { core::ptr::addr_of!((*priv_).tx_packets) },
        0x8001_0002 => src = unsafe { core::ptr::addr_of!((*priv_).rx_bytes) },
        0x8001_0003 => src = unsafe { core::ptr::addr_of!((*priv_).tx_bytes) },
        0x8001_0004 => src = unsafe { core::ptr::addr_of!((*priv_).rx_errors) },
        0x8001_0005 => src = unsafe { core::ptr::addr_of!((*priv_).tx_errors) },
        0x8001_0006 => src = unsafe { core::ptr::addr_of!((*priv_).rx_dropped) },
        0x8001_0007 => src = unsafe { core::ptr::addr_of!((*priv_).tx_dropped) },
        0x8001_1000 => src = unsafe { core::ptr::addr_of!((*priv_).multicast) },
        0x8001_1001 => src = unsafe { core::ptr::addr_of!((*priv_).collisions) },
        0x8001_1002 => src = unsafe { core::ptr::addr_of!((*priv_).err_rx_length) },
        0x8001_1003 => src = unsafe { core::ptr::addr_of!((*priv_).err_rx_over) },
        0x8001_1004 => src = unsafe { core::ptr::addr_of!((*priv_).err_rx_crc) },
        0x8001_1005 => src = unsafe { core::ptr::addr_of!((*priv_).err_rx_frame) },
        0x8001_1006 => src = unsafe { core::ptr::addr_of!((*priv_).err_rx_fifo) },
        0x8001_1007 => src = unsafe { core::ptr::addr_of!((*priv_).err_rx_missed) },
        0x8001_1008 => src = unsafe { core::ptr::addr_of!((*priv_).err_tx_aborted) },
        0x8001_1009 => src = unsafe { core::ptr::addr_of!((*priv_).err_tx_carrier) },
        0x8001_100A => src = unsafe { core::ptr::addr_of!((*priv_).err_tx_fifo) },
        0x8001_100B => src = unsafe { core::ptr::addr_of!((*priv_).err_tx_heartbeat) },
        0x8001_100C => src = unsafe { core::ptr::addr_of!((*priv_).err_tx_window) },
        0x8002_0001 => {
            retres = if unsafe { (*priv_).link_status } > 0 {
                unsafe { (*priv_).nego_status }
            } else {
                0
            }
        }
        0x8003_0000 => retres = unsafe { (*priv_).link_status },
        0x8100_0000 => {
            if !ptr.is_null() && len == 4 {
                let priority = unsafe { *(ptr as *const i32) };
                retres = KE_ILLEGAL_PRIORITY;
                if (priority.wrapping_sub(9) as u32) < 0x73 {
                    unsafe { (*idata()).thpri = priority };
                    retres = unsafe { prussia_iop_kernel::imports::ChangeThreadPriority((*priv_).thid, priority) };
                }
            }
        }
        0x8104_0000 => {
            retres = inet_multicast_list_handler(priv_, ptr as *mut u8, len);
        }
        _ => {
            let _ = (GET_THPRI, SET_THPRI, GET_IF_TYPE);
        }
    }
    if !src.is_null() && !ptr.is_null() && len == 4 {
        unsafe {
            *(ptr as *mut i32) = *src;
        }
        retres = 0;
    }
    retres
}

// --- worker thread ---

#[inline(never)]
extern "C" fn inet_thread_proc(userdata: *mut c_void) {
    let priv_ = userdata as *mut An986Priv;
    let buf = xfer_buf(priv_);
    if ef_wait_wrap(priv_, 1) != 0 {
        return;
    }
    let xferret = set_configuration(
        unsafe { (*priv_).ctrl_pipe },
        unsafe { (*priv_).cfgval },
        an986_done,
        priv_ as *mut c_void,
    );
    if xferret != 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"sceUsbdSetConfiguration -> 0x%x".as_ptr(), xferret);
        vprintf!(msg_nl());
        return;
    }
    if ef_wait_wrap(priv_, 4) != 0 || control_in_xfer(priv_, 0x10, 6) != 0 {
        return;
    }
    #[cfg(feature = "uepcb")]
    {
        unsafe {
            *buf.add(0x02) = 1 << 5;
            *buf.add(0x03) = 0;
        }
        if control_out_xfer(priv_, 0x02, 2) != 0 {
            return;
        }
        unsafe {
            *buf.add(0x02) = 0;
        }
        if control_out_xfer(priv_, 0x02, 2) != 0 {
            return;
        }
    }
    let mut i = 0i32;
    while i < 3 {
        unsafe {
            *buf.add(0x20) = i as u8;
            *buf.add(0x21) = 0;
            *buf.add(0x22) = 0;
            *buf.add(0x23) = 2;
        }
        if control_out_xfer(priv_, 0x20, 4) != 0 {
            return;
        }
        loop {
            if control_in_xfer(priv_, 0x23, 1) != 0 {
                return;
            }
            if unsafe { *buf.add(0x23) } & 4 != 0 {
                break;
            }
            unsafe { DelayThread(10000) };
        }
        if control_in_xfer(priv_, 0x21, 3) != 0 {
            return;
        }
        unsafe {
            (*priv_).hwaddr_tmp[(i * 2) as usize] = *buf.add(0x21);
            (*priv_).hwaddr_tmp[(i * 2) as usize + 1] = *buf.add(0x22);
        }
        #[cfg(feature = "uepcb")]
        unsafe {
            printf(
                msg_eeprom_line(),
                i,
                *buf.add(0x21) as i32,
                *buf.add(0x22) as i32,
            );
        }
        i += 1;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(
            (*priv_).hwaddr_tmp.as_ptr(),
            buf.add(0x10),
            6,
        );
    }
    if control_out_xfer(priv_, 0x10, 6) != 0 {
        return;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(
            (*priv_).hwaddr_tmp.as_ptr(),
            (*priv_).devops.hw_addr.as_mut_ptr(),
            6,
        );
        (*priv_).link_status = -1;
    }
    let regres = unsafe { sceInetRegisterNetDevice(&mut (*priv_).devops) };
    if regres < 0 {
        vprintf!(
            msg_iface_prefix(),
            unsafe { (*priv_).devops.interface.as_ptr() }
        );
        vprintf!(b"sceInetRegisterNetDevice -> %d".as_ptr(), regres);
        vprintf!(msg_nl());
        return;
    }
    if ef_wait_wrap(priv_, 2) != 0 {
        return;
    }
    unsafe {
        *buf.add(0x7E) = 36;
        *buf.add(0x7F) = 6;
    }
    if control_out_xfer(priv_, 0x7E, 2) != 0 {
        return;
    }
    unsafe {
        *buf.add(0x7E) = 38;
        *buf.add(0x7F) = 4;
    }
    if control_out_xfer(priv_, 0x7E, 2) != 0 {
        return;
    }
    #[cfg(feature = "uepcb")]
    {
        unsafe {
            *buf.add(0x83) = 0xFF;
            *buf.add(0x84) = 1;
        }
        if control_out_xfer(priv_, 0x83, 2) != 0 {
            return;
        }
    }
    if unsafe { (*priv_).is_pegasus2 } != 0 {
        #[cfg(feature = "uepcb")]
        {
            unsafe { printf(b"set reset\n\0".as_ptr()) };
            unsafe {
                *buf.add(0x7B) = 1;
            }
            if control_out_xfer(priv_, 0x7B, 1) != 0 {
                return;
            }
            unsafe {
                *buf.add(0x7B) = 2;
            }
            if control_out_xfer(priv_, 0x7B, 1) != 0 {
                unsafe { printf(b"set ng\n\0".as_ptr()) };
                return;
            }
            unsafe { printf(b"set ok\n\0".as_ptr()) };
        }
        #[cfg(not(feature = "uepcb"))]
        {
            unsafe {
                *buf.add(0x7B) = 3;
            }
            if control_out_xfer(priv_, 0x7B, 1) != 0 {
                return;
            }
            unsafe {
                *buf.add(0x7B) = 2;
            }
            if control_out_xfer(priv_, 0x7B, 1) != 0 {
                return;
            }
        }
    }
    unsafe {
        *buf.add(0x01) = 8;
    }
    if control_out_xfer(priv_, 0x01, 1) != 0 {
        return;
    }
    loop {
        if control_in_xfer(priv_, 0x01, 1) != 0 {
            return;
        }
        if unsafe { *buf.add(0x01) } & 8 == 0 {
            break;
        }
        unsafe { DelayThread(10000) };
    }
    let mut k: i32 = 0;
    let mut j: i32 = 0;
    let mut outval_1: u16 = 0;
    while outval_1 & 0x24 != 0x24 {
        if control_inout_xfer(priv_, k as u8, 1, &mut outval_1) != 0 {
            return;
        }
        if outval_1 == 0xFFFF {
            k += 1;
            if k >= 32 {
                vprintf!(
                    msg_iface_prefix(),
                    unsafe { (*priv_).devops.interface.as_ptr() }
                );
                vprintf!(b"Valid PHY chip not found".as_ptr());
                vprintf!(msg_nl());
                return;
            }
        } else {
            if outval_1 & 0x24 == 0x24 {
                break;
            }
            unsafe { DelayThread(100000) };
            j += 1;
            if j >= 30 {
                unsafe {
                    (*priv_).link_status = 0;
                }
            }
        }
    }
    unsafe {
        (*priv_).link_status = 1;
        printf(
            b"%s: Auto-Nego complete and valid link detected (%d,BMSR=%04x)\n\0".as_ptr(),
            (*priv_).devops.interface.as_ptr(),
            k,
            outval_1 as i32,
        );
    }
    let mut ctrl_buf = [0u16; 2];
    if control_inout_xfer(priv_, k as u8, 4, &mut ctrl_buf[0]) != 0
        || control_inout_xfer(priv_, k as u8, 5, &mut ctrl_buf[1]) != 0
    {
        return;
    }
    unsafe {
        (*priv_).usb_ctrl_buf = ctrl_buf;
        *buf.add(0x01) = 0;
    }
    let outval_1b = ctrl_buf[0] & ctrl_buf[1];
    if outval_1b & 0x140 != 0 {
        unsafe {
            *buf.add(0x01) |= 0x20;
        }
    }
    if outval_1b & 0x180 != 0 {
        unsafe {
            *buf.add(0x01) |= 0x10;
        }
    }
    if control_out_xfer(priv_, 0x01, 1) != 0 {
        return;
    }
    unsafe {
        (*priv_).nego_status = if outval_1b & 0x180 != 0 {
            if outval_1b & 0x140 != 0 { 0x08 } else { 0x04 }
        } else if outval_1b & 0x140 != 0 {
            0x02
        } else {
            0x01
        };
        printf(
            b"%s: %s %s Duplex Mode (ANAR=0x%04x ANLPAR=0x%04x)\n\0".as_ptr(),
            (*priv_).devops.interface.as_ptr(),
            if outval_1b & 0x180 != 0 {
                msg_100btx()
            } else {
                msg_10bt()
            },
            if outval_1b & 0x140 != 0 {
                msg_full()
            } else {
                msg_half()
            },
            ctrl_buf[0] as i32,
            ctrl_buf[1] as i32,
        );
    }
    let mut outval_2: u16 = 0;
    let mut outval_3: u16 = 0;
    if control_inout_xfer(priv_, k as u8, 2, &mut outval_2) != 0
        || control_inout_xfer(priv_, k as u8, 3, &mut outval_3) != 0
    {
        return;
    }
    unsafe {
        printf(
            b"%s: PHY OUI=0x%06x MODEL=0x%02x REV=0x%x (0x%04x,0x%04x)\n\0".as_ptr(),
            (*priv_).devops.interface.as_ptr(),
            ((outval_2 as i32) << 6) | ((outval_3 as i32) >> 10),
            ((outval_3 as i32) >> 4) & 0x1F,
            outval_3 as i32 & 0xF,
            outval_2 as i32,
            outval_3 as i32,
        );
    }
    #[cfg(feature = "uepcb")]
    {
        unsafe {
            *buf.add(0x80) = 0xE5;
            *buf.add(0x81) = 2;
        }
        if control_out_xfer(priv_, 0x80, 2) != 0 {
            return;
        }
    }
    unsafe {
        *buf.add(0x00) = 0xC9;
    }
    if control_out_xfer(priv_, 0x00, 1) != 0 {
        return;
    }
    if unsafe { (*priv_).is_pegasus2 } != 0 {
        unsafe {
            *buf.add(0x7C) = 0x34;
            *buf.add(0x7E) = 0x26;
            *buf.add(0x7F) = 0x30;
        }
        if control_out_xfer(priv_, 0x7C, 4) != 0 {
            return;
        }
    }
    let mut i = 0;
    while i < 8 {
        bulk_xfer(priv_);
        i += 1;
    }
    #[cfg(feature = "uepcb")]
    unsafe {
        printf(b"rxstart1\n\0".as_ptr());
    }
    unsafe {
        (*priv_).val_for_inet_start = 1;
        if (*priv_).start_stop_flag == 0 {
            SetEventFlag((*priv_).devops.evfid, EFP_START_DONE);
        }
        (*priv_).val_for_alarm_cb = 10;
        USec2SysClock(1_000_000, &mut (*priv_).sysclk);
        SetAlarm(&(*priv_).sysclk, alarm_cb, priv_ as *mut c_void);
    }
    let mut l = 0i32;
    unsafe {
        (*priv_).timer_active = 1;
    }
    loop {
        while unsafe { (*priv_).val_for_alarm_cb } > 0 {
            let _ = control_in_xfer(priv_, 0x2B, 5);
            unsafe {
                let b2b = *buf.add(0x2B);
                let b2d = *buf.add(0x2D);
                let b2f = *buf.add(0x2F);
                (*priv_).collisions += if b2b & 0x60 != 0 { 1 } else { 0 };
                (*priv_).err_tx_carrier += if b2b & 0xC != 0 { 1 } else { 0 };
                (*priv_).tx_errors += if b2b & 0x6C != 0 { 1 } else { 0 };
                (*priv_).err_rx_over += if b2d & 1 != 0 { 1 } else { 0 };
                (*priv_).rx_errors += if b2d & 1 != 0 { 1 } else { 0 };
                (*priv_).err_rx_missed += b2f as i32;
                (*priv_).rx_errors += b2f as i32;
            }
            unsafe { DelayThread(100000) };
            l += 1;
            if l >= 11 {
                l = 0;
                if unsafe { (*priv_).cnt_for_bulk_xfer } > 0 {
                    let mut state: i32 = 0;
                    unsafe {
                        CpuSuspendIntr(&mut state);
                        (*priv_).cnt_for_bulk_xfer -= 1;
                        CpuResumeIntr(state);
                    }
                    bulk_xfer(priv_);
                    #[cfg(feature = "uepcb")]
                    unsafe {
                        printf(b"rxstart2\n\0".as_ptr());
                    }
                }
            }
        }
        if control_inout_xfer(priv_, k as u8, 1, &mut outval_1) != 0 {
            return;
        }
        if outval_1 & 4 == 0 {
            unsafe {
                (*priv_).link_status = 0;
            }
            loop {
                if control_inout_xfer(priv_, k as u8, 1, &mut outval_1) != 0 {
                    return;
                }
                if outval_1 & 0x24 == 0x24 {
                    break;
                }
                unsafe { DelayThread(100000) };
            }
            unsafe {
                (*priv_).link_status = 1;
            }
        }
        unsafe {
            (*priv_).val_for_alarm_cb = 10;
        }
    }
}

// --- allocation setup ---

#[inline(never)]
fn do_allocate_mem_for_inet(
    vendor_name: &'static [u8],
    device_name: &'static [u8],
    is_pegasus2: i32,
) -> *mut An986Priv {
    let priv_ = unsafe {
        sceInetAllocMem(
            core::ptr::null_mut(),
            core::mem::size_of::<An986Priv>() as i32,
        )
    } as *mut An986Priv;
    if priv_.is_null() {
        vprintf!(msg_iface_prefix(), msg_an986_name());
        vprintf!(
            b"sceInetAllocMem(%d) -> no space or not ready".as_ptr(),
            core::mem::size_of::<An986Priv>() as i32
        );
        vprintf!(msg_nl());
        return priv_;
    }
    unsafe {
        core::ptr::write_bytes(priv_ as *mut u8, 0, core::mem::size_of::<An986Priv>());
        (*priv_).is_pegasus2 = is_pegasus2;
        (*priv_).magic_cur = (*idata()).magic_count;
        // sprintf(interface, "an986,%d", magic)
        let mut p = (*priv_).devops.interface.as_mut_ptr();
        let magic = (*priv_).magic_cur;
        *p.add(0) = b'a';
        *p.add(1) = b'n';
        *p.add(2) = b'9';
        *p.add(3) = b'8';
        *p.add(4) = b'6';
        *p.add(5) = b',';
        let mut n = 6usize;
        let mut div = 1i32;
        let mut tmp = magic;
        if tmp == 0 {
            *p.add(n) = b'0';
            n += 1;
        } else {
            while tmp / 10 != 0 {
                div *= 10;
                tmp /= 10;
            }
            tmp = magic;
            while div != 0 {
                let d = tmp / div;
                *p.add(n) = b'0' + d as u8;
                n += 1;
                tmp -= d * div;
                div /= 10;
            }
        }
        *p.add(n) = 0;
        (*idata()).magic_count += 1;
        (*priv_).devops.module_name = msg_an986_name();
        (*priv_).devops.prot_ver = 2;
        (*priv_).devops.flags = 0x0400 | 0x0010;
        (*priv_).devops.start = Some(an986_inet_start);
        (*priv_).devops.stop = Some(an986_inet_stop);
        (*priv_).devops.xmit = Some(an986_inet_xmit);
        (*priv_).devops.control = Some(an986_inet_control);
        (*priv_).devops.vendor_name = vendor_name.as_ptr();
        (*priv_).devops.device_name = device_name.as_ptr();
        (*priv_).devops.impl_ver = 0;
        (*priv_).devops.priv_ = priv_ as *mut c_void;
        (*priv_).devops.mtu = 1500;
    }
    let thpri = unsafe { (*idata()).thpri };
    let thstack = unsafe { (*idata()).thstack };
    let mut err = 0i32;
    let efcfg = EventFlagConfig {
        attr: 0,
        option: 0,
        bits: 0,
    };
    match prussia_iop_kernel::eventflag::EventFlag::create(efcfg) {
        Ok(ef) => {
            unsafe {
                (*priv_).efid = ef.id();
            }
            core::mem::forget(ef);
        }
        Err(_) => {
            unsafe {
                (*priv_).efid = -1;
            }
            err = 1;
        }
    }
    if err == 0 {
        match Thread::create(&IopThread::new(inet_thread_proc, thpri, thstack as u32)) {
            Ok(th) => {
                unsafe {
                    (*priv_).thid = th.id();
                }
                core::mem::forget(th);
            }
            Err(_) => {
                unsafe {
                    (*priv_).thid = -1;
                }
                err = 1;
            }
        }
    }
    if err == 0 {
        let start_err = unsafe { StartThread(unsafe { (*priv_).thid }, priv_ as *mut c_void) };
        if start_err != 0 {
            err = 1;
        }
    }
    if err != 0 {
        unsafe {
            if (*priv_).thid > 0 {
                DeleteThread((*priv_).thid);
            }
            if (*priv_).efid > 0 {
                DeleteEventFlag((*priv_).efid);
            }
            sceInetFreeMem(&mut (*priv_).devops, priv_ as *mut c_void);
        }
        return core::ptr::null_mut();
    }
    priv_
}

#[inline(never)]
fn do_check_static_descriptor(is_probe: i32, id_vendor: u16, id_product: u16) -> *const DevInfo {
    #[cfg(feature = "uepcb")]
    unsafe {
        printf(
            b"andev %d %x %x\n\0".as_ptr(),
            is_probe,
            id_vendor as i32,
            id_product as i32,
        );
    }
    if is_probe != 0 {
        vprintf!(
            b"an986: idVendor=0x%04x idProduct=0x%04x\n\0".as_ptr(),
            id_vendor as i32,
            id_product as i32
        );
    }
    let custom = custom_devinfo();
    let mut cur: *const DevInfo = core::ptr::null();
    if unsafe { (*custom).vendor_id } == id_vendor as i32
        && unsafe { (*custom).product_id } == id_product as i32
    {
        cur = custom;
    }
    if cur.is_null() {
        let mut i = 0usize;
        while i < DEVINFO.len() {
            if DEVINFO[i].vendor_id == id_vendor as i32 && DEVINFO[i].product_id == id_product as i32 {
                cur = &DEVINFO[i];
                break;
            }
            i += 1;
        }
    }
    if !cur.is_null() {
        if is_probe != 0 {
            vprintf!(
                b"an986: %s, %s".as_ptr(),
                unsafe { (*cur).vendor_name.as_ptr() },
                unsafe { (*cur).product_name.as_ptr() }
            );
        }
        match unsafe { (*cur).chip } {
            b'p' => {
                if is_probe != 0 {
                    vprintf!(b" [pegasus] -> supported\n\0".as_ptr());
                }
                return cur;
            }
            b'P' => {
                if is_probe != 0 {
                    vprintf!(b" [pegasusII] -> supported\n\0".as_ptr());
                }
                return cur;
            }
            b'k' => {
                if is_probe != 0 {
                    vprintf!(b" [klsi] -> unsupported\n\0".as_ptr());
                }
                return core::ptr::null();
            }
            _ => {}
        }
    }
    if is_probe != 0 {
        vprintf!(b" [unknown] -> unsupported\n\0".as_ptr());
    }
    core::ptr::null()
}

#[inline(never)]
extern "C" fn an986_attach(dev_id: i32) -> i32 {
    #[cfg(feature = "uepcb")]
    unsafe {
        printf(b"an986_attach start\n\0".as_ptr());
    }
    vprintf!(b"an986_attach,%d: called\n\0".as_ptr(), dev_id);
    let devdesc = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor
    };
    if devdesc.is_null() {
        return -1;
    }
    let info = do_check_static_descriptor(
        0,
        unsafe { (*devdesc).id_vendor },
        unsafe { (*devdesc).id_product },
    );
    if info.is_null() {
        return -1;
    }
    let cfgdesc = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, devdesc as *mut c_void, DT_CONFIG)
            as *const UsbConfigDescriptor
    };
    if cfgdesc.is_null() || unsafe { (*cfgdesc).b_num_interfaces } != 1 {
        return -1;
    }
    let intfdesc = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, cfgdesc as *mut c_void, DT_INTERFACE)
            as *const UsbInterfaceDescriptor
    };
    if intfdesc.is_null() || unsafe { (*intfdesc).b_num_endpoints } != 3 {
        return -1;
    }
    let bulk_in = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, intfdesc as *mut c_void, DT_ENDPOINT)
            as *const UsbEndpointDescriptor
    };
    if bulk_in.is_null()
        || unsafe { (*bulk_in).b_endpoint_address } & 0x80 != USB_DIR_IN
        || unsafe { (*bulk_in).bm_attributes } & 3 != XFER_BULK
    {
        return -1;
    }
    let bulk_out = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, bulk_in as *mut c_void, DT_ENDPOINT)
            as *const UsbEndpointDescriptor
    };
    if bulk_out.is_null()
        || unsafe { (*bulk_out).b_endpoint_address } & 0x80 != 0
        || unsafe { (*bulk_out).bm_attributes } & 3 != XFER_BULK
    {
        return -1;
    }
    let int_in = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, bulk_out as *mut c_void, DT_ENDPOINT)
            as *const UsbEndpointDescriptor
    };
    if int_in.is_null()
        || unsafe { (*int_in).b_endpoint_address } & 0x80 != USB_DIR_IN
        || unsafe { (*int_in).bm_attributes } & 3 != XFER_INT
    {
        return -1;
    }
    let is_p2 = if unsafe { (*info).chip } == b'P' { 1 } else { 0 };
    let priv_ = do_allocate_mem_for_inet(
        unsafe { (*info).vendor_name },
        unsafe { (*info).product_name },
        is_p2,
    );
    if priv_.is_null() {
        return -1;
    }
    unsafe {
        (*priv_).ctrl_pipe = sceUsbdOpenPipe(dev_id, core::ptr::null());
        if (*priv_).ctrl_pipe < 0 {
            return -1;
        }
        (*priv_).bulk_in_pipe = sceUsbdOpenPipe(dev_id, bulk_in);
        if (*priv_).bulk_in_pipe < 0 {
            return -1;
        }
        (*priv_).bulk_out_pipe = sceUsbdOpenPipeAligned(dev_id, bulk_out);
        if (*priv_).bulk_out_pipe < 0 {
            return -1;
        }
        (*priv_).int_in_pipe = sceUsbdOpenPipe(dev_id, int_in);
        if (*priv_).int_in_pipe < 0 {
            return -1;
        }
        sceUsbdSetPrivateData(dev_id, priv_ as *mut c_void);
        (*priv_).devops.bus_type = 1;
        sceUsbdGetDeviceLocation(dev_id, (*priv_).devops.bus_loc.as_mut_ptr());
        (*priv_).cfgval = (*cfgdesc).b_configuration_value as i32;
    }
    ef_set_wrap(priv_, 0, 1);
    vprintf!(b"an986_attach,%d: -> attached\n\0".as_ptr(), dev_id);
    #[cfg(feature = "uepcb")]
    unsafe {
        printf(b"an986_attach end\n\0".as_ptr());
    }
    0
}

#[inline(never)]
extern "C" fn an986_detach(dev_id: i32) -> i32 {
    vprintf!(b"an986_detach,%d: -> detached\n\0".as_ptr(), dev_id);
    let priv_ = unsafe { sceUsbdGetPrivateData(dev_id) } as *mut An986Priv;
    if priv_.is_null() {
        return -1;
    }
    unsafe {
        (*priv_).val_for_inet_stop = 1;
        SetEventFlag((*priv_).devops.evfid, EFP_PLUG_OUT);
    }
    0
}

#[inline(never)]
extern "C" fn an986_probe(dev_id: i32) -> i32 {
    if idata_verbose() != 0 {
        unsafe {
            printf(b"an986_probe,%d: called".as_ptr(), dev_id);
        }
        let mut strlocbuf = [0u8; 16];
        if unsafe { sceUsbdGetDeviceLocation(dev_id, strlocbuf.as_mut_ptr()) } != 0 {
            unsafe { printf(b" dev_id=%d\n\0".as_ptr(), dev_id) };
        } else {
            unsafe { printf(b" Loc:USB-\0".as_ptr()) };
            let mut i = 0usize;
            while i < 7 && strlocbuf[i] != 0 {
                unsafe {
                    printf(
                        b"%s%d\0".as_ptr(),
                        if i != 0 { b",".as_ptr() } else { b"".as_ptr() },
                        strlocbuf[i] as i32,
                    )
                };
                i += 1;
            }
        }
        let mut gendesc: *mut c_void = core::ptr::null_mut();
        loop {
            unsafe { printf(msg_nl()) };
            gendesc = unsafe { sceUsbdScanStaticDescriptor(dev_id, gendesc, DT_STRING) };
            if gendesc.is_null() {
                break;
            }
            let len = unsafe { *(gendesc as *const u8) } as usize;
            let mut i = 0usize;
            while i < len {
                unsafe {
                    printf(
                        b" %02x\0".as_ptr(),
                        (*(gendesc as *const u8).add(i)) as i32,
                    )
                };
                i += 1;
            }
        }
    }
    let devdesc = unsafe {
        sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor
    };
    if devdesc.is_null() {
        return 0;
    }
    if do_check_static_descriptor(
        1,
        unsafe { (*devdesc).id_vendor },
        unsafe { (*devdesc).id_product },
    )
    .is_null()
    {
        return 0;
    }
    unsafe {
        (*idata()).resident_flag = 1;
    }
    if unsafe { (*idata()).load_mode } == b't' as i32 {
        return 0;
    }
    vprintf!(b"an986_probe,%d: -> accepted\n\0".as_ptr(), dev_id);
    1
}

#[inline(never)]
fn do_print_version() -> i32 {
    #[cfg(feature = "uepcb")]
    unsafe {
        printf(b"AN986 1.80.0\n\0".as_ptr());
    }
    #[cfg(not(feature = "uepcb"))]
    unsafe {
        printf(b"AN986 (%s)\n\0".as_ptr(), VERSION_STR.as_ptr());
    }
    1
}

#[inline(never)]
fn do_print_help() -> i32 {
    do_print_version();
    unsafe {
        printf(
            b"Usage: an986 [-verbose] [-list] [thpri=<prio>] [thstack=<stack>] [-p <id>] [-P <id>]\n\0"
                .as_ptr(),
        )
    };
    2
}

#[inline(never)]
fn scan_number(e_arg: *const u8, n_result: *mut u32) -> i32 {
    let mut p = e_arg;
    let mut curbasex: u32 = 10;
    if unsafe { *p } == b'0' && unsafe { *p.add(1) } != 0 {
        p = unsafe { p.add(1) };
        curbasex = 8;
        if unsafe { *p } == b'x' {
            p = unsafe { p.add(1) };
            curbasex = 16;
        }
    }
    let mut curnum: u32 = 0;
    if unsafe { *p } != 0 {
        loop {
            let byte = unsafe { *p };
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
            p = unsafe { p.add(1) };
            curnum = curnum.wrapping_mul(curbasex).wrapping_add(num);
            if unsafe { *p } == 0 {
                unsafe { *n_result = curnum };
                return 0;
            }
        }
    }
    unsafe {
        printf(
            b"%s: %s - invalid digit\n\0".as_ptr(),
            b"scan_number\0".as_ptr(),
            e_arg,
        )
    };
    -1
}

#[inline(never)]
fn do_print_list() -> i32 {
    do_print_version();
    unsafe {
        printf(b"  VID   PID   Vendor          Device          Chip\n\0".as_ptr());
        printf(b"------------------------------------------------------\n\0".as_ptr());
    }
    let mut i = 0usize;
    while i < DEVINFO.len() {
        let d = &DEVINFO[i];
        unsafe {
            printf(b"  %04x".as_ptr(), d.vendor_id);
            printf(b"  %04x".as_ptr(), d.product_id);
            printf(b"  %-14s".as_ptr(), d.vendor_name.as_ptr());
            printf(b"  %-14s".as_ptr(), d.product_name.as_ptr());
        }
        match d.chip {
            b'p' => unsafe { printf(b"  Pegasus".as_ptr()); },
            b'P' => unsafe { printf(b"  PegasusII".as_ptr()); },
            b'k' => unsafe { printf(b"  KLSI".as_ptr()); },
            _ => unsafe { printf(b"  Unknown".as_ptr()); },
        }
        unsafe { printf(msg_nl()) };
        i += 1;
    }
    3
}

fn cstr_eq(s: *const u8, lit: &[u8]) -> bool {
    let mut i = 0usize;
    loop {
        let c = unsafe { *s.add(i) };
        if i >= lit.len() {
            return c == 0;
        }
        if c != lit[i] {
            return false;
        }
        i += 1;
    }
}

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
fn an986_init(ac: i32, av: *mut *mut u8) -> i32 {
    unsafe {
        let d = idata();
        (*d).thpri = 40;
        (*d).thstack = 0x4000;
        (*d).magic_count = 0;
        (*d).verbose = 0;
        (*d).load_mode = b'n' as i32;
        (*d).resident_flag = 1;
        let custom = custom_devinfo();
        (*custom).chip = b'-';
        (*custom).vendor_id = 0;
        (*custom).vendor_name = b"Unknown\0";
        (*custom).product_id = 0;
        (*custom).product_name = b"Unknown\0";
    }
    #[cfg(feature = "uepcb")]
    unsafe {
        printf(b"debug %s\n\0".as_ptr(), *av);
    }
    let mut i = 1i32;
    while i < ac {
        let arg = unsafe { *av.add(i as usize) };
        if cstr_eq(arg, b"-help") {
            return do_print_help();
        } else if cstr_eq(arg, b"-version") {
            return do_print_version();
        } else if cstr_eq(arg, b"-verbose") {
            unsafe {
                (*idata()).verbose = 1;
            }
        } else if cstr_eq(arg, b"-list") {
            return do_print_list();
        } else if cstr_eq(arg, b"-p") || cstr_eq(arg, b"-P") {
            unsafe {
                (*custom_devinfo()).chip = *arg.add(1);
            }
            i += 1;
            let mut vidpidtmp: u32 = 0;
            if i >= ac || scan_number(unsafe { *av.add(i as usize) }, &mut vidpidtmp) != 0 {
                return do_print_help();
            }
            unsafe {
                (*custom_devinfo()).vendor_id = ((vidpidtmp >> 16) & 0xFFFF) as i32;
                (*custom_devinfo()).product_id = (vidpidtmp & 0xFFFF) as i32;
            }
        } else if cstr_starts(arg, b"thpri=") {
            let num = unsafe { arg.add(6) };
            if !unsafe { *num }.is_ascii_digit() {
                return do_print_help();
            }
            let v = cstrtol(num) as i32;
            if (v.wrapping_sub(9) as u32) >= 0x73 {
                return do_print_help();
            }
            unsafe {
                (*idata()).thpri = v;
            }
            let mut p = num;
            while unsafe { *p } != 0 && unsafe { *p }.is_ascii_digit() {
                p = unsafe { p.add(1) };
            }
            if unsafe { *p } != 0 {
                return do_print_help();
            }
        } else if cstr_starts(arg, b"thstack=") {
            let num = unsafe { arg.add(8) };
            if !unsafe { *num }.is_ascii_digit() {
                return do_print_help();
            }
            let mut v = cstrtol(num) as i32;
            let mut p = num;
            while unsafe { *p } != 0 && unsafe { *p }.is_ascii_digit() {
                p = unsafe { p.add(1) };
            }
            if cstr_eq(p, b"KB") {
                v <<= 10;
                p = unsafe { p.add(2) };
            }
            unsafe {
                (*idata()).thstack = v;
            }
            if unsafe { *p } != 0 {
                return do_print_help();
            }
        } else if cstr_eq(arg, b"AUTOLOAD") || cstr_eq(arg, b"lmode=AUTOLOAD") {
            unsafe {
                (*idata()).load_mode = b'a' as i32;
            }
        } else if cstr_eq(arg, b"TESTLOAD") || cstr_eq(arg, b"lmode=TESTLOAD") {
            unsafe {
                (*idata()).load_mode = b't' as i32;
            }
        } else {
            return do_print_help();
        }
        i += 1;
    }
    if unsafe { (*idata()).load_mode } != b'n' as i32 {
        unsafe {
            (*idata()).resident_flag = 0;
        }
    }
    unsafe {
        let d = idata();
        core::ptr::write_bytes(&mut (*d).ldd, 0, 1);
        (*d).ldd.name = b"an986\0".as_ptr();
        (*d).ldd.probe = Some(an986_probe);
        (*d).ldd.connect = Some(an986_attach);
        (*d).ldd.disconnect = Some(an986_detach);
    }
    if unsafe { sceUsbdRegisterLdd(&mut (*idata()).ldd) } != 0 {
        return 4;
    }
    vprintf!(
        b"an986_start: load_mode='%c' resident_flag=%d\n\0".as_ptr(),
        unsafe { (*idata()).load_mode },
        unsafe { (*idata()).resident_flag }
    );
    if unsafe { (*idata()).load_mode } == b't' as i32 {
        unsafe {
            sceUsbdUnregisterLdd(&mut (*idata()).ldd);
        }
        5
    } else if unsafe { (*idata()).resident_flag } != 0 {
        do_print_version();
        0
    } else {
        unsafe {
            sceUsbdUnregisterLdd(&mut (*idata()).ldd);
        }
        6
    }
}

extern "C" {
    /// `an986` v1.1 export table (defined in asm below).
    static _exp_an986: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_an986_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_an986))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(exp_an986_ptr()) } != 0 {
        unsafe { printf(b"an986: module already loaded\n\0".as_ptr()) };
        return MODULE_NO_RESIDENT_END;
    }
    let retres = an986_init(argc, argv as *mut *mut u8);
    vprintf!(b"an986: an986_init() -> 0x%x\n\0".as_ptr(), retres);
    if retres != 0 {
        unsafe {
            ReleaseLibraryEntries(exp_an986_ptr());
        }
        return (retres << 4)
            | (if unsafe { (*idata()).resident_flag } != 0 {
                4
            } else {
                0
            })
            | MODULE_NO_RESIDENT_END;
    }
    MODULE_RESIDENT_END
}

// an986 v1.1 export table (upstream exports.tab: dummy shell).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_an986\n",
    "_exp_an986:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"an986\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);

#[no_mangle]
pub extern "C" fn _retonly() {}
