//! `PS2 USB mouse driver` IOP module (ps2sdk `iop/usb/mouse`
//! port, Academic Free License 2.0 upstream): a usbd logical
//! device driver (LDD "PS2Mouse") for HID boot-protocol mice
//! (device class per-interface, subclass boot, protocol mouse,
//! interrupt-IN endpoint), plus the `PS2MOUSE_BIND_RPC_ID`
//! (`0x0500c001`) RPC server behind the EE `libmouse` client:
//! state read (diff/absolute modes with boundary clamping),
//! readmode/threshold/accel/boundary/position setters and
//! getters, double-click detection (500 ms default, flags in
//! bits 8..10), device enumeration and version (`0x100`).
//!
//! Transliteration notes / upstream quirks preserved:
//! - Probe walks device/config/interface descriptors and then
//!   skips one endpoint descriptor to reach the data endpoint
//!   (upstream's exact walk, no validation beyond its checks).
//! - Control/interrupt transfers use the usbd_macro.h
//!   equivalents over `sceUsbdTransferPipe` (stack
//!   `UsbDeviceRequest` for control transfers).
//! - The string-descriptor callback frees its sysmem buffer
//!   on completion; connect leaks the device struct if no
//!   free slot exists (upstream "Device Weirdness!!" path).
//! - Data-receive errors (other than OK/DATAOVER) stop the
//!   re-arm chain, exactly upstream.
//! - `ps2mouse_init` failure (sema/LDD registration) does not
//!   stop entry from starting the RPC thread, as upstream.
//!
//! Deviations (safety only): the UTF-16 string copy in the
//! getstring callback is capped at 49 chars (upstream can
//! overflow its 50-byte stack buffer for long strings), and
//! the freshly allocated per-device struct is zeroed
//! (upstream leaves data/timers as alloc garbage).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! mouse.irx target/iop/release/prussia_iop_usb_mouse`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateSema, CreateThread, FreeSysMemory, GetSystemTime, GetThreadId, Kprintf,
    SignalSema, StartThread, SysClock, SysClock2USec, WaitSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop, sceSifSetRpcQueue, sceUsbdOpenPipe,
    sceUsbdRegisterLdd, sceUsbdScanStaticDescriptor, sceUsbdSetPrivateData, sceUsbdTransferPipe,
    LddOps, SifRpcDataQueue, SifRpcFunc, SifRpcServerData, UsbConfigDescriptor,
    UsbDeviceDescriptor, UsbDeviceRequest, UsbEndpointDescriptor, UsbInterfaceDescriptor,
    UsbdDoneCallback,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("PS2 USB mouse driver", 1, 1);

/// Library version returned by `PS2MOUSE_GETVERSION`.
const PS2MOUSE_VERSION: u32 = 0x100;
/// Max simultaneous mice (upstream `PS2MOUSE_MAXDEV`).
const MAXDEV: usize = 2;
/// Max tracked buttons (upstream `PS2MOUSE_MAXBUTTONS`).
const MAXBUTTONS: usize = 3;
/// Default double-click window ms.
const DEFDBLCLICK: i32 = 500;
/// Default acceleration (fixed point <<16).
const DEFACCEL: i32 = 1 << 16;
/// Default accel threshold (upstream macro value 65536).
const DEFTHRES: i32 = 65536;
/// RPC service id (`PS2MOUSE_BIND_RPC_ID`).
const RPC_ID: i32 = 0x0500_C001;
// RPC commands (ps2mouse.h).
const CMD_READ: i32 = 0x1;
const CMD_SETREADMODE: i32 = 0x2;
const CMD_GETREADMODE: i32 = 0x3;
const CMD_SETTHRES: i32 = 0x4;
const CMD_GETTHRES: i32 = 0x5;
const CMD_SETACCEL: i32 = 0x6;
const CMD_GETACCEL: i32 = 0x7;
const CMD_SETBOUNDARY: i32 = 0x8;
const CMD_GETBOUNDARY: i32 = 0x9;
const CMD_SETPOSITION: i32 = 0xA;
const CMD_RESET: i32 = 0xB;
const CMD_ENUM: i32 = 0xC;
const CMD_SETDBLCLICKTIME: i32 = 0xD;
const CMD_GETDBLCLICKTIME: i32 = 0xE;
const CMD_GETVERSION: i32 = 0x20;
// Read modes.
const READMODE_DIFF: i32 = 0;
const READMODE_ABS: i32 = 1;
// USB constants (usbd.h).
const DT_DEVICE: u8 = 1;
const DT_CONFIG: u8 = 2;
const DT_STRING: u8 = 3;
const CLASS_PER_INTERFACE: u8 = 0;
const CLASS_HID: u8 = 3;
const SUBCLASS_BOOT: u8 = 1;
const HIDPROTO_MOUSE: u8 = 2;
const REQ_SET_CONFIGURATION: u8 = 9;
const REQ_GET_DESCRIPTOR: u8 = 6;
const DIR_IN: u8 = 0x80;
const RC_OK: i32 = 0;
const RC_DATAOVER: i32 = 0x008;

/// `mouse_data` (ps2mouse.h): state returned over RPC.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct MouseData {
    /// X position/delta.
    pub x: i32,
    /// Y position/delta.
    pub y: i32,
    /// Wheel delta.
    pub wheel: i32,
    /// Buttons bitfield (+ double-click flags at <<8).
    pub buttons: u32,
}

const _: () = assert!(core::mem::size_of::<MouseData>() == 16);

/// `mouse_data_recv` (upstream): one HID boot-mouse report.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct MouseDataRecv {
    buttons: u8,
    x: i8,
    y: i8,
    wheel: i8,
}

/// `mouse_dev` (upstream): per-device LDD state (sysmem).
#[repr(C)]
struct MouseDev {
    config_endp: i32,
    data_endp: i32,
    packet_size: i32,
    dev_id: i32,
    data: MouseDataRecv,
    timer: [u32; MAXBUTTONS],
}

const _: () = assert!(core::mem::size_of::<MouseDev>() == 32);

/// `string_descriptor` (upstream): getstring transfer state.
#[repr(C)]
struct StringDesc {
    buf: [u8; 200],
    desc: *const u8,
}

struct Inner {
    readmode: i32,
    x_min: i32,
    x_max: i32,
    y_min: i32,
    y_max: i32,
    thres: i32,
    accel: i32,
    dblclicktime: i32,
    sema: i32,
    mouse: MouseData,
    devices: [*mut MouseDev; MAXDEV],
    dev_count: i32,
}

static mut DATA: Inner = Inner {
    readmode: 0,
    x_min: 0,
    x_max: 0,
    y_min: 0,
    y_max: 0,
    thres: 0,
    accel: 0,
    dblclicktime: 0,
    sema: 0,
    mouse: MouseData {
        x: 0,
        y: 0,
        wheel: 0,
        buttons: 0,
    },
    devices: [core::ptr::null_mut(); MAXDEV],
    dev_count: 0,
};

/// RPC queue / server / buffer (upstream globals).
#[repr(C, align(16))]
struct RpcBuf([i32; 512]);
static mut RPC_BUF: RpcBuf = RpcBuf([0; 512]);
static mut RPC_QUEUE: SifRpcDataQueue = SifRpcDataQueue::new();
static mut RPC_SERVER: SifRpcServerData = SifRpcServerData::new();

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}
#[inline(never)]
fn rpc_buf_ptr() -> *mut c_void {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_BUF)) as *mut c_void
}
#[inline(never)]
fn rpc_queue_ptr() -> *mut SifRpcDataQueue {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_QUEUE))
}
#[inline(never)]
fn rpc_server_ptr() -> *mut SifRpcServerData {
    core::hint::black_box(core::ptr::addr_of_mut!(RPC_SERVER))
}

#[inline(always)]
fn abs(x: i32) -> i32 {
    if x < 0 {
        x.wrapping_neg()
    } else {
        x
    }
}

// --- usbd_macro.h equivalents over sceUsbdTransferPipe ---

/// `sceUsbdControlTransfer` (usbd_macro.h).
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

/// `sceUsbdInterruptTransfer` (usbd_macro.h).
#[inline(never)]
fn interrupt_transfer(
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

/// Descriptor walk shared by probe/connect (upstream): returns
/// (device, config, first interface, data endpoint) pointers.
#[inline(never)]
fn scan_descriptors(
    dev_id: i32,
) -> Option<(
    *const UsbDeviceDescriptor,
    *const UsbConfigDescriptor,
    *const UsbInterfaceDescriptor,
    *const UsbEndpointDescriptor,
)> {
    unsafe {
        let dev = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if dev.is_null() {
            return None;
        }
        let conf = sceUsbdScanStaticDescriptor(dev_id, dev as *mut c_void, DT_CONFIG)
            as *const UsbConfigDescriptor;
        if conf.is_null() {
            return None;
        }
        let intf = (conf as *const u8).add((*conf).b_length as usize)
            as *const UsbInterfaceDescriptor;
        let endp = (intf as *const u8).add((*intf).b_length as usize)
            as *const UsbEndpointDescriptor;
        let endp = (endp as *const u8).add((*endp).b_length as usize)
            as *const UsbEndpointDescriptor;
        Some((dev, conf, intf, endp))
    }
}

/// Probe endpoint-error print (single materialization site;
/// keeps the string's HI16/LO16 pair local for srxfixup).
#[inline(never)]
fn print_endpoint_error() {
    unsafe {
        Kprintf(b"ERROR: Endpoint not interrupt type and/or an input\n\0".as_ptr());
    }
}

/// `ps2mouse_probe` (upstream LDD probe hook).
extern "C" fn mouse_probe(dev_id: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).dev_count >= MAXDEV as i32 {
            Kprintf(b"ERROR: Maximum mouse devices reached\n\0".as_ptr());
            return 0;
        }
        let dev = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if dev.is_null() {
            Kprintf(b"ERROR: Couldn't get device descriptor\n\0".as_ptr());
            return 0;
        }
        if (*dev).b_device_class != CLASS_PER_INTERFACE || (*dev).b_num_configurations < 1 {
            return 0;
        }
        let conf = sceUsbdScanStaticDescriptor(dev_id, dev as *mut c_void, DT_CONFIG)
            as *const UsbConfigDescriptor;
        if conf.is_null() {
            Kprintf(b"ERROR: Couldn't get configuration descriptor\n\0".as_ptr());
            return 0;
        }
        if (*conf).b_num_interfaces < 1
            || (*conf).w_total_length
                < (core::mem::size_of::<UsbConfigDescriptor>()
                    + core::mem::size_of::<UsbInterfaceDescriptor>()) as u16
        {
            Kprintf(b"ERROR: No interfaces available\n\0".as_ptr());
            return 0;
        }
        let intf = (conf as *const u8).add((*conf).b_length as usize)
            as *const UsbInterfaceDescriptor;
        if (*intf).b_interface_class != CLASS_HID
            || (*intf).b_interface_sub_class != SUBCLASS_BOOT
            || (*intf).b_interface_protocol != HIDPROTO_MOUSE
            || (*intf).b_num_endpoints < 1
        {
            return 0;
        }
        let endp = (intf as *const u8).add((*intf).b_length as usize)
            as *const UsbEndpointDescriptor;
        let endp = (endp as *const u8).add((*endp).b_length as usize)
            as *const UsbEndpointDescriptor;
        if ((*endp).bm_attributes & 3) != 3 || ((*endp).b_endpoint_address & 0x80) != 0x80 {
            print_endpoint_error();
            return 0;
        }
        Kprintf(b"PS2MOUSE: Found a mouse device\n\0".as_ptr());
    }
    1
}

/// `usb_getstring` (upstream): async string descriptor fetch.
#[inline(never)]
fn usb_getstring(endp: i32, index: u8, desc: *const u8) {
    unsafe {
        let data_ptr = AllocSysMemory(
            0,
            core::mem::size_of::<StringDesc>() as i32,
            core::ptr::null_mut(),
        ) as *mut StringDesc;
        if !data_ptr.is_null() {
            (*data_ptr).desc = desc;
            let ret = control_transfer(
                endp,
                DIR_IN,
                REQ_GET_DESCRIPTOR,
                ((DT_STRING as i32) << 8) | index as i32,
                0,
                (core::mem::size_of::<StringDesc>() - 4) as i32,
                data_ptr as *mut c_void,
                mouse_getstring_set,
                data_ptr as *mut c_void,
            );
            if ret != RC_OK {
                Kprintf(b"PS2MOUSE: Error sending string descriptor request\n\0".as_ptr());
                FreeSysMemory(data_ptr as *mut c_void);
            }
        }
    }
}

/// `ps2mouse_getstring_set` (upstream done callback).
extern "C" fn mouse_getstring_set(result: i32, bytes: i32, arg: *mut c_void) {
    unsafe {
        if result == RC_OK {
            let sd = arg as *const StringDesc;
            let mut string = [0u8; 50];
            let count = ((bytes - 2) / 2).max(0).min(49);
            let mut i = 0;
            while i < count {
                let w = ((*sd).buf.as_ptr().add(2 + 2 * i as usize) as *const u16)
                    .read_unaligned();
                *string.as_mut_ptr().add(i as usize) = (w & 0xFF) as u8;
                i += 1;
            }
            Kprintf(
                b"%s: %s\n\0".as_ptr(),
                (*sd).desc,
                string.as_ptr(),
            );
        }
        FreeSysMemory(arg);
    }
}

/// `ps2mouse_config_set` (upstream done callback).
extern "C" fn mouse_config_set(result: i32, bytes: i32, arg: *mut c_void) {
    if result != RC_OK {
        unsafe {
            Kprintf(
                b"PS2MOUSE: Configuration set error res %d, bytes %d, arg %p\n\0".as_ptr(),
                result,
                bytes,
                arg as *const c_void,
            );
        }
        return;
    }
    unsafe {
        let dev = arg as *mut MouseDev;
        if !dev.is_null() {
            let data_endp = (*dev).data_endp;
            let packet_size = (*dev).packet_size;
            interrupt_transfer(
                data_endp,
                core::ptr::addr_of_mut!((*dev).data) as *mut c_void,
                packet_size,
                mouse_data_recv,
                arg,
            );
        }
    }
}

/// `ps2mouse_connect` (upstream LDD connect hook).
extern "C" fn mouse_connect(dev_id: i32) -> i32 {
    unsafe {
        let (dev, conf, _intf, endp) = match scan_descriptors(dev_id) {
            Some(t) => t,
            None => {
                Kprintf(b"ERROR: Couldn't get device descriptor\n\0".as_ptr());
                return 1;
            }
        };
        let curr_dev = AllocSysMemory(
            0,
            core::mem::size_of::<MouseDev>() as i32,
            core::ptr::null_mut(),
        ) as *mut MouseDev;
        if curr_dev.is_null() {
            Kprintf(b"ERROR: Couldn't allocate a device point for the mouse\n\0".as_ptr());
            return 1;
        }
        (*curr_dev).config_endp = sceUsbdOpenPipe(dev_id, core::ptr::null());
        (*curr_dev).data_endp = sceUsbdOpenPipe(dev_id, endp);
        let mut packet_size = ((*endp).w_max_packet_size_lb as i32)
            | (((*endp).w_max_packet_size_hb as i32) << 8);
        if packet_size as u32 > core::mem::size_of::<MouseDataRecv>() as u32 {
            packet_size = core::mem::size_of::<MouseDataRecv>() as i32;
        }
        (*curr_dev).packet_size = packet_size;
        (*curr_dev).dev_id = dev_id;
        (*curr_dev).data = MouseDataRecv::default();
        (*curr_dev).timer = [0; MAXBUTTONS];

        if (*dev).i_manufacturer != 0 {
            usb_getstring(
                (*curr_dev).config_endp,
                (*dev).i_manufacturer,
                b"Mouse Manufacturer\0".as_ptr(),
            );
        }
        if (*dev).i_product != 0 {
            usb_getstring(
                (*curr_dev).config_endp,
                (*dev).i_product,
                b"Mouse Product\0".as_ptr(),
            );
        }

        let d = data();
        let mut inserted = false;
        let mut dev_loop = 0usize;
        while dev_loop < MAXDEV {
            if (*(*d).devices.as_ptr().add(dev_loop)).is_null() {
                (*d).devices.as_mut_ptr().add(dev_loop).write(curr_dev);
                inserted = true;
                break;
            }
            dev_loop += 1;
        }
        if !inserted {
            Kprintf(b"ERROR: Device Weirdness!!\n\0".as_ptr());
            return 1;
        }

        sceUsbdSetPrivateData(dev_id, curr_dev as *mut c_void);
        // sceUsbdSetConfiguration (usbd_macro.h equivalent).
        control_transfer(
            (*curr_dev).config_endp,
            0, // USB_DIR_OUT | USB_RECIP_DEVICE
            REQ_SET_CONFIGURATION,
            (*conf).b_configuration_value as i32,
            0,
            0,
            core::ptr::null_mut(),
            mouse_config_set,
            curr_dev as *mut c_void,
        );
        (*d).dev_count += 1;
        Kprintf(b"PS2MOUSE: Connected device\n\0".as_ptr());
    }
    0
}

/// `ps2mouse_disconnect` (upstream LDD disconnect hook).
extern "C" fn mouse_disconnect(dev_id: i32) -> i32 {
    unsafe {
        let d = data();
        let mut dev_loop = 0usize;
        while dev_loop < MAXDEV {
            let cur = *(*d).devices.as_ptr().add(dev_loop);
            if !cur.is_null() && (*cur).dev_id == dev_id {
                (*d).dev_count -= 1;
                FreeSysMemory(cur as *mut c_void);
                (*d).devices.as_mut_ptr().add(dev_loop).write(core::ptr::null_mut());
                Kprintf(b"PS2MOUSE: Disconnected device\n\0".as_ptr());
                break;
            }
            dev_loop += 1;
        }
    }
    0
}

/// `ps2mouse_data_recv` (upstream done callback): accumulate
/// motion/buttons (with double-click synthesis), then re-arm.
extern "C" fn mouse_data_recv(result: i32, bytes: i32, arg: *mut c_void) {
    if result != RC_OK && result != RC_DATAOVER {
        unsafe {
            Kprintf(
                b"PS2MOUSE: Data Recv set res %d, bytes %d, arg %p\n\0".as_ptr(),
                result,
                bytes,
                arg as *const c_void,
            );
        }
        return;
    }
    unsafe {
        let dev = arg as *mut MouseDev;
        if dev.is_null() {
            return;
        }
        let d = data();
        WaitSema((*d).sema);
        let mut mx = (*dev).data.x as i32;
        let mut my = (*dev).data.y as i32;
        if abs(mx) >= (*d).thres {
            mx = mx.wrapping_mul((*d).accel) >> 16;
        }
        if abs(my) >= (*d).thres {
            my = my.wrapping_mul((*d).accel) >> 16;
        }
        (*d).mouse.x = (*d).mouse.x.wrapping_add(mx);
        (*d).mouse.y = (*d).mouse.y.wrapping_add(my);
        (*d).mouse.wheel = (*d).mouse.wheel.wrapping_add((*dev).data.wheel as i32);
        let mut button_data: u32 = 0;
        let mut button_loop = 0usize;
        while button_loop < MAXBUTTONS {
            let curr_button: u32 = 1 << button_loop;
            if ((*d).mouse.buttons & curr_button) == 0
                && ((*dev).data.buttons as u32 & curr_button) != 0
            {
                let mut t = SysClock { lo: 0, hi: 0 };
                let mut sec: u32 = 0;
                let mut usec: u32 = 0;
                GetSystemTime(&mut t);
                SysClock2USec(&t, &mut sec, &mut usec);
                let msec: i32 = (sec.wrapping_mul(1000)).wrapping_add(usec / 1000) as i32;
                let timer = (*dev).timer.as_ptr().add(button_loop);
                if *timer != 0 {
                    if (msec as u32).wrapping_sub(*timer) < (*d).dblclicktime as u32 {
                        button_data |= 1 << (button_loop + 8);
                        *(*dev).timer.as_mut_ptr().add(button_loop) = 0;
                    } else {
                        *(*dev).timer.as_mut_ptr().add(button_loop) = msec as u32;
                    }
                } else {
                    *(*dev).timer.as_mut_ptr().add(button_loop) = msec as u32;
                }
            }
            button_loop += 1;
        }
        (*d).mouse.buttons = (*dev).data.buttons as u32 | button_data;
        if (*d).readmode == READMODE_ABS {
            if (*d).mouse.x < (*d).x_min {
                (*d).mouse.x = (*d).x_min;
            }
            if (*d).mouse.x > (*d).x_max {
                (*d).mouse.x = (*d).x_max;
            }
            if (*d).mouse.y < (*d).y_min {
                (*d).mouse.y = (*d).y_min;
            }
            if (*d).mouse.y > (*d).y_max {
                (*d).mouse.y = (*d).y_max;
            }
        }
        SignalSema((*d).sema);
        let data_endp = (*dev).data_endp;
        let packet_size = (*dev).packet_size;
        interrupt_transfer(
            data_endp,
            core::ptr::addr_of_mut!((*dev).data) as *mut c_void,
            packet_size,
            mouse_data_recv,
            arg,
        );
    }
}

/// `sceUsbdLddOps` record (upstream `mouse_driver`).
static mut MOUSE_DRIVER: LddOps = LddOps {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    name: b"PS2Mouse\0".as_ptr(),
    probe: Some(mouse_probe),
    connect: Some(mouse_connect),
    disconnect: Some(mouse_disconnect),
    reserved1: 0,
    reserved2: 0,
    reserved3: 0,
    reserved4: 0,
    reserved5: 0,
    gp: core::ptr::null_mut(),
};

#[inline(never)]
fn mouse_driver_ptr() -> *mut LddOps {
    core::hint::black_box(core::ptr::addr_of_mut!(MOUSE_DRIVER))
}

/// `ps2mouse_init` (upstream).
#[inline(never)]
fn ps2mouse_init() -> i32 {
    unsafe {
        let d = data();
        let s = IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*d).sema = CreateSema(&s as *const IopSema as *const c_void);
        if (*d).sema <= 0 {
            Kprintf(b"ERROR: Couldn't create ps2mouse sema\n\0".as_ptr());
            return 1;
        }
        if sceUsbdRegisterLdd(mouse_driver_ptr()) >= 0 {
            (*d).mouse = MouseData::default();
            (*d).devices = [core::ptr::null_mut(); MAXDEV];
            (*d).dev_count = 0;
            (*d).readmode = READMODE_DIFF;
            (*d).x_min = -1000000;
            (*d).x_max = 1000000;
            (*d).y_min = -1000000;
            (*d).y_max = 1000000;
            (*d).dblclicktime = DEFDBLCLICK;
            (*d).accel = DEFACCEL;
            (*d).thres = DEFTHRES;
            return 0;
        }
        Kprintf(b"ERROR: Couldn't register ps2mouse driver\n\0".as_ptr());
    }
    1
}

// --- RPC handlers (upstream do_ps2mouse_*) ---

#[inline(never)]
fn buf_u32(buffer: *mut c_void, idx: usize) -> u32 {
    unsafe { ((buffer as *const u8).add(idx * 4) as *const u32).read_unaligned() }
}
#[inline(never)]
fn buf_i32(buffer: *mut c_void, idx: usize) -> i32 {
    buf_u32(buffer, idx) as i32
}
#[inline(never)]
fn set_buf_u32(buffer: *mut c_void, idx: usize, v: u32) {
    unsafe {
        ((buffer as *mut u8).add(idx * 4) as *mut u32).write_unaligned(v);
    }
}

extern "C" fn rpc_command_handler(command: i32, buffer: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let d = data();
        match command {
            CMD_READ => {
                core::ptr::copy_nonoverlapping(
                    core::ptr::addr_of!((*d).mouse) as *const u8,
                    buffer as *mut u8,
                    core::mem::size_of::<MouseData>(),
                );
                if (*d).readmode == READMODE_DIFF {
                    (*d).mouse.x = 0;
                    (*d).mouse.y = 0;
                    (*d).mouse.wheel = 0;
                    (*d).mouse.buttons &= 0xFF;
                } else {
                    (*d).mouse.wheel = 0;
                    (*d).mouse.buttons &= 0xFF;
                }
            }
            CMD_SETREADMODE => {
                let mode = buf_u32(buffer, 0) as i32;
                if mode != (*d).readmode {
                    if mode != READMODE_DIFF && mode != READMODE_ABS {
                        Kprintf(b"ERROR: Invalid readmode\n\0".as_ptr());
                    } else {
                        (*d).mouse = MouseData::default();
                        (*d).readmode = mode;
                        if mode == READMODE_ABS {
                            (*d).mouse.x = (*d).x_min;
                            (*d).mouse.y = (*d).y_min;
                        }
                    }
                }
            }
            CMD_GETREADMODE => set_buf_u32(buffer, 0, (*d).readmode as u32),
            CMD_SETTHRES => (*d).thres = buf_u32(buffer, 0) as i32,
            CMD_GETTHRES => set_buf_u32(buffer, 0, (*d).thres as u32),
            CMD_SETACCEL => (*d).accel = buf_u32(buffer, 0) as i32,
            CMD_GETACCEL => set_buf_u32(buffer, 0, (*d).accel as u32),
            CMD_SETBOUNDARY => {
                let v0 = buf_i32(buffer, 0);
                let v1 = buf_i32(buffer, 1);
                let v2 = buf_i32(buffer, 2);
                let v3 = buf_i32(buffer, 3);
                if v0 < v1 {
                    (*d).x_min = v0;
                    (*d).x_max = v1;
                }
                if v2 < v3 {
                    (*d).y_min = v2;
                    (*d).y_max = v3;
                }
                if (*d).readmode == READMODE_ABS {
                    (*d).mouse.x = (*d).x_min;
                    (*d).mouse.y = (*d).y_min;
                }
            }
            CMD_GETBOUNDARY => {
                set_buf_u32(buffer, 0, (*d).x_min as u32);
                set_buf_u32(buffer, 1, (*d).x_max as u32);
                set_buf_u32(buffer, 2, (*d).y_min as u32);
                set_buf_u32(buffer, 3, (*d).y_max as u32);
            }
            CMD_SETPOSITION => {
                let px = buf_i32(buffer, 0);
                let py = buf_i32(buffer, 1);
                WaitSema((*d).sema);
                if px < (*d).x_min {
                    (*d).mouse.x = (*d).x_min;
                } else if px > (*d).x_max {
                    (*d).mouse.x = (*d).x_max;
                } else {
                    (*d).mouse.x = px;
                }
                if py < (*d).y_min {
                    (*d).mouse.y = (*d).y_min;
                } else if py > (*d).y_max {
                    (*d).mouse.y = (*d).y_max;
                } else {
                    (*d).mouse.y = py;
                }
                SignalSema((*d).sema);
            }
            CMD_RESET => {
                (*d).mouse = MouseData::default();
                if (*d).readmode == READMODE_ABS {
                    (*d).mouse.x = (*d).x_min;
                    (*d).mouse.y = (*d).y_min;
                }
            }
            CMD_ENUM => set_buf_u32(buffer, 0, (*d).dev_count as u32),
            CMD_SETDBLCLICKTIME => (*d).dblclicktime = buf_u32(buffer, 0) as i32,
            CMD_GETDBLCLICKTIME => set_buf_u32(buffer, 0, (*d).dblclicktime as u32),
            CMD_GETVERSION => set_buf_u32(buffer, 0, PS2MOUSE_VERSION),
            _ => {
                Kprintf(b"Unknown PS2MOUSE command %ld\n\0".as_ptr(), command);
            }
        }
    }
    buffer
}

/// `rpcMainThread` (upstream).
extern "C" fn rpc_main_thread(_param: *mut c_void) {
    unsafe {
        sceSifInitRpc(0);
        Kprintf(b"PS2MOUSE - USB Mouse Library\n\0".as_ptr());
        let qd = rpc_queue_ptr();
        sceSifSetRpcQueue(qd, GetThreadId());
        let handler: SifRpcFunc = rpc_command_handler;
        sceSifRegisterRpc(
            rpc_server_ptr(),
            RPC_ID,
            handler,
            rpc_buf_ptr(),
            None,
            core::ptr::null_mut(),
            qd,
        );
        sceSifRpcLoop(qd);
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let _ = ps2mouse_init();
    let param = IopThread {
        attr: 0x0200_0000, // TH_C
        option: 0,
        func: rpc_main_thread as *const c_void,
        stack_size: 0x800,
        priority: 40,
    };
    unsafe {
        let th = CreateThread(&param as *const IopThread as *mut c_void);
        if th > 0 {
            StartThread(th, core::ptr::null_mut());
            return MODULE_RESIDENT_END;
        }
    }
    MODULE_NO_RESIDENT_END
}
