//! PS2Cam USB camera driver (ps2sdk `iop/usb/camera`
//! port, Academic Free License 2.0 upstream): LDD
//! `ps2cam` over usbd matching EyeToy 1–4 and the D-Link
//! VisualStream (vendor-specific class), plus the
//! `0x00FD002` RPC server (commands 40–50) the EE
//! `prussia_devices::camera` client drives. Like
//! upstream there is **no export table**: the entry only
//! registers the LDD, creates the `ps2cam_sema` mutex
//! (initial/max 1) and spawns the RPC thread.
//!
//! Register programming uses the `usbd_macro.h`
//! equivalents over `sceUsbdTransferPipe` with a stack
//! `UsbDeviceRequest` (same pattern as the mouse crate);
//! every control transfer waits on `ps2cam_sema`, whose
//! callback signals it — upstream's exact discipline,
//! including the `ret != USB_RC_OK(0)` checks.
//!
//! Faithfully preserved upstream quirks (documented):
//! - `PS2CamGetDeviceCount` accumulates into a function
//!   static that is never reset (repeated calls grow).
//! - `PS2CamSetDeviceBandwidth` prints the packet size
//!   mislabelled as `bandwidth =%d`.
//! - `PS2CamCamCheckAutoLaunch`/`camDisableAutoLaunch`
//!   are stubs/copy-paste upstream; only ClearSnapButton
//!   and EnableAutoLaunch (same body) are kept reachable.
//!
//! Safety deviations: null descriptor scans in
//! probe/connect and a null `cam` in disconnect return
//! quietly instead of dereferencing (upstream crashes);
//! `GetDeviceInfo`'s stack struct is zero-initialised
//! (upstream leaves untouched tail bytes uninitialised).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o camera.irx target/iop/release/prussia_iop_usb_camera`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateSema, CreateThread, DeleteThread, FreeSysMemory, GetThreadId, Kprintf,
    SignalSema, StartThread, WaitSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceSifInitRpc, sceSifRegisterRpc, sceSifRpcLoop, sceSifSetRpcQueue, sceUsbdClosePipe,
    sceUsbdOpenPipe, sceUsbdRegisterLdd, sceUsbdScanStaticDescriptor, sceUsbdTransferPipe,
    LddOps, SifRpcDataQueue, SifRpcFunc, SifRpcServerData, UsbConfigDescriptor,
    UsbDeviceDescriptor, UsbDeviceRequest, UsbEndpointDescriptor, UsbInterfaceDescriptor,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("PS2 USB camera driver", 1, 1);

/// `BIND_RPC_ID`.
const BIND_RPC_ID: i32 = 0x00FD_002;
const DRIVER_VERSION_MAJOR: i32 = 1;
const DRIVER_VERSION_MINOR: i32 = 0;

const MAX_CAM_DEVICE: usize = 2;
const MAX_CAM_DEVICE_HANDLE: usize = 2;

const DT_DEVICE: u8 = 1;
const DT_CONFIG: u8 = 2;
const DT_STRING: u8 = 3;
const DT_INTERFACE: u8 = 4;
const CLASS_VENDOR_SPEC: u8 = 0xFF;

const REQ_GET_DESCRIPTOR: u8 = 6;
const REQ_SET_CONFIGURATION: u8 = 9;
const REQ_SET_INTERFACE: u8 = 11;

const DIR_OUT: u8 = 0x00;
const DIR_IN: u8 = 0x80;
const TYPE_VENDOR: u8 = 0x40;
const RECIP_DEVICE: u8 = 0;
const RECIP_INTERFACE: u8 = 1;

const RC_OK: i32 = 0;

const VEND_SONY: u16 = 0x054C;
const VEND_DLINK: u16 = 0x05A9;
const PROD_EYETOY: u16 = 0x0154;
const PROD_EYETOY2: u16 = 0x0155;
const PROD_EYETOY3: u16 = 0x0156;
const PROD_EYETOY4: u16 = 0x0157;
const PROD_VISUALSTREAM: u16 = 0x8519;

// EyeToy registers (ps2cam.h).
const IREG_H_SIZE: u8 = 0x10;
const IREG_V_SIZE: u8 = 0x11;
const IREG_X_OFFSETL: u8 = 0x12;
const IREG_X_OFFSETH: u8 = 0x13;
const IREG_Y_OFFSETL: u8 = 0x14;
const IREG_Y_OFFSETH: u8 = 0x15;
const IREG_DIVIDER: u8 = 0x16;
const IREG_DFR: u8 = 0x20;
const IREG_FRAR: u8 = 0x22;
const IREG_FORMAT: u8 = 0x25;
const CREG_RESET1: u8 = 0x51;
const CREG_EN_CLK0: u8 = 0x53;
const CREG_EN_CLK1: u8 = 0x54;
const CREG_AUDIO_CLK: u8 = 0x55;
const CREG_SNAPSHOT: u8 = 0x57;
const CREG_PWDN: u8 = 0x5D;
const CREG_CAMERA_CLK: u8 = 0x59;
const GPIO_DATA_OUT0: u8 = 0x71;
const GPIO_IO_CTRL0: u8 = 0x72;

const ALT_SIZE_0: i32 = 0;
const ALT_SIZE_384: i32 = 1;
const ALT_SIZE_512: i32 = 2;
const ALT_SIZE_768: i32 = 3;
const ALT_SIZE_896: i32 = 4;

const STATUS_NOTCONNECTED: i32 = 0;
const STATUS_CONNECTED: i32 = 1;
const STATUS_CONNECTEDREADY: i32 = 2;

const CONFIG_DIMENSION: u32 = 0x1;
const CONFIG_OFFSET: u32 = 0x2;
const CONFIG_DIVIDER: u32 = 0x4;
const CONFIG_FRAMERATE: u32 = 0x8;

const ERR_NOTINIT: i32 = -20;
const ERR_INVALIDDEVICE: i32 = -21;
const ERR_COMMUNKNOWN: i32 = -22;
const ERR_DEVNOTREADY: i32 = -23;
const ERR_NODEVICE: i32 = -24;
const ERR_BADRANGE: i32 = -25;
const ERR_UNKNOWN: i32 = -26;
const ERR_MAXHANDLE: i32 = -27;
const ERR_BADHANDLE: i32 = -28;
const ERR_DISCONNECTED: i32 = -29;

/// `CAMERA_DEVICE` (ps2cam.h), 40 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct CameraDevice {
    device_id: i32,
    config_id: i32,
    status: i32,
    bandwidth: i32,
    stream_pocket_size: i32,
    controll: i32,
    stream: i32,
    result: i32,
    bytes: i32,
    arg: *mut c_void,
}

impl CameraDevice {
    const fn new() -> Self {
        Self {
            device_id: 0,
            config_id: 0,
            status: 0,
            bandwidth: 0,
            stream_pocket_size: 0,
            controll: 0,
            stream: 0,
            result: 0,
            bytes: 0,
            arg: core::ptr::null_mut(),
        }
    }
}

/// `PS2CAM_DEVICE_HANDLE`, 12 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct CamHandle {
    fd: i32,
    status: i32,
    cam: *mut CameraDevice,
}

impl CamHandle {
    const fn new() -> Self {
        Self {
            fd: 0,
            status: 0,
            cam: core::ptr::null_mut(),
        }
    }
}

/// `PS2CAM_DEVICE_INFO`, 88 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct DeviceInfo {
    ssize: u32,
    vendor_id: u16,
    product_id: u16,
    vendor_name: [u8; 32],
    product_name: [u8; 32],
    model: [u8; 16],
}

const _: () = assert!(core::mem::size_of::<DeviceInfo>() == 88);

impl DeviceInfo {
    const fn new() -> Self {
        Self {
            ssize: 0,
            vendor_id: 0,
            product_id: 0,
            vendor_name: [0; 32],
            product_name: [0; 32],
            model: [0; 16],
        }
    }
}

/// `PS2CAM_DEVICE_CONFIG`, 20 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct DeviceConfig {
    ssize: u32,
    mask: u32,
    width: u16,
    height: u16,
    x_offset: u16,
    y_offset: u16,
    h_divider: u8,
    v_divider: u8,
    framerate: u16,
}

const _: () = assert!(core::mem::size_of::<DeviceConfig>() == 20);

/// 896-byte packet staging buffer (16-aligned upstream).
#[repr(C, align(16))]
struct PacketBuf([u8; 896]);

/// `UsbStringDescriptor` head over the 50-byte static.
#[repr(C)]
struct StringDesc {
    b_length: u8,
    b_descriptor_type: u8,
    w_data: [u16; 24],
}

struct Inner {
    qd: SifRpcDataQueue,
    sd: SifRpcServerData,
    rpc_buffer: [i32; 1024],
    maintain_thread: i32,
    campacket: PacketBuf,
    irx_initialized: u8,
    ps2cam_sema: i32,
    camera: [CameraDevice; MAX_CAM_DEVICE],
    cam_handle: [CamHandle; MAX_CAM_DEVICE_HANDLE],
    read_rslt: i32,
    read_byts: i32,
    dev_count_accum: i32,
    string_buff: [u8; 50],
}

static mut DATA: Inner = Inner {
    qd: SifRpcDataQueue::new(),
    sd: SifRpcServerData::new(),
    rpc_buffer: [0; 1024],
    maintain_thread: 0,
    campacket: PacketBuf([0; 896]),
    irx_initialized: 0,
    ps2cam_sema: 0,
    camera: [CameraDevice::new(); MAX_CAM_DEVICE],
    cam_handle: [CamHandle::new(); MAX_CAM_DEVICE_HANDLE],
    read_rslt: 0,
    read_byts: 0,
    dev_count_accum: 0,
    string_buff: [0; 50],
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn sema_arg() -> *mut c_void {
    unsafe { core::ptr::addr_of_mut!((*data()).ps2cam_sema) as *mut c_void }
}

#[inline(never)]
fn wait_sema() {
    unsafe { WaitSema((*data()).ps2cam_sema) };
}

#[inline(never)]
fn signal_sema() {
    unsafe { SignalSema((*data()).ps2cam_sema) };
}

// --- usbd_macro.h equivalents over sceUsbdTransferPipe ---

type UsbdDoneCallback = extern "C" fn(i32, i32, *mut c_void);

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

/// `sceUsbdSetConfiguration` (usbd_macro.h).
#[inline(never)]
fn set_configuration(ep_id: i32, config: i32, done_cb: UsbdDoneCallback, arg: *mut c_void) -> i32 {
    control_transfer(
        ep_id,
        DIR_OUT | RECIP_DEVICE,
        REQ_SET_CONFIGURATION,
        config,
        0,
        0,
        core::ptr::null_mut(),
        done_cb,
        arg,
    )
}

/// `sceUsbdSetInterface` (usbd_macro.h).
#[inline(never)]
fn set_interface(ep_id: i32, interface: i32, alt: i32, done_cb: UsbdDoneCallback, arg: *mut c_void) -> i32 {
    control_transfer(
        ep_id,
        DIR_OUT | RECIP_INTERFACE,
        REQ_SET_INTERFACE,
        alt,
        interface,
        0,
        core::ptr::null_mut(),
        done_cb,
        arg,
    )
}

/// `sceUsbdIsochronousTransfer` (usbd_macro.h).
#[inline(never)]
fn iso_transfer(
    ep_id: i32,
    dataptr: *mut c_void,
    len: i32,
    delta: i32,
    done_cb: UsbdDoneCallback,
    arg: *mut c_void,
) -> i32 {
    unsafe {
        sceUsbdTransferPipe(
            ep_id,
            dataptr,
            len as u32,
            delta as *mut c_void,
            done_cb as *const c_void as *mut c_void,
            arg,
        )
    }
}

// --- callbacks ---

extern "C" fn cam_callback(result: i32, bytes: i32, _arg: *mut c_void) {
    if result != 0 {
        unsafe {
            Kprintf(
                b"callback: result= %d, bytes= %d\n\0".as_ptr(),
                result,
                bytes,
            );
        }
    }
    signal_sema();
}

extern "C" fn read_data_callback(result: i32, bytes: i32, _arg: *mut c_void) {
    unsafe {
        let d = data();
        (*d).read_rslt = result;
        (*d).read_byts = bytes;
    }
    signal_sema();
}

// --- register primitives ---

#[inline(never)]
unsafe fn set_reg8(dev: *mut CameraDevice, reg_id: u8, value: u8) -> i32 {
    let mut v = value;
    wait_sema();
    let ret = control_transfer(
        (*dev).controll,
        TYPE_VENDOR | RECIP_DEVICE,
        1,
        0,
        reg_id as i32,
        1,
        &mut v as *mut u8 as *mut c_void,
        cam_callback,
        sema_arg(),
    );
    let ret = if ret != RC_OK {
        Kprintf(b"sceUsbdControlTransfer failed in 'setReg8'.\n\0".as_ptr());
        -1
    } else {
        wait_sema();
        ret
    };
    signal_sema();
    ret
}

#[inline(never)]
unsafe fn get_reg8(dev: *mut CameraDevice, reg_id: u8, value: *mut u8) -> i32 {
    wait_sema();
    let ret = control_transfer(
        (*dev).controll,
        DIR_IN | TYPE_VENDOR | RECIP_DEVICE,
        1,
        0,
        reg_id as i32,
        1,
        value as *mut c_void,
        cam_callback,
        sema_arg(),
    );
    let ret = if ret != RC_OK {
        Kprintf(b"sceUsbdControlTransfer failed in 'getRegValue'.\n\0".as_ptr());
        -1
    } else {
        wait_sema();
        ret
    };
    signal_sema();
    ret
}

#[inline(never)]
unsafe fn set_reg8_mask(dev: *mut CameraDevice, reg_id: u8, value: u8, mask: u8) -> i32 {
    let mut current: u8 = 0;
    if get_reg8(dev, reg_id, &mut current) < 0 {
        return -1;
    }
    let final_val = (current & !mask) | (value & mask);
    set_reg8(dev, reg_id, final_val)
}

#[allow(dead_code)]
unsafe fn set_reg16(dev: *mut CameraDevice, reg_id: u8, value: u16) -> i32 {
    let mut v = value;
    wait_sema();
    let ret = control_transfer(
        (*dev).controll,
        TYPE_VENDOR | RECIP_DEVICE,
        1,
        0,
        reg_id as i32,
        2,
        &mut v as *mut u16 as *mut c_void,
        cam_callback,
        sema_arg(),
    );
    if ret != RC_OK {
        Kprintf(b"Usb: setReg16 Error (%d)\n\0".as_ptr(), ret);
    } else {
        wait_sema();
    }
    signal_sema();
    0
}

/// `camSetDIVIDER` macro (ps2cam.h).
#[inline(never)]
unsafe fn cam_set_divider(dev: *mut CameraDevice, hdiv: u8, en_lpf: u8, vdiv: u8, en_sa: u8) {
    set_reg8(
        dev,
        IREG_DIVIDER,
        (hdiv << 0) | (en_lpf << 3) | (vdiv << 4) | (en_sa << 7),
    );
}

#[inline(never)]
unsafe fn get_device_string(dev: *mut CameraDevice, index: i32, str_out: *mut u8, strmax: i32) {
    let d = data();
    let buff = (*d).string_buff.as_mut_ptr();
    wait_sema();
    let ret = control_transfer(
        (*dev).controll,
        0x80,
        REQ_GET_DESCRIPTOR,
        ((DT_STRING as i32) << 8) | index,
        0,
        50,
        buff as *mut c_void,
        cam_callback,
        sema_arg(),
    );
    if ret != RC_OK {
        Kprintf(b"Usb: Error getting string (%d)\n\0".as_ptr(), ret);
    } else {
        wait_sema();
        let sd = buff as *const StringDesc;
        let blen = (*sd).b_length as i32;
        if blen >= 4 {
            let nglyph = ((blen - 4) / 2).min(strmax - 1);
            let mut i = 0i32;
            while i < nglyph {
                let w = *(*sd).w_data.as_ptr().add(i as usize);
                *str_out.add(i as usize) = (w & 0xFF) as u8;
                *str_out.add(i as usize + 1) = 0;
                i += 1;
            }
        }
    }
    signal_sema();
}

#[inline(never)]
unsafe fn select_interface(dev: *mut CameraDevice, interface: i32, alt: i32) -> i32 {
    wait_sema();
    let ret = set_interface((*dev).controll, interface, alt, cam_callback, sema_arg());
    if ret != RC_OK {
        Kprintf(b"Usb: PS2CamSelectInterface  Error...\n\0".as_ptr());
    } else {
        wait_sema();
    }
    signal_sema();
    ret
}

#[inline(never)]
unsafe fn set_device_configuration(dev: *mut CameraDevice, id: i32) {
    wait_sema();
    let ret = set_configuration((*dev).controll, id, cam_callback, sema_arg());
    if ret != RC_OK {
        Kprintf(b"Usb: Error sending set_configuration\n\0".as_ptr());
    } else {
        wait_sema();
    }
    signal_sema();
}

// --- stream helpers ---

#[inline(never)]
unsafe fn cam_reset_device(dev: *mut CameraDevice) {
    set_reg8(dev, CREG_RESET1, 0x0f);
    set_reg8(dev, CREG_RESET1, 0x00);
}

#[inline(never)]
unsafe fn cam_enable_system(dev: *mut CameraDevice) {
    set_reg8(dev, 0x5a, 0x6d);
    set_reg8(dev, 0x53, 0x9b);
    set_reg8(dev, 0x54, 0x0f);
    set_reg8(dev, 0x5d, 0x03);
    set_reg8(dev, 0x49, 0x01);
    set_reg8(dev, 0x48, 0x00);
}

#[inline(never)]
unsafe fn cam_set_usb_init(dev: *mut CameraDevice) {
    set_reg8(dev, 0x51, 0x0f);
    set_reg8(dev, 0x51, 0x00);
    set_reg8(dev, 0x22, 0x00);
}

#[inline(never)]
unsafe fn cam_turn_on_red_led(dev: *mut CameraDevice) {
    set_reg8_mask(dev, GPIO_DATA_OUT0, 0x01, 0x01);
}

#[inline(never)]
unsafe fn cam_turn_off_red_led(dev: *mut CameraDevice) {
    set_reg8_mask(dev, GPIO_DATA_OUT0, 0x00, 0x01);
}

#[inline(never)]
unsafe fn cam_start_stream(dev: *mut CameraDevice) {
    set_reg8(dev, CREG_RESET1, 0x00);
}

#[inline(never)]
unsafe fn cam_stop_stream(dev: *mut CameraDevice) {
    set_reg8(dev, CREG_RESET1, 0x0f);
}

#[allow(dead_code)]
#[inline(never)]
unsafe fn cam_enable_auto_launch(dev: *mut CameraDevice) {
    set_reg8(dev, CREG_SNAPSHOT, 23);
}

#[allow(dead_code)]
#[inline(never)]
unsafe fn cam_clear_snap_button(dev: *mut CameraDevice) {
    set_reg8_mask(dev, CREG_SNAPSHOT, 03, 02);
}

#[inline(never)]
unsafe fn read_data(dev: *mut CameraDevice, addr: *mut c_void, size: i32) -> i32 {
    wait_sema();
    let ret = iso_transfer((*dev).stream, addr, size, 0, read_data_callback, sema_arg());
    if ret != RC_OK {
        Kprintf(b"Usb: Error sending sceUsbdIsochronousTransfer\n\0".as_ptr());
        signal_sema();
        return -1;
    }
    wait_sema();
    signal_sema();
    (*data()).read_byts
}

/// `PS2CamSetDeviceDefaults` (upstream register storm).
#[inline(never)]
unsafe fn set_device_defaults(dev: *mut CameraDevice) {
    cam_reset_device(dev);
    cam_stop_stream(dev);
    cam_enable_system(dev);
    set_reg8(dev, GPIO_IO_CTRL0, 0xee);
    cam_set_usb_init(dev);
    cam_turn_off_red_led(dev);
    set_reg8(dev, CREG_PWDN, 0x03);
    set_reg8(dev, CREG_EN_CLK0, 0x9f);
    set_reg8(dev, CREG_EN_CLK1, 0x0f);
    set_reg8(dev, 0xa2, 0x20);
    set_reg8(dev, 0xa3, 0x18);
    set_reg8(dev, 0xa4, 0x04);
    set_reg8(dev, 0xa5, 0x28);
    set_reg8(dev, 0x37, 0x00);
    set_reg8(dev, CREG_AUDIO_CLK, 0x02);
    set_reg8(dev, IREG_FRAR, 0x1f);
    set_reg8(dev, 0x17, 0x50);
    set_reg8(dev, 0x37, 0x00);
    set_reg8(dev, 0x40, 0xff);
    set_reg8(dev, 0x46, 0x00);
    set_reg8(dev, CREG_CAMERA_CLK, 0x04);
    // "my Y Enhancement" (upstream comment).
    set_reg8(dev, 0xa8, 0x00);
    set_reg8(dev, 0xa9, 0x20);
    set_reg8(dev, 0xaa, 0x00);
    // 8-bit input mode.
    set_reg8_mask(dev, IREG_DFR, 0x10, 0x10);
    // 320x240.
    set_reg8(dev, IREG_H_SIZE, (320 >> 4) as u8);
    set_reg8(dev, IREG_V_SIZE, (240 >> 3) as u8);
    set_reg8(dev, IREG_X_OFFSETL, 0x00);
    set_reg8(dev, IREG_X_OFFSETH, 0x00);
    set_reg8(dev, IREG_Y_OFFSETL, 0x00);
    set_reg8(dev, IREG_Y_OFFSETH, 0x00);
    cam_set_divider(dev, 1, 0, 1, 0);
    set_reg8(dev, IREG_FORMAT, 0x03);
    set_reg8(dev, 0x26, 0x00);
    // 30 fps.
    set_reg8(dev, 0xa4, 0x0c);
    set_reg8(dev, 0x23, 0xff);
    cam_start_stream(dev);
}

// --- LDD hooks ---

extern "C" fn cam_probe(dev_id: i32) -> i32 {
    unsafe {
        let d = data();
        let mut count = 0i32;
        let mut i = 0usize;
        while i < MAX_CAM_DEVICE {
            if (*(*d).camera.as_ptr().add(i)).status == 0 {
                count += 1;
            }
            i += 1;
        }
        if count <= 0 {
            return 0;
        }
        let dev = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if dev.is_null() {
            return 0;
        }
        let conf = sceUsbdScanStaticDescriptor(dev_id, dev as *mut c_void, DT_CONFIG)
            as *const UsbConfigDescriptor;
        if conf.is_null() {
            return 0;
        }
        let intf = (conf as *const u8).add((*conf).b_length as usize) as *const UsbInterfaceDescriptor;
        if (*intf).b_interface_class == CLASS_VENDOR_SPEC {
            let vid = (*dev).id_vendor;
            let pid = (*dev).id_product;
            if vid == VEND_SONY
                && (pid == PROD_EYETOY || pid == PROD_EYETOY2 || pid == PROD_EYETOY3 || pid == PROD_EYETOY4)
            {
                return 1;
            }
            if vid == VEND_DLINK && pid == PROD_VISUALSTREAM {
                return 1;
            }
        }
        0
    }
}

extern "C" fn cam_connect(dev_id: i32) -> i32 {
    unsafe {
        Kprintf(b"camera was connected\n\0".as_ptr());
        let d = data();
        let dev = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if dev.is_null() {
            return 0;
        }
        let intf0 = sceUsbdScanStaticDescriptor(dev_id, dev as *mut c_void, DT_INTERFACE)
            as *const UsbInterfaceDescriptor;
        if intf0.is_null() {
            return 0;
        }
        let intf1 = sceUsbdScanStaticDescriptor(dev_id, intf0 as *mut c_void, DT_INTERFACE)
            as *const UsbInterfaceDescriptor;
        if intf1.is_null() {
            return 0;
        }
        let endp1 = (intf1 as *const u8).add((*intf1).b_length as usize) as *const UsbEndpointDescriptor;
        let mut cam: *mut CameraDevice = core::ptr::null_mut();
        let mut i = 0usize;
        while i < MAX_CAM_DEVICE {
            let slot = (*d).camera.as_mut_ptr().add(i);
            if (*slot).status == 0 {
                cam = slot;
                (*slot).status = STATUS_CONNECTED;
                break;
            }
            i += 1;
        }
        if cam.is_null() {
            return 0;
        }
        (*cam).device_id = dev_id;
        (*cam).controll = sceUsbdOpenPipe(dev_id, core::ptr::null());
        (*cam).stream = sceUsbdOpenPipe(dev_id, endp1);
        (*cam).stream_pocket_size =
            ((*endp1).w_max_packet_size_hb as i32 * 256 + (*endp1).w_max_packet_size_lb as i32);
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: initialize_new_device as *const c_void,
            stack_size: 0x800,
            priority: 40,
        };
        let tid = CreateThread(&param as *const IopThread as *mut c_void);
        (*d).maintain_thread = tid;
        StartThread(tid, cam as *mut c_void);
        0
    }
}

extern "C" fn cam_disconnect(dev_id: i32) -> i32 {
    unsafe {
        Kprintf(b"camera was unplugged\n\0".as_ptr());
        let d = data();
        let mut cam: *mut CameraDevice = core::ptr::null_mut();
        let mut i = 0usize;
        while i < MAX_CAM_DEVICE {
            let slot = (*d).camera.as_ptr().add(i);
            if (*slot).device_id == dev_id {
                cam = slot as *mut CameraDevice;
                (*cam).status = STATUS_NOTCONNECTED;
                break;
            }
            i += 1;
        }
        // Safety deviation: upstream dereferences cam even
        // when the device was never matched.
        if cam.is_null() {
            return 0;
        }
        let mut j = 0usize;
        while j < MAX_CAM_DEVICE_HANDLE {
            let h = (*d).cam_handle.as_mut_ptr().add(j);
            if (*h).cam == cam {
                (*h).status = -1;
            }
            j += 1;
        }
        sceUsbdClosePipe((*cam).controll);
        sceUsbdClosePipe((*cam).stream);
        (*cam).status = STATUS_NOTCONNECTED;
        0
    }
}

/// `sceUsbdLddOps` record (upstream `cam_driver`).
static mut CAM_DRIVER: LddOps = LddOps {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    name: b"ps2cam\0".as_ptr(),
    probe: Some(cam_probe),
    connect: Some(cam_connect),
    disconnect: Some(cam_disconnect),
    reserved1: 0,
    reserved2: 0,
    reserved3: 0,
    reserved4: 0,
    reserved5: 0,
    gp: core::ptr::null_mut(),
};

#[inline(never)]
fn cam_driver_ptr() -> *mut LddOps {
    core::hint::black_box(core::ptr::addr_of_mut!(CAM_DRIVER))
}

/// `PS2CamInitDriver` (upstream).
#[inline(never)]
fn init_driver() -> i32 {
    unsafe {
        let d = data();
        Kprintf(
            b"PS2 USB Camera Driver v.%d.%d  ((C) www.ps2dev.org)\n\0".as_ptr(),
            DRIVER_VERSION_MAJOR,
            DRIVER_VERSION_MINOR,
        );
        // memset Camera/CamHandle (already static-zero;
        // rewritten field-wise for the relocatable link).
        let mut i = 0usize;
        while i < MAX_CAM_DEVICE {
            *(*d).camera.as_mut_ptr().add(i) = CameraDevice::new();
            i += 1;
        }
        let mut i = 0usize;
        while i < MAX_CAM_DEVICE_HANDLE {
            *(*d).cam_handle.as_mut_ptr().add(i) = CamHandle::new();
            (*(*d).cam_handle.as_mut_ptr().add(i)).fd = (i + 1) as i32;
            i += 1;
        }
        let s = IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*d).ps2cam_sema = CreateSema(&s as *const IopSema as *const c_void);
        sceUsbdRegisterLdd(cam_driver_ptr())
    }
}

/// `PS2CamInitializeNewDevice` (maintain thread body).
extern "C" fn initialize_new_device(arg: *mut c_void) {
    unsafe {
        let cam = arg as *mut CameraDevice;
        set_device_configuration(cam, 1);
        cam_stop_stream(cam);
        select_interface(cam, 0, 0);
        cam_start_stream(cam);
        set_device_defaults(cam);
        cam_stop_stream(cam);
        select_interface(cam, 0, ALT_SIZE_384);
        cam_start_stream(cam);
        (*cam).status = STATUS_CONNECTEDREADY;
        let dev = sceUsbdScanStaticDescriptor((*cam).device_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor;
        let temp_str = AllocSysMemory(0, 128, core::ptr::null_mut()) as *mut u8;
        // Safety deviation: upstream dereferences the
        // allocation unchecked.
        if !temp_str.is_null() {
            *temp_str = 0;
            if !dev.is_null() {
                get_device_string(cam, (*dev).i_product as i32, temp_str, 128);
            }
            Kprintf(b"cam initialized(%s)\n\0".as_ptr(), temp_str);
            FreeSysMemory(temp_str as *mut c_void);
        }
        DeleteThread((*data()).maintain_thread);
    }
}

// --- RPC operations ---

#[inline(never)]
unsafe fn handle_cam(handle: i32) -> Result<*mut CameraDevice, i32> {
    let d = data();
    if (*d).irx_initialized == 0 {
        return Err(ERR_NOTINIT);
    }
    if handle > MAX_CAM_DEVICE_HANDLE as i32
        || handle <= 0
        || (*(*d).cam_handle.as_ptr().add((handle - 1) as usize)).status == 0
    {
        return Err(ERR_BADHANDLE);
    }
    if (*(*d).cam_handle.as_ptr().add((handle - 1) as usize)).status == -1 {
        return Err(ERR_DISCONNECTED);
    }
    Ok((*(*d).cam_handle.as_ptr().add((handle - 1) as usize)).cam)
}

#[inline(never)]
unsafe fn get_irx_version() -> i32 {
    // static ver[2] = {MAJOR, MINOR} read as one int word.
    (DRIVER_VERSION_MAJOR & 0xFFFF) | ((DRIVER_VERSION_MINOR & 0xFFFF) << 16)
}

#[inline(never)]
unsafe fn op_init(_mode: i32) -> i32 {
    (*data()).irx_initialized = 1;
    0
}

#[inline(never)]
unsafe fn op_get_device_count() -> i32 {
    let d = data();
    if (*d).irx_initialized == 0 {
        return ERR_NOTINIT;
    }
    // Upstream bug, verbatim: the static accumulator is
    // never reset between calls.
    let mut i = 0usize;
    while i < MAX_CAM_DEVICE {
        if (*(*d).camera.as_ptr().add(i)).status > 0 {
            (*d).dev_count_accum += 1;
        }
        i += 1;
    }
    (*d).dev_count_accum
}

#[inline(never)]
unsafe fn op_open_device(device_index: i32) -> i32 {
    let d = data();
    if (*d).irx_initialized == 0 {
        return ERR_NOTINIT;
    }
    let mut cam: *mut CameraDevice = core::ptr::null_mut();
    let mut index = 0i32;
    let mut i = 0usize;
    while i < MAX_CAM_DEVICE {
        if (*(*d).camera.as_ptr().add(i)).status > 0 {
            if index == device_index {
                cam = (*d).camera.as_mut_ptr().add(i);
                break;
            }
            index += 1;
        }
        if i + 1 == MAX_CAM_DEVICE {
            if index == 0 {
                return ERR_NODEVICE;
            }
            if index < device_index {
                return ERR_BADRANGE;
            }
            return ERR_UNKNOWN;
        }
        i += 1;
    }
    let mut handle: *mut CamHandle = core::ptr::null_mut();
    let mut j = 0usize;
    while j < MAX_CAM_DEVICE_HANDLE {
        let h = (*d).cam_handle.as_mut_ptr().add(j);
        if (*h).status == 0 {
            handle = h;
            break;
        }
        if j + 1 == MAX_CAM_DEVICE_HANDLE {
            return ERR_MAXHANDLE;
        }
        j += 1;
    }
    if handle.is_null() {
        return ERR_MAXHANDLE;
    }
    (*handle).status = 1;
    (*handle).cam = cam;
    (*handle).fd
}

#[inline(never)]
unsafe fn op_close_device(handle: i32) -> i32 {
    let d = data();
    if (*d).irx_initialized == 0 {
        return ERR_NOTINIT;
    }
    let mut i = 0usize;
    while i < MAX_CAM_DEVICE_HANDLE {
        let h = (*d).cam_handle.as_ptr().add(i);
        if (*h).fd == handle {
            (*((*d).cam_handle.as_mut_ptr().add(i))).status = 0;
            break;
        }
        if i + 1 == MAX_CAM_DEVICE_HANDLE {
            return ERR_BADHANDLE;
        }
        i += 1;
    }
    0
}

#[inline(never)]
unsafe fn op_get_device_status(handle: i32) -> i32 {
    match handle_cam(handle) {
        Ok(dev) => (*dev).status,
        Err(e) => e,
    }
}

#[inline(never)]
unsafe fn copy_literal(dst: *mut u8, lit: &[u8]) {
    // lit includes its trailing NUL (upstream strcpy of a
    // literal with explicit \0).
    let mut i = 0usize;
    while i < lit.len() {
        *dst.add(i) = *lit.as_ptr().add(i);
        i += 1;
    }
}

#[inline(never)]
unsafe fn op_get_device_info(handle: i32, info: *mut u8) -> i32 {
    let cam = match handle_cam(handle) {
        Ok(c) => c,
        Err(e) => return e,
    };
    let ptr = info as *mut DeviceInfo;
    let mut size = (*ptr).ssize;
    if size > core::mem::size_of::<DeviceInfo>() as u32 {
        size = core::mem::size_of::<DeviceInfo>() as u32;
    }
    let dev = sceUsbdScanStaticDescriptor((*cam).device_id, core::ptr::null_mut(), DT_DEVICE)
        as *const UsbDeviceDescriptor;
    let mut inf = DeviceInfo::new();
    inf.ssize = size;
    if !dev.is_null() {
        inf.vendor_id = (*dev).id_vendor;
        inf.product_id = (*dev).id_product;
        get_device_string(cam, (*dev).i_manufacturer as i32, inf.vendor_name.as_mut_ptr(), 32);
        get_device_string(cam, (*dev).i_product as i32, inf.product_name.as_mut_ptr(), 32);
        if (*dev).id_product == PROD_EYETOY {
            copy_literal(inf.model.as_mut_ptr(), b"SLEH-00030\0");
        } else if (*dev).id_product == PROD_EYETOY2 {
            copy_literal(inf.model.as_mut_ptr(), b"SLEH-00031\0");
        } else {
            copy_literal(inf.model.as_mut_ptr(), b"UNKNOWN\0");
        }
    }
    core::ptr::copy_nonoverlapping(&inf as *const DeviceInfo as *const u8, info, size as usize);
    0
}

#[inline(never)]
unsafe fn op_set_device_bandwidth(handle: i32, bandwidth: i32) -> i32 {
    let cam = match handle_cam(handle) {
        Ok(c) => c,
        Err(e) => return e,
    };
    // Upstream takes a `char` bandwidth parameter.
    let bw = bandwidth as i8 as i32;
    (*cam).bandwidth = bw;
    let dev = sceUsbdScanStaticDescriptor((*cam).device_id, core::ptr::null_mut(), DT_DEVICE)
        as *mut c_void;
    let mut intf = sceUsbdScanStaticDescriptor((*cam).device_id, dev, DT_INTERFACE)
        as *const UsbInterfaceDescriptor;
    let mut i = 0i32;
    while i < bw {
        intf = sceUsbdScanStaticDescriptor((*cam).device_id, intf as *mut c_void, DT_INTERFACE)
            as *const UsbInterfaceDescriptor;
        i += 1;
    }
    if intf.is_null() {
        return 0;
    }
    let endp = (intf as *const u8).add((*intf).b_length as usize) as *const UsbEndpointDescriptor;
    sceUsbdClosePipe((*cam).stream);
    (*cam).stream = sceUsbdOpenPipe((*cam).device_id, endp);
    (*cam).stream_pocket_size =
        (*endp).w_max_packet_size_hb as i32 * 256 + (*endp).w_max_packet_size_lb as i32;
    Kprintf(b"bandwidth =%d\n\0".as_ptr(), (*cam).stream_pocket_size);
    cam_stop_stream(cam);
    match bw {
        0 => {
            select_interface(cam, 0, ALT_SIZE_0);
        }
        1 => {
            select_interface(cam, 0, ALT_SIZE_384);
        }
        2 => {
            select_interface(cam, 0, ALT_SIZE_512);
        }
        3 => {
            select_interface(cam, 0, ALT_SIZE_768);
        }
        4 => {
            select_interface(cam, 0, ALT_SIZE_896);
        }
        _ => {}
    }
    set_reg8(cam, CREG_RESET1, 0x00);
    0
}

#[inline(never)]
unsafe fn op_read_packet(handle: i32) -> i32 {
    let cam = match handle_cam(handle) {
        Ok(c) => c,
        Err(e) => return e,
    };
    if cam.is_null() {
        return ERR_INVALIDDEVICE;
    }
    if (*cam).status < 2 {
        return ERR_DEVNOTREADY;
    }
    let packet = (*data()).campacket.0.as_mut_ptr();
    match (*cam).bandwidth {
        ALT_SIZE_0 => 0,
        ALT_SIZE_384 => read_data(cam, packet as *mut c_void, 384),
        ALT_SIZE_512 => read_data(cam, packet as *mut c_void, 512),
        ALT_SIZE_768 => read_data(cam, packet as *mut c_void, 768),
        ALT_SIZE_896 => read_data(cam, packet as *mut c_void, 896),
        _ => read_data(cam, packet as *mut c_void, 384),
    }
}

#[inline(never)]
unsafe fn op_set_led_mode(handle: i32, mode: i32) -> i32 {
    let cam = match handle_cam(handle) {
        Ok(c) => c,
        Err(e) => return e,
    };
    if cam.is_null() {
        return ERR_INVALIDDEVICE;
    }
    if (*cam).status < 2 {
        return ERR_DEVNOTREADY;
    }
    match mode {
        0 => cam_turn_off_red_led(cam),
        1 => cam_turn_on_red_led(cam),
        _ => cam_turn_off_red_led(cam),
    }
    0
}

#[inline(never)]
unsafe fn op_set_device_config(handle: i32, config: *mut c_void) -> i32 {
    let cam = match handle_cam(handle) {
        Ok(c) => c,
        Err(e) => return e,
    };
    if cam.is_null() {
        return ERR_INVALIDDEVICE;
    }
    if (*cam).status < 2 {
        return ERR_DEVNOTREADY;
    }
    let cfg = config as *const DeviceConfig;
    let mask = (*cfg).mask;
    cam_stop_stream(cam);
    if mask & CONFIG_DIMENSION != 0 {
        set_reg8(cam, IREG_H_SIZE, ((*cfg).width >> 4) as u8);
        set_reg8(cam, IREG_V_SIZE, ((*cfg).height >> 3) as u8);
    }
    if mask & CONFIG_OFFSET != 0 {
        let xo = (*cfg).x_offset;
        set_reg8(cam, IREG_X_OFFSETL, (xo & 0xFF) as u8);
        set_reg8(cam, IREG_X_OFFSETH, (xo >> 8) as u8);
        let yo = (*cfg).y_offset;
        set_reg8(cam, IREG_Y_OFFSETL, (yo & 0xFF) as u8);
        set_reg8(cam, IREG_Y_OFFSETH, (yo >> 8) as u8);
    }
    if mask & CONFIG_DIVIDER != 0 {
        let mut h = (*cfg).h_divider;
        let mut v = (*cfg).v_divider;
        if h > 4 {
            h = 4;
        }
        if v > 4 {
            v = 4;
        }
        cam_set_divider(cam, h, 0, v, 0);
    }
    if mask & CONFIG_FRAMERATE != 0 {
        match (*cfg).framerate {
            5 => {
                set_reg8(cam, 0xa4, 0x04);
                set_reg8(cam, 0x23, 0x1b);
            }
            10 => {
                set_reg8(cam, 0xa4, 0x04);
                set_reg8(cam, 0x23, 0x1f);
            }
            15 => {
                set_reg8(cam, 0xa4, 0x04);
                set_reg8(cam, 0x23, 0xff);
            }
            25 => {
                set_reg8(cam, 0xa4, 0x0c);
                set_reg8(cam, 0x23, 0x1f);
            }
            30 => {
                set_reg8(cam, 0xa4, 0x0c);
                set_reg8(cam, 0x23, 0xff);
            }
            _ => {
                set_reg8(cam, 0xa4, 0x0c);
                set_reg8(cam, 0x23, 0xff);
            }
        }
    }
    cam_start_stream(cam);
    0
}

// --- RPC server ---

extern "C" fn rpc_command_handler(command: i32, buffer: *mut c_void, _size: i32) -> *mut c_void {
    unsafe {
        let buf = buffer as *mut i32;
        let ret = match command {
            40 => get_irx_version(),
            41 => op_init(*buf),
            42 => op_get_device_count(),
            43 => op_open_device(*buf),
            44 => op_close_device(*buf),
            45 => op_get_device_status(*buf),
            46 => op_get_device_info(*buf, buf.add(1) as *mut u8),
            47 => op_set_device_bandwidth(*buf, *buf.add(1)),
            48 => {
                let r = op_read_packet(*buf);
                *buf.add(1) = (*data()).campacket.0.as_mut_ptr() as i32;
                r
            }
            49 => op_set_led_mode(*buf, *buf.add(1)),
            50 => op_set_device_config(*buf, buf.add(1) as *mut c_void),
            _ => ERR_COMMUNKNOWN,
        };
        *buf = ret;
        buffer
    }
}

extern "C" fn rpc_main_thread(_param: *mut c_void) {
    unsafe {
        let d = data();
        sceSifInitRpc(0);
        let tid = GetThreadId();
        let qd = core::ptr::addr_of_mut!((*d).qd);
        sceSifSetRpcQueue(qd, tid);
        let handler: SifRpcFunc = rpc_command_handler;
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*d).sd),
            BIND_RPC_ID,
            handler,
            (*d).rpc_buffer.as_mut_ptr() as *mut c_void,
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
    unsafe {
        init_driver();
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: rpc_main_thread as *const c_void,
            stack_size: 0x800,
            priority: 40,
        };
        let th = CreateThread(&param as *const IopThread as *mut c_void);
        if th > 0 {
            StartThread(th, core::ptr::null_mut());
            MODULE_RESIDENT_END
        } else {
            MODULE_NO_RESIDENT_END
        }
    }
}
