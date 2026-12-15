//! `usbmass_bd` IOP module (ps2sdk `iop/usb/usbmass_bd`, v1.1,
//! shipped here as `prussia_iop_usbhdfsd`): USB bulk-only mass
//! storage class driver. Registers an LDD with `usbd`; on
//! connect it opens the bulk pipes, and an update thread runs
//! SET_CONFIGURATION/SET_INTERFACE then hands the device to
//! the SCSI layer, which warms it up (INQUIRY / TEST UNIT
//! READY / READ CAPACITY 10+16) and registers a BDM block
//! device (`path = "usb"`, name `usb<devNr>`) whose read/write
//! issue SCSI READ/WRITE (10)/(16) through CBW/CSW bulk
//! transfers. The FAT filesystem itself is provided by
//! `prussia_iop_bdmfs_fatfs` (`mass:`/`usb:` devices).
//!
//! Deviations from upstream (documented):
//! - Upstream ps2sdk `usbhdfsd` is the vfat-ioman variant
//!   (fs_driver/fat_driver/fat_write/sc); this crate ports
//!   the ps2sdk `usbmass_bd` BDM variant under the usbhdfsd
//!   name, reusing the already-ported BDM core + FAT driver
//!   so EE-visible `mass:`/`usb:` device names are preserved.
//! - `printf` diagnostics dropped (no stdio import).
//! - Async SCSI path not ported (upstream default is sync).
//! - Unaligned-write bounce buffer is heap-allocated instead
//!   of `alloca`.
//! - `argc` ignored on entry, as upstream (no unload path,
//!   no export table).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! usbhdfsd.irx target/iop/release/prussia_iop_usbhdfsd`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateSema, CreateThread, CpuResumeIntr, CpuSuspendIntr, DelayThread,
    DeleteSema, DeleteThread, FreeSysMemory, SignalSema, StartThread, WaitSema,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    bdm_connect_bd, bdm_disconnect_bd, sceUsbdClosePipe, sceUsbdGetDeviceLocation,
    sceUsbdOpenPipe, sceUsbdOpenPipeAligned, sceUsbdRegisterLdd, sceUsbdScanStaticDescriptor,
    sceUsbdTransferPipe, BlockDevice, LddOps, UsbConfigDescriptor, UsbDeviceDescriptor,
    UsbDeviceRequest, UsbEndpointDescriptor, UsbInterfaceDescriptor,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("usbmass_bd", 1, 1);

/// EIO (errno.h).
const EIO: i32 = 5;
/// USB_RC_OK (usbd.h).
const USB_RC_OK: i32 = 0;
/// USB_RC_STALL.
const USB_RC_STALL: i32 = 0x004;

/// USB mass subclasses (usb_mass.c).
const USB_SUBCLASS_MASS_SCSI: u8 = 0x06;
/// SFF-8070i.
const USB_SUBCLASS_MASS_SFF_8070I: u8 = 0x05;
/// Bulk-only protocol.
const USB_PROTOCOL_MASS_BULK_ONLY: u8 = 0x50;
/// USB_CLASS_MASS_STORAGE.
const USB_CLASS_MASS_STORAGE: u8 = 8;
/// USB squared.
const USB_DT_DEVICE: u8 = 1;
/// Config descriptor type.
const USB_DT_CONFIG: u8 = 2;
/// Endpoint descriptor type.
const USB_DT_ENDPOINT: u8 = 5;
/// DIR_OUT.
const USB_DIR_OUT: u8 = 0;
/// DIR_IN.
const USB_DIR_IN: u8 = 0x80;
/// Endpoint dir mask.
const USB_ENDPOINT_DIR_MASK: u8 = 0x80;
/// RECIP_DEVICE.
const USB_RECIP_DEVICE: u8 = 0x00;
/// RECIP_INTERFACE.
const USB_RECIP_INTERFACE: u8 = 0x01;
/// RECIP_ENDPOINT.
const USB_RECIP_ENDPOINT: u8 = 0x02;
/// XFER bulk.
const USB_ENDPOINT_XFER_BULK: u8 = 2;
/// Bulk endpoint in.
const USB_BLK_EP_IN: i32 = 0;
/// Bulk endpoint out.
const USB_BLK_EP_OUT: i32 = 1;
/// Max xfer retries.
const USB_XFER_MAX_RETRIES: i32 = 8;
/// Max single USB 1.1 transfer length.
const USB_BLOCK_SIZE: u32 = 4096;
/// CBW signature ("USBC").
const CBW_TAG: u32 = 0x4342_5355;
/// CSW signature ("USBS").
const CSW_TAG: u32 = 0x5342_5355;
/// Device status bits (usbhdfsd-common.h).
const USBMASS_DEV_STAT_CONN: u8 = 0x01;
/// Configured.
const USBMASS_DEV_STAT_CONF: u8 = 0x02;
/// Error.
const USBMASS_DEV_STAT_ERR: u8 = 0x80;
/// SCSI retries.
const SCSI_MAX_RETRIES: i32 = 16;

fn raw_ptr<T>(base: *const T, idx: usize) -> *mut T {
    unsafe { base.add(idx) as *mut T }
}

/// `getBI32`: big-endian u32 load by byte offsets.
#[inline(never)]
fn get_bi32(buf: *const u8) -> u32 {
    unsafe {
        ((rd8(buf, 3) as u32) << 0)
            | ((rd8(buf, 2) as u32) << 8)
            | ((rd8(buf, 1) as u32) << 16)
            | ((rd8(buf, 0) as u32) << 24)
    }
}

#[inline(never)]
fn rd8(base: *const u8, off: usize) -> u8 {
    unsafe { *base.add(off) }
}

/// `struct scsi_interface` (scsi.h).
#[repr(C)]
pub struct ScsiInterface {
    /// Driver-private (the owning MassDev).
    pub priv_: *mut c_void,
    /// Interface name.
    pub name: *const u8,
    /// Device number (unused upstream).
    pub dev_nr: u32,
    /// Max sectors per command.
    pub max_sectors: u32,
    /// GET_MAX_LUN hook.
    pub get_max_lun: Option<extern "C" fn(*mut ScsiInterface) -> i32>,
    /// Queue command hook.
    pub queue_cmd:
        Option<extern "C" fn(*mut ScsiInterface, *const u8, u32, *mut u8, u32, u32) -> i32>,
}

impl ScsiInterface {
    const fn new() -> Self {
        Self {
            priv_: core::ptr::null_mut(),
            name: core::ptr::null(),
            dev_nr: 0,
            max_sectors: 0,
            get_max_lun: None,
            queue_cmd: None,
        }
    }
}

/// `mass_dev` (usb_mass.c).
#[repr(C)]
pub struct MassDev {
    /// Control endpoint id.
    pub control_ep: i32,
    /// Bulk-in endpoint id.
    pub bulk_ep_i: i32,
    /// Bulk-out endpoint id.
    pub bulk_ep_o: i32,
    /// usbd device id (-1 = free).
    pub dev_id: i32,
    /// Configuration id.
    pub config_id: u8,
    /// Status bits.
    pub status: u8,
    /// Interface number.
    pub interface_number: u8,
    /// Interface alternate setting.
    pub interface_alt: u8,
    /// I/O semaphore.
    pub io_sema: i32,
    /// SCSI interface.
    pub scsi: ScsiInterface,
}

impl MassDev {
    const fn new() -> Self {
        Self {
            control_ep: 0,
            bulk_ep_i: 0,
            bulk_ep_o: 0,
            dev_id: 0,
            config_id: 0,
            status: 0,
            interface_number: 0,
            interface_alt: 0,
            io_sema: 0,
            scsi: ScsiInterface::new(),
        }
    }
}

/// `cbw_packet` (31 bytes on the wire).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CbwPacket {
    /// Signature.
    pub signature: u32,
    /// Tag.
    pub tag: u32,
    /// Data transfer length.
    pub data_transfer_length: u32,
    /// Flags (0x80 = data-in).
    pub flags: u8,
    /// LUN.
    pub lun: u8,
    /// Command length.
    pub com_length: u8,
    /// SCSI command data.
    pub com_data: [u8; 16],
}

impl CbwPacket {
    const fn new() -> Self {
        Self {
            signature: 0,
            tag: 0,
            data_transfer_length: 0,
            flags: 0,
            lun: 0,
            com_length: 0,
            com_data: [0; 16],
        }
    }
}

/// `csw_packet` (13 bytes on the wire).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct CswPacket {
    /// Signature.
    pub signature: u32,
    /// Tag.
    pub tag: u32,
    /// Data residue.
    pub data_residue: u32,
    /// Status.
    pub status: u8,
}

impl CswPacket {
    const fn new() -> Self {
        Self {
            signature: 0,
            tag: 0,
            data_residue: 0,
            status: 0,
        }
    }
}

/// `usb_callback_data`.
#[repr(C)]
pub struct UsbCallbackData {
    /// Semaphore to signal.
    pub sema: i32,
    /// Result code.
    pub return_code: i32,
    /// Transferred bytes.
    pub return_size: i32,
}

/// `usb_transfer_callback_data`.
#[repr(C)]
pub struct UsbTransferCallbackData {
    /// Semaphore to signal.
    pub sema: i32,
    /// Pipe id.
    pub pipe: i32,
    /// Current buffer pointer.
    pub buffer: *mut u8,
    /// Result code.
    pub return_code: i32,
    /// Remaining bytes.
    pub remaining: u32,
}

/// `struct usbmass_cmd` (sync path).
#[repr(C)]
pub struct UsbmassCmd {
    /// Owning device.
    pub dev: *mut MassDev,
    /// CBW.
    pub cbw: CbwPacket,
    /// CSW.
    pub csw: CswPacket,
    /// Command count (async only; kept for layout).
    pub cmd_count: i32,
    /// Return code (async only).
    pub return_code: i32,
}

impl UsbmassCmd {
    const fn new() -> Self {
        Self {
            dev: core::ptr::null_mut(),
            cbw: CbwPacket::new(),
            csw: CswPacket::new(),
            cmd_count: 0,
            return_code: 0,
        }
    }
}

static mut G_MASS_DEVICE: [MassDev; 2] = [MassDev::new(), MassDev::new()];
static mut USB_MASS_UPDATE_SEMA: i32 = -1;
static mut UCMD: UsbmassCmd = UsbmassCmd::new();
static mut UCMD_TAG: u32 = 0;
static mut USB_HUB_DRIVER: LddOps = LddOps {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    name: b"mass-stor\0".as_ptr(),
    probe: Some(usb_mass_probe),
    connect: Some(usb_mass_connect),
    disconnect: Some(usb_mass_disconnect),
    reserved1: 0,
    reserved2: 0,
    reserved3: 0,
    reserved4: 0,
    reserved5: 0,
    gp: core::ptr::null_mut(),
};

#[inline(never)]
fn mass_devices() -> *mut MassDev {
    core::hint::black_box(core::ptr::addr_of_mut!(G_MASS_DEVICE) as *mut MassDev)
}

#[inline(never)]
fn update_sema_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(USB_MASS_UPDATE_SEMA))
}

/// `sceUsbdControlTransfer` (usbd_macro.h): build a
/// UsbDeviceRequest on the stack and call sceUsbdTransferPipe.
#[inline(never)]
fn sce_usbd_control_transfer(
    ep_id: i32,
    req_typ: i32,
    req: i32,
    val: i32,
    index: i32,
    leng: i32,
    data_ptr: *mut c_void,
    done_cb: *mut c_void,
    arg: *mut c_void,
) -> i32 {
    let dev_req = UsbDeviceRequest {
        requesttype: req_typ as u8,
        request: req as u8,
        value: val as u16,
        index: index as u16,
        length: leng as u16,
    };
    unsafe {
        sceUsbdTransferPipe(
            ep_id,
            data_ptr,
            dev_req.length as u32,
            core::ptr::addr_of!(dev_req) as *mut c_void,
            done_cb,
            arg,
        )
    }
}

/// `sceUsbdBulkTransfer` (usbd_macro.h).
#[inline(never)]
fn sce_usbd_bulk_transfer(
    ep_id: i32,
    data_ptr: *mut c_void,
    len: u32,
    done_cb: *mut c_void,
    arg: *mut c_void,
) -> i32 {
    unsafe { sceUsbdTransferPipe(ep_id, data_ptr, len, core::ptr::null_mut(), done_cb, arg) }
}

/// `sceUsbdSetConfiguration` (usbd_macro.h).
#[inline(never)]
fn sce_usbd_set_configuration(ep_id: i32, config: i32, done_cb: *mut c_void, arg: *mut c_void) -> i32 {
    sce_usbd_control_transfer(
        ep_id,
        (USB_DIR_OUT | USB_RECIP_DEVICE) as i32,
        0x09,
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
fn sce_usbd_set_interface(
    ep_id: i32,
    interface: i32,
    alt: i32,
    done_cb: *mut c_void,
    arg: *mut c_void,
) -> i32 {
    sce_usbd_control_transfer(
        ep_id,
        (USB_DIR_OUT | USB_RECIP_INTERFACE) as i32,
        0x0B,
        alt,
        interface,
        0,
        core::ptr::null_mut(),
        done_cb,
        arg,
    )
}

/// `sceUsbdClearEndpointFeature` (usbd_macro.h).
#[inline(never)]
fn sce_usbd_clear_endpoint_feature(
    ep_id: i32,
    feature: i32,
    endpoint: i32,
    done_cb: *mut c_void,
    arg: *mut c_void,
) -> i32 {
    sce_usbd_control_transfer(
        ep_id,
        (USB_DIR_OUT | USB_RECIP_ENDPOINT) as i32,
        0x01,
        feature,
        endpoint,
        0,
        core::ptr::null_mut(),
        done_cb,
        arg,
    )
}

#[inline(never)]
extern "C" fn usb_callback(result_code: i32, bytes: i32, arg: *mut c_void) {
    unsafe {
        let data = arg as *mut UsbCallbackData;
        (*data).return_code = result_code;
        (*data).return_size = bytes;
        SignalSema((*data).sema);
    }
}

#[inline(never)]
fn usb_cb_ptr() -> *mut c_void {
    let p = core::hint::black_box(usb_callback as *const c_void);
    p as *mut c_void
}

#[inline(never)]
fn perform_bulk_transfer(data: *mut UsbTransferCallbackData) -> i32 {
    unsafe {
        let len = if (*data).remaining > USB_BLOCK_SIZE {
            USB_BLOCK_SIZE
        } else {
            (*data).remaining
        };
        sce_usbd_bulk_transfer(
            (*data).pipe,
            (*data).buffer as *mut c_void,
            len,
            usb_transfer_cb_ptr(),
            data as *mut c_void,
        )
    }
}

#[inline(never)]
extern "C" fn usb_transfer_callback(result_code: i32, bytes: i32, arg: *mut c_void) {
    unsafe {
        let data = arg as *mut UsbTransferCallbackData;
        (*data).return_code = result_code;
        if result_code == USB_RC_OK {
            (*data).remaining = (*data).remaining.wrapping_sub(bytes as u32);
            (*data).buffer = (*data).buffer.add(bytes as usize);
        }
        if result_code == USB_RC_OK && (*data).remaining > 0 {
            let ret = perform_bulk_transfer(data);
            if ret != USB_RC_OK {
                (*data).return_code = ret;
                SignalSema((*data).sema);
            }
        } else {
            SignalSema((*data).sema);
        }
    }
}

#[inline(never)]
fn usb_transfer_cb_ptr() -> *mut c_void {
    let p = core::hint::black_box(usb_transfer_callback as *const c_void);
    p as *mut c_void
}

#[inline(never)]
fn usb_set_configuration(dev: *mut MassDev, config_number: i32) -> i32 {
    unsafe {
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        let mut ret = sce_usbd_set_configuration(
            (*dev).control_ep,
            config_number,
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        ret
    }
}

#[inline(never)]
fn usb_set_interface(dev: *mut MassDev, interface: i32, alt_setting: i32) -> i32 {
    unsafe {
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        let mut ret = sce_usbd_set_interface(
            (*dev).control_ep,
            interface,
            alt_setting,
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        ret
    }
}

#[inline(never)]
fn usb_bulk_clear_halt(dev: *mut MassDev, endpoint: i32) -> i32 {
    unsafe {
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        let ep = if endpoint == USB_BLK_EP_IN {
            (*dev).bulk_ep_i
        } else {
            (*dev).bulk_ep_o
        };
        let mut ret = sce_usbd_clear_endpoint_feature(
            (*dev).control_ep,
            0,
            ep,
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        ret
    }
}

#[inline(never)]
fn usb_bulk_reset(dev: *mut MassDev, mode: i32) {
    unsafe {
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        let mut ret = sce_usbd_control_transfer(
            (*dev).control_ep,
            0x21,
            0xFF,
            0,
            (*dev).interface_number as i32,
            0,
            core::ptr::null_mut(),
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        if ret == USB_RC_OK && (mode & 0x01) != 0 {
            ret = usb_bulk_clear_halt(dev, USB_BLK_EP_IN);
        }
        if ret == USB_RC_OK && (mode & 0x02) != 0 {
            ret = usb_bulk_clear_halt(dev, USB_BLK_EP_OUT);
        }
        if ret != USB_RC_OK {
            (*dev).status |= USBMASS_DEV_STAT_ERR;
        }
    }
}

#[inline(never)]
fn usb_bulk_status(dev: *mut MassDev, csw: *mut CswPacket, tag: u32) -> i32 {
    unsafe {
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        (*csw).signature = CSW_TAG;
        (*csw).tag = tag;
        (*csw).data_residue = 0;
        (*csw).status = 0;
        let mut ret = sce_usbd_bulk_transfer(
            (*dev).bulk_ep_i,
            csw as *mut c_void,
            13,
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        ret
    }
}

#[inline(never)]
fn usb_bulk_manage_status(dev: *mut MassDev, tag: u32) -> i32 {
    unsafe {
        let mut csw = CswPacket::new();
        let mut ret = usb_bulk_status(dev, core::ptr::addr_of_mut!(csw), tag);
        if ret != USB_RC_OK {
            usb_bulk_clear_halt(dev, USB_BLK_EP_IN);
            ret = usb_bulk_status(dev, core::ptr::addr_of_mut!(csw), tag);
        }
        if ret != USB_RC_OK || csw.signature != CSW_TAG || csw.tag != tag || csw.status == 2 {
            usb_bulk_reset(dev, 3);
        }
        if ret == USB_RC_OK && csw.signature == CSW_TAG && csw.tag == tag {
            csw.status as i32
        } else {
            -1
        }
    }
}

#[inline(never)]
extern "C" fn usb_bulk_get_max_lun(scsi: *mut ScsiInterface) -> i32 {
    unsafe {
        let dev = (*scsi).priv_ as *mut MassDev;
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        let mut max_lun: u8 = 0;
        let mut ret = sce_usbd_control_transfer(
            (*dev).control_ep,
            0xA1,
            0xFE,
            0,
            (*dev).interface_number as i32,
            1,
            core::ptr::addr_of_mut!(max_lun) as *mut c_void,
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        if ret == USB_RC_OK {
            max_lun as i32
        } else {
            usb_bulk_clear_halt(dev, USB_BLK_EP_IN);
            usb_bulk_clear_halt(dev, USB_BLK_EP_OUT);
            -ret
        }
    }
}

#[inline(never)]
fn usb_bulk_command(dev: *mut MassDev, packet: *mut CbwPacket) -> i32 {
    unsafe {
        if (*dev).status & USBMASS_DEV_STAT_ERR != 0 {
            return -1;
        }
        let mut cb_data = UsbCallbackData {
            sema: (*dev).io_sema,
            return_code: 0,
            return_size: 0,
        };
        let mut ret = sce_usbd_bulk_transfer(
            (*dev).bulk_ep_o,
            packet as *mut c_void,
            31,
            usb_cb_ptr(),
            core::ptr::addr_of_mut!(cb_data) as *mut c_void,
        );
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        if ret != USB_RC_OK {
            usb_bulk_reset(dev, 3);
        }
        ret
    }
}

#[inline(never)]
fn usb_bulk_transfer(
    dev: *mut MassDev,
    direction: i32,
    buffer: *mut c_void,
    transfer_size: u32,
) -> i32 {
    unsafe {
        let mut cb_data = UsbTransferCallbackData {
            sema: (*dev).io_sema,
            pipe: if direction == USB_BLK_EP_IN {
                (*dev).bulk_ep_i
            } else {
                (*dev).bulk_ep_o
            },
            buffer: buffer as *mut u8,
            return_code: 0,
            remaining: transfer_size,
        };
        let mut ret = perform_bulk_transfer(core::ptr::addr_of_mut!(cb_data));
        if ret == USB_RC_OK {
            WaitSema(cb_data.sema);
            ret = cb_data.return_code;
        }
        if ret != USB_RC_OK {
            usb_bulk_clear_halt(dev, direction);
        }
        ret
    }
}

// --- usb_queue_cmd / device lifecycle (usb_mass.c) ---

#[inline(never)]
fn ucmd_ptr() -> *mut UsbmassCmd {
    core::hint::black_box(core::ptr::addr_of_mut!(UCMD))
}

#[inline(never)]
fn ucmd_tag_ptr() -> *mut u32 {
    core::hint::black_box(core::ptr::addr_of_mut!(UCMD_TAG))
}

#[inline(never)]
extern "C" fn usb_queue_cmd(
    scsi: *mut ScsiInterface,
    cmd: *const u8,
    cmd_len: u32,
    data: *mut u8,
    data_len: u32,
    data_wr: u32,
) -> i32 {
    unsafe {
        let dev = (*scsi).priv_ as *mut MassDev;
        let ucmd = ucmd_ptr();
        let tagp = ucmd_tag_ptr();
        *tagp += 1;
        let tag = *tagp;
        (*ucmd).dev = dev;
        (*ucmd).cmd_count = 0;
        (*ucmd).cbw.signature = CBW_TAG;
        (*ucmd).cbw.tag = tag;
        (*ucmd).cbw.data_transfer_length = data_len;
        (*ucmd).cbw.flags = if data_wr != 0 { 0 } else { 0x80 };
        (*ucmd).cbw.lun = 0;
        (*ucmd).cbw.com_length = cmd_len as u8;
        core::ptr::copy_nonoverlapping(cmd, (*ucmd).cbw.com_data.as_mut_ptr(), cmd_len as usize);
        (*ucmd).csw.signature = CSW_TAG;
        (*ucmd).csw.tag = tag;
        (*ucmd).csw.data_residue = 0;
        (*ucmd).csw.status = 0;

        let mut result = -EIO;
        if usb_bulk_command(dev, core::ptr::addr_of_mut!((*ucmd).cbw)) == USB_RC_OK {
            let rcode = if data_len > 0 {
                usb_bulk_transfer(
                    dev,
                    if data_wr != 0 {
                        USB_BLK_EP_OUT
                    } else {
                        USB_BLK_EP_IN
                    },
                    data as *mut c_void,
                    data_len,
                )
            } else {
                USB_RC_OK
            };
            result = usb_bulk_manage_status(dev, tag);
            if rcode != USB_RC_OK {
                result = -EIO;
            }
        }
        result
    }
}

#[inline(never)]
fn usb_mass_find_device(dev_id: i32, create: bool) -> *mut MassDev {
    unsafe {
        let base = mass_devices();
        let mut found = core::ptr::null_mut::<MassDev>();
        let mut i = 0;
        while i < 2 {
            let cand = base.add(i);
            if (*cand).dev_id == dev_id {
                found = cand;
                break;
            } else if create && found.is_null() && (*cand).dev_id == -1 {
                found = cand;
                break;
            }
            i += 1;
        }
        found
    }
}

#[inline(never)]
fn usb_bulk_probe_endpoint(dev_id: i32, dev: *mut MassDev, endpoint: *const UsbEndpointDescriptor) {
    unsafe {
        if endpoint.is_null() {
            return;
        }
        if (*endpoint).bm_attributes == USB_ENDPOINT_XFER_BULK {
            if (*endpoint).b_endpoint_address & USB_ENDPOINT_DIR_MASK == USB_DIR_OUT
                && (*dev).bulk_ep_o < 0
            {
                (*dev).bulk_ep_o = sceUsbdOpenPipeAligned(dev_id, endpoint);
            } else if (*endpoint).b_endpoint_address & USB_ENDPOINT_DIR_MASK == USB_DIR_IN
                && (*dev).bulk_ep_i < 0
            {
                (*dev).bulk_ep_i = sceUsbdOpenPipe(dev_id, endpoint);
            }
        }
    }
}

#[inline(never)]
extern "C" fn usb_mass_probe(dev_id: i32) -> i32 {
    unsafe {
        let existing = usb_mass_find_device(dev_id, false);
        if !existing.is_null() && (*existing).status & USBMASS_DEV_STAT_CONN != 0 {
            return 0;
        }
        let device = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), USB_DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if device.is_null() {
            return 0;
        }
        if (*device).b_num_configurations < 1 {
            return 0;
        }
        let config =
            sceUsbdScanStaticDescriptor(dev_id, device as *mut c_void, USB_DT_CONFIG)
                as *const UsbConfigDescriptor;
        if config.is_null() {
            return 0;
        }
        let need = core::mem::size_of::<UsbConfigDescriptor>()
            + core::mem::size_of::<UsbInterfaceDescriptor>();
        if (*config).b_num_interfaces < 1 || ((*config).w_total_length as usize) < need {
            return 0;
        }
        let intf = (config as *const u8).add((*config).b_length as usize)
            as *const UsbInterfaceDescriptor;
        if (*intf).b_interface_class != USB_CLASS_MASS_STORAGE
            || ((*intf).b_interface_sub_class != USB_SUBCLASS_MASS_SCSI
                && (*intf).b_interface_sub_class != USB_SUBCLASS_MASS_SFF_8070I)
            || (*intf).b_interface_protocol != USB_PROTOCOL_MASS_BULK_ONLY
            || (*intf).b_num_endpoints < 2
        {
            return 0;
        }
        1
    }
}

#[inline(never)]
extern "C" fn usb_mass_connect(dev_id: i32) -> i32 {
    unsafe {
        let dev = usb_mass_find_device(dev_id, true);
        if dev.is_null() {
            return 1;
        }
        if (*dev).dev_id != -1 {
            return 1;
        }
        (*dev).status = 0;
        (*dev).bulk_ep_i = -1;
        (*dev).bulk_ep_o = -1;
        (*dev).control_ep = sceUsbdOpenPipe(dev_id, core::ptr::null());

        let device = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), USB_DT_DEVICE)
            as *mut c_void;
        let config = sceUsbdScanStaticDescriptor(dev_id, device, USB_DT_CONFIG)
            as *const UsbConfigDescriptor;
        let interface = (config as *const u8).add((*config).b_length as usize)
            as *const UsbInterfaceDescriptor;
        (*dev).interface_number = (*interface).b_interface_number;
        (*dev).interface_alt = (*interface).b_alternate_setting;

        let ep_count = (*interface).b_num_endpoints as i32;
        let mut endpoint = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), USB_DT_ENDPOINT)
            as *const UsbEndpointDescriptor;
        usb_bulk_probe_endpoint(dev_id, dev, endpoint);
        let mut i = 1;
        while i < ep_count {
            endpoint =
                (endpoint as *const u8).add((*endpoint).b_length as usize) as *const UsbEndpointDescriptor;
            usb_bulk_probe_endpoint(dev_id, dev, endpoint);
            i += 1;
        }

        if (*dev).bulk_ep_i < 0 || (*dev).bulk_ep_o < 0 {
            usb_mass_release(dev);
            return -1;
        }

        let sema = IopSema {
            attr: 0,
            option: 0,
            initial: 0,
            max: 1,
        };
        (*dev).io_sema = CreateSema(core::ptr::addr_of!(sema) as *const c_void);
        if (*dev).io_sema < 0 {
            usb_mass_release(dev);
            return -1;
        }

        (*dev).config_id = (*config).b_configuration_value;
        (*dev).status = USBMASS_DEV_STAT_CONN;
        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
        (*dev).dev_id = dev_id;
        SignalSema(*update_sema_ptr());
    }
    0
}

#[inline(never)]
fn usb_mass_release(dev: *mut MassDev) {
    unsafe {
        if (*dev).bulk_ep_i >= 0 {
            sceUsbdClosePipe((*dev).bulk_ep_i);
        }
        if (*dev).bulk_ep_o >= 0 {
            sceUsbdClosePipe((*dev).bulk_ep_o);
        }
        (*dev).bulk_ep_i = -1;
        (*dev).bulk_ep_o = -1;
        (*dev).control_ep = -1;
        (*dev).status = 0;
    }
}

#[inline(never)]
extern "C" fn usb_mass_disconnect(dev_id: i32) -> i32 {
    unsafe {
        let dev = usb_mass_find_device(dev_id, false);
        if dev.is_null() {
            return 0;
        }
        if (*dev).status & USBMASS_DEV_STAT_CONN != 0 {
            usb_mass_release(dev);
            (*dev).dev_id = -1;
            DeleteSema((*dev).io_sema);
            let scsi = core::ptr::addr_of_mut!((*dev).scsi);
            scsi_disconnect(scsi);
        }
    }
    0
}

#[inline(never)]
extern "C" fn usb_mass_update(_arg: *mut c_void) {
    unsafe {
        let base = mass_devices();
        let sema = *update_sema_ptr();
        loop {
            WaitSema(sema);
            // Snapshot new devices (upstream collects then connects).
            let mut new_devs: [*mut MassDev; 2] =
                [core::ptr::null_mut(), core::ptr::null_mut()];
            let mut count = 0usize;
            let mut i = 0;
            while i < 2 {
                let dev = base.add(i);
                if (*dev).dev_id != -1
                    && (*dev).status & USBMASS_DEV_STAT_CONN != 0
                    && (*dev).status & USBMASS_DEV_STAT_CONF == 0
                {
                    *new_devs.as_mut_ptr().add(count) = dev;
                    count += 1;
                }
                i += 1;
            }
            let mut j = 0usize;
            while j < count {
                let dev = *new_devs.as_ptr().add(j);
                let mut ret = usb_set_configuration(dev, (*dev).config_id as i32);
                if ret != USB_RC_OK {
                    usb_mass_release(dev);
                    j += 1;
                    continue;
                }
                ret = usb_set_interface(
                    dev,
                    (*dev).interface_number as i32,
                    (*dev).interface_alt as i32,
                );
                if ret != USB_RC_OK {
                    if ret == USB_RC_STALL {
                        usb_bulk_clear_halt(dev, USB_BLK_EP_IN);
                        usb_bulk_clear_halt(dev, USB_BLK_EP_OUT);
                    } else {
                        usb_mass_release(dev);
                        j += 1;
                        continue;
                    }
                }
                let mut path = [0u8; 16];
                sceUsbdGetDeviceLocation((*dev).dev_id, path.as_mut_ptr());
                (*dev).scsi.dev_nr = if path[0] == 2 {
                    0
                } else if path[0] == 1 {
                    1
                } else {
                    2
                };
                (*dev).status |= USBMASS_DEV_STAT_CONF;
                scsi_connect(core::ptr::addr_of_mut!((*dev).scsi));
                DelayThread(5000);
                j += 1;
            }
        }
    }
}

#[inline(never)]
fn usb_mass_init_device(dev: *mut MassDev) {
    unsafe {
        (*dev).status = 0;
        (*dev).dev_id = -1;
        (*dev).scsi.priv_ = dev as *mut c_void;
        (*dev).scsi.name = b"usb\0".as_ptr();
        (*dev).scsi.max_sectors = 128;
        (*dev).scsi.get_max_lun = Some(usb_bulk_get_max_lun);
        (*dev).scsi.queue_cmd = Some(usb_queue_cmd);
    }
}

#[inline(never)]
fn usb_mass_init_driver(drv: *mut LddOps) {
    unsafe {
        (*drv).next = core::ptr::null_mut();
        (*drv).prev = core::ptr::null_mut();
        (*drv).name = b"mass-stor\0".as_ptr();
        (*drv).probe = Some(usb_mass_probe);
        (*drv).connect = Some(usb_mass_connect);
        (*drv).disconnect = Some(usb_mass_disconnect);
    }
}

#[inline(never)]
fn usb_mass_driver_ptr() -> *mut LddOps {
    core::hint::black_box(core::ptr::addr_of_mut!(USB_HUB_DRIVER))
}

#[inline(never)]
fn usb_mass_init() -> i32 {
    unsafe {
        let base = mass_devices();
        let mut i = 0;
        while i < 2 {
            usb_mass_init_device(base.add(i));
            i += 1;
        }
        let sema = IopSema {
            attr: 0,
            option: 0,
            initial: 0,
            max: 1,
        };
        *update_sema_ptr() = CreateSema(core::ptr::addr_of!(sema) as *const c_void);

        let drv = usb_mass_driver_ptr();
        usb_mass_init_driver(drv);

        let ret = sceUsbdRegisterLdd(drv);
        if ret < 0 {
            return -1;
        }
        let th = IopThread::new(usb_mass_update, 0x10, 2 * 1024);
        let tid = CreateThread(core::ptr::addr_of!(th) as *mut c_void);
        if tid < 0 {
            return -1;
        }
        if StartThread(tid, core::ptr::null_mut()) != 0 {
            DeleteThread(tid);
            return -1;
        }
    }
    0
}

// --- scsi.c (SCSI command layer over the BDM block device) ---

/// SCSI opcodes (scsi.h).
const SCSI_TEST_UNIT_READY: u8 = 0x00;
/// REQUEST_SENSE.
const SCSI_REQUEST_SENSE: u8 = 0x03;
/// INQUIRY.
const SCSI_INQUIRY: u8 = 0x12;
/// START_STOP_UNIT.
const SCSI_START_STOP_UNIT: u8 = 0x1B;
/// READ_CAPACITY_10.
const SCSI_READ_CAPACITY_10: u8 = 0x25;
/// READ_10.
const SCSI_READ_10: u8 = 0x28;
/// WRITE_10.
const SCSI_WRITE_10: u8 = 0x2A;
/// READ_16.
const SCSI_READ_16: u8 = 0x88;
/// WRITE_16.
const SCSI_WRITE_16: u8 = 0x8A;
/// SERVICE_ACTION_IN.
const SCSI_SERVICE_ACTION_IN: u8 = 0x9E;

/// `inquiry_data` (36 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct InquiryData {
    /// Peripheral device type.
    pub peripheral_device_type: u8,
    /// Removable media.
    pub removable_media: u8,
    /// ISO/ECMA/ANSI.
    pub iso_ecma_ansi: u8,
    /// Response format.
    pub response_data_format: u8,
    /// Additional length.
    pub additional_length: u8,
    /// Reserved.
    pub res: [u8; 3],
    /// Vendor.
    pub vendor: [u8; 8],
    /// Product.
    pub product: [u8; 16],
    /// Revision.
    pub revision: [u8; 4],
}

/// `sense_data` (18 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SenseData {
    /// Error code.
    pub error_code: u8,
    /// Reserved.
    pub res1: u8,
    /// Sense key.
    pub sense_key: u8,
    /// Information.
    pub information: [u8; 4],
    /// Additional sense length.
    pub add_sense_len: u8,
    /// Reserved.
    pub res3: [u8; 4],
    /// Additional sense code.
    pub add_sense_code: u8,
    /// Additional sense qualifier.
    pub add_sense_qual: u8,
    /// Reserved.
    pub res4: [u8; 4],
}

/// `read_capacity10_data` (8 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ReadCapacity10Data {
    /// Last LBA (big-endian).
    pub last_lba: [u8; 4],
    /// Block length (big-endian).
    pub block_length: [u8; 4],
}

/// `read_capacity16_data` (32 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ReadCapacity16Data {
    /// Last LBA MSB (big-endian).
    pub last_lba_msb: [u8; 4],
    /// Last LBA LSB (big-endian).
    pub last_lba_lsb: [u8; 4],
    /// Block length (big-endian).
    pub block_length: [u8; 4],
    /// Args.
    pub args: [u8; 4],
    /// Reserved.
    pub reserved: [u8; 16],
}

const fn block_device_new() -> BlockDevice {
    BlockDevice {
        priv_: core::ptr::null_mut(),
        name: core::ptr::null(),
        dev_nr: 0,
        par_nr: 0,
        par_id: 0,
        sector_size: 0,
        sector_offset: 0,
        sector_count: 0,
        read: None,
        write: None,
        flush: None,
        stop: None,
        path: core::ptr::null(),
    }
}

static mut G_SCSI_BD: [BlockDevice; 2] = [block_device_new(), block_device_new()];

#[inline(never)]
fn scsi_bds() -> *mut BlockDevice {
    core::hint::black_box(core::ptr::addr_of_mut!(G_SCSI_BD) as *mut BlockDevice)
}

#[inline(never)]
fn queue_cmd(
    scsi: *mut ScsiInterface,
    cmd: *const u8,
    cmd_len: u32,
    buffer: *mut u8,
    buf_size: u32,
    write: u32,
) -> i32 {
    unsafe {
        match (*scsi).queue_cmd {
            Some(f) => f(scsi, cmd, cmd_len, buffer, buf_size, write),
            None => -EIO,
        }
    }
}

#[inline(never)]
fn scsi_cmd(
    bd: *mut BlockDevice,
    cmd: u8,
    buffer: *mut c_void,
    buf_size: i32,
    cmd_size: i32,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut com_data = [0u8; 12];
        com_data[0] = cmd;
        com_data[4] = cmd_size as u8;
        queue_cmd(
            scsi,
            com_data.as_ptr(),
            12,
            buffer as *mut u8,
            buf_size as u32,
            0,
        )
    }
}

#[inline(never)]
fn scsi_cmd_test_unit_ready(bd: *mut BlockDevice) -> i32 {
    scsi_cmd(bd, SCSI_TEST_UNIT_READY, core::ptr::null_mut(), 0, 0)
}

#[inline(never)]
fn scsi_cmd_request_sense(bd: *mut BlockDevice, buffer: *mut c_void, size: i32) -> i32 {
    scsi_cmd(bd, SCSI_REQUEST_SENSE, buffer, size, size)
}

#[inline(never)]
fn scsi_cmd_inquiry(bd: *mut BlockDevice, buffer: *mut c_void, size: i32) -> i32 {
    scsi_cmd(bd, SCSI_INQUIRY, buffer, size, size)
}

#[inline(never)]
fn scsi_cmd_start_stop_unit(bd: *mut BlockDevice, param: u8) -> i32 {
    scsi_cmd(
        bd,
        SCSI_START_STOP_UNIT,
        core::ptr::null_mut(),
        0,
        param as i32,
    )
}

#[inline(never)]
fn scsi_cmd_read_capacity10(bd: *mut BlockDevice, buffer: *mut c_void, buf_size: i32) -> i32 {
    scsi_cmd(bd, SCSI_READ_CAPACITY_10, buffer, buf_size, 0)
}

#[inline(never)]
fn scsi_cmd_read_capacity16(bd: *mut BlockDevice, buffer: *mut c_void, buf_size: i32) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut com_data = [0u8; 16];
        com_data[0] = SCSI_SERVICE_ACTION_IN;
        com_data[1] = 0x10;
        com_data[13] = buf_size as u8;
        queue_cmd(
            scsi,
            com_data.as_ptr(),
            16,
            buffer as *mut u8,
            buf_size as u32,
            0,
        )
    }
}

#[inline(never)]
fn scsi_cmd_rw_sector(
    bd: *mut BlockDevice,
    lba: u64,
    buffer: *const c_void,
    sector_count: u16,
    write: u32,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let total = (*bd).sector_size.wrapping_mul(sector_count as u32);
        if lba <= 0xFFFF_FFFF {
            let mut com_data = [0u8; 12];
            com_data[0] = if write != 0 { SCSI_WRITE_10 } else { SCSI_READ_10 };
            com_data[2] = ((lba >> 24) & 0xFF) as u8;
            com_data[3] = ((lba >> 16) & 0xFF) as u8;
            com_data[4] = ((lba >> 8) & 0xFF) as u8;
            com_data[5] = (lba & 0xFF) as u8;
            com_data[7] = ((sector_count >> 8) & 0xFF) as u8;
            com_data[8] = (sector_count & 0xFF) as u8;
            queue_cmd(
                scsi,
                com_data.as_ptr(),
                12,
                buffer as *mut u8,
                total,
                write,
            )
        } else {
            let mut com_data = [0u8; 16];
            com_data[0] = if write != 0 { SCSI_WRITE_16 } else { SCSI_READ_16 };
            com_data[2] = ((lba >> 56) & 0xFF) as u8;
            com_data[3] = ((lba >> 48) & 0xFF) as u8;
            com_data[4] = ((lba >> 40) & 0xFF) as u8;
            com_data[5] = ((lba >> 32) & 0xFF) as u8;
            com_data[6] = ((lba >> 24) & 0xFF) as u8;
            com_data[7] = ((lba >> 16) & 0xFF) as u8;
            com_data[8] = ((lba >> 8) & 0xFF) as u8;
            com_data[9] = (lba & 0xFF) as u8;
            com_data[10] = 0;
            com_data[11] = 0;
            com_data[12] = ((sector_count >> 8) & 0xFF) as u8;
            com_data[13] = (sector_count & 0xFF) as u8;
            queue_cmd(
                scsi,
                com_data.as_ptr(),
                16,
                buffer as *mut u8,
                total,
                write,
            )
        }
    }
}

#[inline(never)]
fn scsi_warmup(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut stat = match (*scsi).get_max_lun {
            Some(f) => f(scsi),
            None => -1,
        };
        let mut id = InquiryData {
            peripheral_device_type: 0,
            removable_media: 0,
            iso_ecma_ansi: 0,
            response_data_format: 0,
            additional_length: 0,
            res: [0; 3],
            vendor: [0; 8],
            product: [0; 16],
            revision: [0; 4],
        };
        stat = scsi_cmd_inquiry(
            bd,
            core::ptr::addr_of_mut!(id) as *mut c_void,
            core::mem::size_of::<InquiryData>() as i32,
        );
        if stat < 0 {
            return -1;
        }
        loop {
            stat = scsi_cmd_test_unit_ready(bd);
            if stat == 0 {
                break;
            }
            let mut sd = SenseData {
                error_code: 0,
                res1: 0,
                sense_key: 0,
                information: [0; 4],
                add_sense_len: 0,
                res3: [0; 4],
                add_sense_code: 0,
                add_sense_qual: 0,
                res4: [0; 4],
            };
            stat = scsi_cmd_request_sense(
                bd,
                core::ptr::addr_of_mut!(sd) as *mut c_void,
                core::mem::size_of::<SenseData>() as i32,
            );
            if sd.error_code == 0x70 && sd.sense_key != 0x00 {
                if sd.sense_key == 0x02 && sd.add_sense_code == 0x04 && sd.add_sense_qual == 0x02 {
                    if scsi_cmd_start_stop_unit(bd, 1) != 0 {
                        return -1;
                    }
                }
            }
        }
        let mut rc10d = ReadCapacity10Data {
            last_lba: [0; 4],
            block_length: [0; 4],
        };
        if scsi_cmd_read_capacity10(
            bd,
            core::ptr::addr_of_mut!(rc10d) as *mut c_void,
            core::mem::size_of::<ReadCapacity10Data>() as i32,
        ) != 0
        {
            return -1;
        }
        (*bd).sector_count = get_bi32(rc10d.last_lba.as_ptr()) as u64;
        (*bd).sector_size = get_bi32(rc10d.block_length.as_ptr());
        (*bd).sector_offset = 0;

        if (*bd).sector_count == 0xFFFF_FFFF {
            let mut rc16d = ReadCapacity16Data {
                last_lba_msb: [0; 4],
                last_lba_lsb: [0; 4],
                block_length: [0; 4],
                args: [0; 4],
                reserved: [0; 16],
            };
            if scsi_cmd_read_capacity16(
                bd,
                core::ptr::addr_of_mut!(rc16d) as *mut c_void,
                core::mem::size_of::<ReadCapacity16Data>() as i32,
            ) == 0
            {
                (*bd).sector_count = ((get_bi32(rc16d.last_lba_msb.as_ptr()) as u64) << 32)
                    | (get_bi32(rc16d.last_lba_lsb.as_ptr()) as u64);
                (*bd).sector_size = get_bi32(rc16d.block_length.as_ptr());
                (*bd).sector_offset = 0;
            }
        }
        let _ = stat;
    }
    0
}

#[inline(never)]
extern "C" fn scsi_read(
    bd: *mut BlockDevice,
    sector_in: u64,
    buffer_in: *mut c_void,
    count: u16,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut remaining = count;
        let mut sector = sector_in;
        let mut buffer = buffer_in as *mut u8;
        while remaining > 0 {
            let sc = if remaining > (*scsi).max_sectors as u16 {
                (*scsi).max_sectors as u16
            } else {
                remaining
            };
            let mut retries = SCSI_MAX_RETRIES;
            while retries > 0 {
                if scsi_cmd_rw_sector(bd, sector, buffer as *const c_void, sc, 0) == 0 {
                    break;
                }
                retries -= 1;
            }
            if retries == 0 {
                return -EIO;
            }
            remaining -= sc;
            sector += sc as u64;
            buffer = buffer.add((sc as u32 * (*bd).sector_size) as usize);
        }
    }
    count as i32
}

#[inline(never)]
fn alloc_wrap(size: i32) -> *mut c_void {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let p = AllocSysMemory(1, size, core::ptr::null_mut());
        CpuResumeIntr(state);
        p
    }
}

#[inline(never)]
fn free_wrap(p: *mut c_void) -> i32 {
    unsafe {
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        let r = FreeSysMemory(p);
        CpuResumeIntr(state);
        r
    }
}

#[inline(never)]
extern "C" fn scsi_write(
    bd: *mut BlockDevice,
    sector_in: u64,
    buffer_in: *const c_void,
    count: u16,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let sector_size = (*bd).sector_size;
        let mut misalign_base: *mut u8 = core::ptr::null_mut();
        let mut misalign: *mut u8 = core::ptr::null_mut();
        if (buffer_in as usize & 3) != 0 {
            // Upstream uses alloca(sectorSize + 4) aligned up; heap
            // allocation here instead (documented deviation).
            let raw = alloc_wrap((sector_size + 4) as i32) as *mut u8;
            if raw.is_null() {
                return -EIO;
            }
            misalign_base = raw;
            misalign = raw;
            let rem = misalign as usize & 3;
            if rem != 0 {
                misalign = misalign.add(4 - rem);
            }
        }
        let mut remaining = count;
        let mut sector = sector_in;
        let mut buffer = buffer_in as *const u8;
        let mut result: i32 = count as i32;
        while remaining > 0 {
            let mut sc = if remaining > (*scsi).max_sectors as u16 {
                (*scsi).max_sectors as u16
            } else {
                remaining
            };
            let mut dst = buffer;
            if !misalign.is_null() {
                core::ptr::copy_nonoverlapping(buffer, misalign, sector_size as usize);
                dst = misalign;
                sc = 1;
            }
            let mut retries = SCSI_MAX_RETRIES;
            while retries > 0 {
                if scsi_cmd_rw_sector(bd, sector, dst as *const c_void, sc, 1) == 0 {
                    break;
                }
                retries -= 1;
            }
            if retries == 0 {
                result = -EIO;
                break;
            }
            remaining -= sc;
            sector += sc as u64;
            buffer = buffer.add((sc as u32 * sector_size) as usize);
        }
        if !misalign_base.is_null() {
            free_wrap(misalign_base as *mut c_void);
        }
        result
    }
}

#[inline(never)]
extern "C" fn scsi_flush(_bd: *mut BlockDevice) {}

#[inline(never)]
extern "C" fn scsi_stop(bd: *mut BlockDevice) -> i32 {
    scsi_cmd_start_stop_unit(bd, 0)
}

#[inline(never)]
fn scsi_connect(scsi: *mut ScsiInterface) {
    unsafe {
        let base = scsi_bds();
        let mut i = 0;
        while i < 2 {
            let bd = base.add(i);
            if (*bd).priv_.is_null() {
                (*bd).priv_ = scsi as *mut c_void;
                (*bd).name = (*scsi).name;
                (*bd).path = b"usb\0".as_ptr();
                (*bd).dev_nr = (*scsi).dev_nr;
                scsi_warmup(bd);
                bdm_connect_bd(bd);
                break;
            }
            i += 1;
        }
    }
}

#[inline(never)]
fn scsi_disconnect(scsi: *mut ScsiInterface) {
    unsafe {
        let base = scsi_bds();
        let mut i = 0;
        while i < 2 {
            let bd = base.add(i);
            if (*bd).priv_ == scsi as *mut c_void {
                bdm_disconnect_bd(bd);
                (*bd).priv_ = core::ptr::null_mut();
                break;
            }
            i += 1;
        }
    }
}

#[inline(never)]
fn scsi_init() -> i32 {
    unsafe {
        let base = scsi_bds();
        let mut i = 0;
        while i < 2 {
            let bd = base.add(i);
            (*bd).par_nr = 0;
            (*bd).par_id = 0x00;
            (*bd).priv_ = core::ptr::null_mut();
            (*bd).read = Some(scsi_read);
            (*bd).write = Some(scsi_write);
            (*bd).flush = Some(scsi_flush);
            (*bd).stop = Some(scsi_stop);
            i += 1;
        }
    }
    0
}

/// Module entry (`_start` in ps2sdk): scsi_init + usb_mass_init.
/// Upstream ignores argc and has no unload path / export table.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if scsi_init() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    if usb_mass_init() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    MODULE_RESIDENT_END
}
