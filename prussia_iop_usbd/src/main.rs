//! `USB_driver` IOP module (ps2sdk `iop/usb/usbd` port, v2.4,
//! based on the SCE SDK 3.1.0 module): the USB host stack —
//! OHCI host-controller engine (ED/TD rings, done-queue
//! processing, interrupt endpoint bandwidth scheduling), root
//! hub + external hub drivers, device enumeration with static
//! descriptor caching, LDD driver registry with autoloader,
//! HID report-descriptor fetching, and the `sceUsbd*` pipe API
//! consumed by class drivers (usbhdfsd, pad/serial drivers).
//! Transliteration of usbd_main/hcd/mem/td_queue/io_request/
//! endpoint/device/hub/hub_resets/timer/device_driver/
//! report_descriptor_init/usbd_api/usbd_sys. GP-register
//! switching for driver callbacks is not supported by our
//! runtime (single GP), noted where upstream does it.
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o usbd.irx
//! target/iop/release/prussia_iop_usbd`.
//!
//! NOTE on statics access: pool pointers live in globals set
//! at init; core structs are accessed through raw pointers
//! exactly like the C original.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, ChangeThreadPriority, CreateEventFlag, CreateSema, CreateThread, CpuResumeIntr,
    CpuSuspendIntr, DelayThread, DeleteEventFlag, DeleteSema, DeleteThread, EnableIntr, DisableIntr,
    FreeSysMemory, RegisterIntrHandler, RegisterLibraryEntries, ReleaseIntrHandler, ReleaseLibraryEntries,
    SetEventFlag, SignalSema, StartThread, TerminateThread, WaitEventFlag, WaitSema, iSetEventFlag,
};
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("USB_driver", 2, 4);

/// OHCI register base.
const OHCI_REG_BASE: usize = 0xBF80_1600;
/// IOP_IRQ_USB.
const IRQ_USB: i32 = 22;

/// EA_SINGLE.
const EA_SINGLE: u32 = 0;
/// WEF_OR.
const WEF_OR: i32 = 1;
/// WEF_CLEAR.
const WEF_CLEAR: i32 = 0x10;

/// Queue membership.
const NOTIN_QUEUE: u32 = 0;
/// GENTD queue.
const GENTD_QUEUE: u32 = 1;
/// ISOTD queue.
const ISOTD_QUEUE: u32 = 2;

/// Endpoint types.
const TYPE_CONTROL: u32 = 0x3F;
/// BULK.
const TYPE_BULK: u32 = 0x40;
/// ISOCHRON.
const TYPE_ISOCHRON: u32 = 0x41;

/// Device states.
const DEVICE_NOTCONNECTED: u8 = 1;
/// CONNECTED.
const DEVICE_CONNECTED: u8 = 3;
/// RESETDELAYED.
const DEVICE_RESETDELAYED: u8 = 4;
/// RESETPENDING.
const DEVICE_RESETPENDING: u8 = 5;
/// RESETCOMPLETE.
const DEVICE_RESETCOMPLETE: u8 = 6;
/// FETCHINGDESCRIPTOR.
const DEVICE_FETCHINGDESCRIPTOR: u8 = 7;
/// READY.
const DEVICE_READY: u8 = 8;

/// Port status bits.
const PORT_CONNECTION: u32 = 0;
/// ENABLE.
const PORT_ENABLE: u32 = 1;
/// SUSPEND.
const PORT_SUSPEND: u32 = 2;
/// OVER_CURRENT.
const PORT_OVER_CURRENT: u32 = 3;
/// RESET.
const PORT_RESET: u32 = 4;
/// POWER.
const PORT_POWER: u32 = 8;
/// LOW_SPEED.
const PORT_LOW_SPEED: u32 = 9;

/// Hub change bits.
const C_HUB_LOCAL_POWER: u32 = 0;
/// OVER_CURRENT.
const C_HUB_OVER_CURRENT: u32 = 1;
/// C_PORT_CONNECTION.
const C_PORT_CONNECTION: u32 = 16;
/// C_PORT_ENABLE.
const C_PORT_ENABLE: u32 = 17;
/// C_PORT_SUSPEND.
const C_PORT_SUSPEND: u32 = 18;
/// C_PORT_OVER_CURRENT.
const C_PORT_OVER_CURRENT: u32 = 19;
/// C_PORT_RESET.
const C_PORT_RESET: u32 = 20;

/// ED flag bits.
const HCED_DIR_OUT: u32 = 1 << 11;
/// DIR_IN.
const HCED_DIR_IN: u32 = 1 << 12;
/// SPEED.
const HCED_SPEED: u32 = 1 << 13;
/// SKIP.
const HCED_SKIP: u32 = 1 << 14;
/// ISOC.
const HCED_ISOC: u32 = 1 << 15;
/// DIR mask.
const HCED_DIR_MASK: u32 = HCED_DIR_OUT | HCED_DIR_IN;

/// OHCI interrupt bits.
const OHCI_INT_SO: u32 = 1 << 0;
/// WDH.
const OHCI_INT_WDH: u32 = 1 << 1;
/// SF.
const OHCI_INT_SF: u32 = 1 << 2;
/// RD.
const OHCI_INT_RD: u32 = 1 << 3;
/// UE.
const OHCI_INT_UE: u32 = 1 << 4;
/// FNO.
const OHCI_INT_FNO: u32 = 1 << 5;
/// RHSC.
const OHCI_INT_RHSC: u32 = 1 << 6;
/// OC.
const OHCI_INT_OC: u32 = 1 << 30;
/// MIE.
const OHCI_INT_MIE: u32 = 1 << 31;

/// Command status bits.
const OHCI_COM_HCR: u32 = 1 << 0;
/// CLF.
const OHCI_COM_CLF: u32 = 1 << 1;
/// BLF.
const OHCI_COM_BLF: u32 = 1 << 2;

/// Control bits.
const OHCI_CTR_CBSR: u32 = 3 << 0;
/// PLE.
const OHCI_CTR_PLE: u32 = 1 << 2;
/// IE.
const OHCI_CTR_IE: u32 = 1 << 3;
/// CLE.
const OHCI_CTR_CLE: u32 = 1 << 4;
/// BLE.
const OHCI_CTR_BLE: u32 = 1 << 5;
/// USB_OPERATIONAL.
const OHCI_CTR_USB_OPERATIONAL: u32 = 2 << 6;

/// USB direction / xfer constants (usbd.h).
pub const USB_DIR_OUT: u8 = 0;
/// DIR_IN.
pub const USB_DIR_IN: u8 = 0x80;
/// Endpoint dir mask.
pub const USB_ENDPOINT_DIR_MASK: u8 = 0x80;
/// RECIP_DEVICE.
pub const USB_RECIP_DEVICE: u8 = 0x00;
/// RECIP_INTERFACE.
pub const USB_RECIP_INTERFACE: u8 = 0x01;
/// RECIP_ENDPOINT.
pub const USB_RECIP_ENDPOINT: u8 = 0x02;
/// RECIP_OTHER.
pub const USB_RECIP_OTHER: u8 = 0x03;
/// TYPE_STANDARD.
pub const USB_TYPE_STANDARD: u8 = 0x00;
/// TYPE_CLASS.
pub const USB_TYPE_CLASS: u8 = 0x20;
/// XFER types.
pub const USB_ENDPOINT_XFER_CONTROL: u8 = 0;
/// ISOC.
pub const USB_ENDPOINT_XFER_ISOC: u8 = 1;
/// BULK.
pub const USB_ENDPOINT_XFER_BULK: u8 = 2;
/// INT.
pub const USB_ENDPOINT_XFER_INT: u8 = 3;
/// XFER mask.
pub const USB_ENDPOINT_XFERTYPE_MASK: u8 = 3;
/// Descriptor types.
pub const USB_DT_DEVICE: u8 = 1;
/// CONFIG.
pub const USB_DT_CONFIG: u8 = 2;
/// STRING.
pub const USB_DT_STRING: u8 = 3;
/// INTERFACE.
pub const USB_DT_INTERFACE: u8 = 4;
/// ENDPOINT.
pub const USB_DT_ENDPOINT: u8 = 5;
/// HUB.
pub const USB_DT_HUB: u8 = 0x29;
/// Class hub.
pub const USB_CLASS_HUB: u8 = 9;
/// Requests.
pub const USB_REQ_GET_STATUS: u8 = 0x00;
/// CLEAR_FEATURE.
pub const USB_REQ_CLEAR_FEATURE: u8 = 0x01;
/// SET_FEATURE.
pub const USB_REQ_SET_FEATURE: u8 = 0x03;
/// SET_ADDRESS.
pub const USB_REQ_SET_ADDRESS: u8 = 0x05;
/// GET_DESCRIPTOR.
pub const USB_REQ_GET_DESCRIPTOR: u8 = 0x06;
/// SET_DESCRIPTOR.
pub const USB_REQ_SET_DESCRIPTOR: u8 = 0x07;
/// GET_CONFIGURATION.
pub const USB_REQ_GET_CONFIGURATION: u8 = 0x08;
/// SET_CONFIGURATION.
pub const USB_REQ_SET_CONFIGURATION: u8 = 0x09;
/// GET_INTERFACE.
pub const USB_REQ_GET_INTERFACE: u8 = 0x0A;
/// SET_INTERFACE.
pub const USB_REQ_SET_INTERFACE: u8 = 0x0B;
/// SYNCH_FRAME.
pub const USB_REQ_SYNCH_FRAME: u8 = 0x0C;
/// RT_HUB.
pub const USB_RT_HUB: u8 = USB_TYPE_CLASS | USB_RECIP_DEVICE;
/// RT_PORT.
pub const USB_RT_PORT: u8 = USB_TYPE_CLASS | USB_RECIP_OTHER;

/// Result codes (usbd.h).
pub const USB_RC_OK: i32 = 0x000;
/// CRC.
pub const USB_RC_CRC: i32 = 0x001;
/// BITSTUFF.
pub const USB_RC_BITSTUFF: i32 = 0x002;
/// TOGGLE.
pub const USB_RC_TOGGLE: i32 = 0x003;
/// STALL.
pub const USB_RC_STALL: i32 = 0x004;
/// NORESPONSE.
pub const USB_RC_NORESPONSE: i32 = 0x005;
/// BADPID.
pub const USB_RC_BADPID: i32 = 0x006;
/// WRONGPID.
pub const USB_RC_WRONGPID: i32 = 0x007;
/// DATAOVER.
pub const USB_RC_DATAOVER: i32 = 0x008;
/// DATAUNDER.
pub const USB_RC_DATAUNDER: i32 = 0x009;
/// BUFFOVER.
pub const USB_RC_BUFFOVER: i32 = 0x00C;
/// BUFFUNDER.
pub const USB_RC_BUFFUNDER: i32 = 0x00D;
/// NOTACCESSED.
pub const USB_RC_NOTACCESSED: i32 = 0x00E;
/// NOTACCESSED2.
pub const USB_RC_NOTACCESSED2: i32 = 0x00F;
/// BADDEV.
pub const USB_RC_BADDEV: i32 = 0x101;
/// BADPIPE.
pub const USB_RC_BADPIPE: i32 = 0x102;
/// BADLENGTH.
pub const USB_RC_BADLENGTH: i32 = 0x103;
/// BADDRIVER.
pub const USB_RC_BADDRIVER: i32 = 0x104;
/// BADCONTEXT.
pub const USB_RC_BADCONTEXT: i32 = 0x105;
/// BADALIGN.
pub const USB_RC_BADALIGN: i32 = 0x106;
/// BADHUBDEPTH.
pub const USB_RC_BADHUBDEPTH: i32 = 0x107;
/// ED.
pub const USB_RC_ED: i32 = 0x111;
/// IOREQ.
pub const USB_RC_IOREQ: i32 = 0x112;
/// BADOPTION.
pub const USB_RC_BADOPTION: i32 = 0x113;
/// BUSY.
pub const USB_RC_BUSY: i32 = 0x121;
/// ABORTED.
pub const USB_RC_ABORTED: i32 = 0x122;
/// NOSUPPORT.
pub const USB_RC_NOSUPPORT: i32 = 0x131;
/// UNKNOWN.
pub const USB_RC_UNKNOWN: i32 = 0x132;

/// `UsbDeviceRequest` (usbd.h), 8 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbDeviceRequest {
    /// Request type.
    pub requesttype: u8,
    /// Request.
    pub request: u8,
    /// Value.
    pub value: u16,
    /// Index.
    pub index: u16,
    /// Length.
    pub length: u16,
}

const _: () = assert!(core::mem::size_of::<UsbDeviceRequest>() == 8);

/// Done callback.
pub type UsbdDoneCallback = extern "C" fn(i32, i32, *mut c_void);

/// `sceUsbdIsochronousPswLen` bitfield word.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct IsoPswLen(pub u16);

/// Multi-isochronous request (`sceUsbdMultiIsochronousRequest`).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct MultiIsoRequest {
    /// Buffer start.
    pub buf_start: *mut c_void,
    /// Relative start frame.
    pub rel_start_frame: u32,
    /// Packet count.
    pub num_packets: u32,
    /// Per-packet lengths.
    pub packets: [IsoPswLen; 8],
}

/// Multi-iso done callback.
pub type MultiIsoDoneCallback = extern "C" fn(i32, *mut MultiIsoRequest, *mut c_void);

/// `sceUsbdLddOps` (usbd.h).
#[repr(C)]
pub struct LddOps {
    /// Next driver.
    pub next: *mut LddOps,
    /// Previous driver.
    pub prev: *mut LddOps,
    /// Driver name.
    pub name: *const u8,
    /// Probe hook.
    pub probe: Option<extern "C" fn(i32) -> i32>,
    /// Connect hook.
    pub connect: Option<extern "C" fn(i32) -> i32>,
    /// Disconnect hook.
    pub disconnect: Option<extern "C" fn(i32) -> i32>,
    /// Reserved 1.
    pub reserved1: u32,
    /// Reserved 2.
    pub reserved2: u32,
    /// Reserved 3.
    pub reserved3: u32,
    /// Reserved 4.
    pub reserved4: u32,
    /// Reserved 5.
    pub reserved5: u32,
    /// GP segment (unused by our runtime).
    pub gp: *mut c_void,
}

/// `UsbDeviceDescriptor` (usbd.h), 18 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbDeviceDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// USB release.
    pub bcd_usb: u16,
    /// Class.
    pub b_device_class: u8,
    /// Subclass.
    pub b_device_sub_class: u8,
    /// Protocol.
    pub b_device_protocol: u8,
    /// Max packet 0.
    pub b_max_packet_size0: u8,
    /// Vendor.
    pub id_vendor: u16,
    /// Product.
    pub id_product: u16,
    /// Device release.
    pub bcd_device: u16,
    /// Manufacturer string index.
    pub i_manufacturer: u8,
    /// Product string index.
    pub i_product: u8,
    /// Serial string index.
    pub i_serial_number: u8,
    /// Num configurations.
    pub b_num_configurations: u8,
}

/// `UsbConfigDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbConfigDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// Total length.
    pub w_total_length: u16,
    /// Num interfaces.
    pub b_num_interfaces: u8,
    /// Config value.
    pub b_configuration_value: u8,
    /// Config string index.
    pub i_configuration: u8,
    /// Attributes.
    pub bm_attributes: u8,
    /// Max power (2mA units).
    pub max_power: u8,
}

/// `UsbInterfaceDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbInterfaceDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// Interface number.
    pub b_interface_number: u8,
    /// Alternate setting.
    pub b_alternate_setting: u8,
    /// Num endpoints.
    pub b_num_endpoints: u8,
    /// Class.
    pub b_interface_class: u8,
    /// Subclass.
    pub b_interface_sub_class: u8,
    /// Protocol.
    pub b_interface_protocol: u8,
    /// Interface string index.
    pub i_interface: u8,
}

/// `UsbEndpointDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbEndpointDescriptor {
    /// Length.
    pub b_length: u8,
    /// Descriptor length (sic, upstream field name).
    pub b_descriptor_length: u8,
    /// Endpoint address.
    pub b_endpoint_address: u8,
    /// Attributes.
    pub bm_attributes: u8,
    /// Max packet size low byte.
    pub w_max_packet_size_lb: u8,
    /// Max packet size high byte.
    pub w_max_packet_size_hb: u8,
    /// Polling interval.
    pub b_interval: u8,
}

/// `UsbHubDescriptor` (usbd.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbHubDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// Num ports.
    pub b_nbr_ports: u8,
    /// Characteristics low.
    pub w_hub_characteristics_lb: u8,
    /// Characteristics high.
    pub w_hub_characteristics_hb: u8,
    /// Power-on to power-good time.
    pub b_pwr_on2_pwr_good: u8,
    /// Hub controller current.
    pub b_hub_contr_current: u8,
    /// Device removable bitmap.
    pub device_removable: [u8; 32],
}

/// `UsbHidDescriptor` item.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbHidDescriptorItem {
    /// Type.
    pub b_descriptor_type: u8,
    /// Length low.
    pub w_descriptor_length_lb: u8,
    /// Length high.
    pub w_descriptor_length_hb: u8,
}

/// `UsbHidDescriptor`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UsbHidDescriptor {
    /// Length.
    pub b_length: u8,
    /// Type.
    pub b_descriptor_type: u8,
    /// HID bcd.
    pub bcd_hid: u16,
    /// Country code.
    pub b_country_code: u8,
    /// Num descriptors.
    pub b_num_descriptors: u8,
    // items follow (flexible array in C)
}

// --- internal types (usbdpriv.h) ---

/// Timer callback.
pub type TimerCallback = extern "C" fn(*mut c_void);
/// Internal completion callback.
pub type InternCallback = extern "C" fn(*mut IoRequest);

/// `UsbdTimerCbStruct_t`.
#[repr(C)]
pub struct TimerCb {
    /// Active flag.
    pub is_active: u32,
    /// Previous.
    pub prev: *mut TimerCb,
    /// Next.
    pub next: *mut TimerCb,
    /// Callback proc.
    pub callback_proc: Option<TimerCallback>,
    /// Callback arg.
    pub callback_arg: *mut c_void,
    /// Delay count (frames).
    pub delay_count: u32,
}

impl TimerCb {
    const fn new() -> Self {
        Self {
            is_active: 0,
            prev: core::ptr::null_mut(),
            next: core::ptr::null_mut(),
            callback_proc: None,
            callback_arg: core::ptr::null_mut(),
            delay_count: 0,
        }
    }
}

/// `UsbdIoRequest_t`.
#[repr(C)]
pub struct IoRequest {
    /// Id.
    pub id: u32,
    /// Busy flag.
    pub busy_flag: u32,
    /// Next.
    pub next: *mut IoRequest,
    /// Previous.
    pub prev: *mut IoRequest,
    /// Owning endpoint.
    pub endpoint: *mut Endpoint,
    /// Device request (control).
    pub dev_req: UsbDeviceRequest,
    /// Destination buffer.
    pub dest_ptr: *mut c_void,
    /// Buffer length.
    pub length: u32,
    /// Internal callback.
    pub callback_proc: Option<InternCallback>,
    /// Result code.
    pub result_code: u32,
    /// Transferred bytes.
    pub transferred_bytes: u32,
    /// Iso wait frames.
    pub wait_frames: u32,
    /// User callback arg.
    pub user_callback_arg: *mut c_void,
    /// User callback proc (regular orientation).
    pub user_callback_proc: *mut c_void,
    /// GP segment (unused; single-GP runtime).
    pub gp_seg: *mut c_void,
    /// Multi-iso request copy.
    pub req: MultiIsoRequest,
}

impl IoRequest {
    const fn new() -> Self {
        Self {
            id: 0,
            busy_flag: 0,
            next: core::ptr::null_mut(),
            prev: core::ptr::null_mut(),
            endpoint: core::ptr::null_mut(),
            dev_req: UsbDeviceRequest {
                requesttype: 0,
                request: 0,
                value: 0,
                index: 0,
                length: 0,
            },
            dest_ptr: core::ptr::null_mut(),
            length: 0,
            callback_proc: None,
            result_code: 0,
            transferred_bytes: 0,
            wait_frames: 0,
            user_callback_arg: core::ptr::null_mut(),
            user_callback_proc: core::ptr::null_mut(),
            gp_seg: core::ptr::null_mut(),
            req: MultiIsoRequest {
                buf_start: core::ptr::null_mut(),
                rel_start_frame: 0,
                num_packets: 0,
                packets: [IsoPswLen(0); 8],
            },
        }
    }
}

/// `UsbdDevice_t`.
#[repr(C)]
pub struct Device {
    /// Id.
    pub id: u32,
    /// Next sibling.
    pub next: *mut Device,
    /// Previous sibling.
    pub prev: *mut Device,
    /// Endpoint list start.
    pub endpoint_list_start: *mut Endpoint,
    /// Endpoint list end.
    pub endpoint_list_end: *mut Endpoint,
    /// Owning driver.
    pub dev_driver: *mut LddOps,
    /// Status.
    pub device_status: u8,
    /// Function address.
    pub function_address: u8,
    /// Low-speed flag.
    pub is_low_speed: u8,
    /// Reset flag.
    pub reset_flag: u8,
    /// Magic power value.
    pub magic_power_value: u32,
    /// Child list start.
    pub child_list_start: *mut Device,
    /// Child list end.
    pub child_list_end: *mut Device,
    /// Parent.
    pub parent: *mut Device,
    /// Attached port number.
    pub attached_to_port_no: u32,
    /// Private data field.
    pub priv_data_field: *mut c_void,
    /// Timer.
    pub timer: TimerCb,
    /// Embedded IO request (enumeration).
    pub io_request: IoRequest,
    /// Function delay.
    pub function_delay: u32,
    /// Static descriptor buffer.
    pub static_desc_ptr: *mut u8,
    /// Static descriptor end.
    pub static_desc_end_ptr: *mut u8,
    /// Fetch counter.
    pub fetch_descriptor_counter: u32,
    /// Report descriptor fetch cursor.
    pub report_cur_for_fetch: *mut ReportDescriptor,
    /// Report descriptor list start.
    pub report_start: *mut ReportDescriptor,
    /// Report descriptor list end.
    pub report_end: *mut ReportDescriptor,
}

impl Device {
    const fn new() -> Self {
        Self {
            id: 0,
            next: core::ptr::null_mut(),
            prev: core::ptr::null_mut(),
            endpoint_list_start: core::ptr::null_mut(),
            endpoint_list_end: core::ptr::null_mut(),
            dev_driver: core::ptr::null_mut(),
            device_status: 0,
            function_address: 0,
            is_low_speed: 0,
            reset_flag: 0,
            magic_power_value: 0,
            child_list_start: core::ptr::null_mut(),
            child_list_end: core::ptr::null_mut(),
            parent: core::ptr::null_mut(),
            attached_to_port_no: 0,
            priv_data_field: core::ptr::null_mut(),
            timer: TimerCb::new(),
            io_request: IoRequest::new(),
            function_delay: 0,
            static_desc_ptr: core::ptr::null_mut(),
            static_desc_end_ptr: core::ptr::null_mut(),
            fetch_descriptor_counter: 0,
            report_cur_for_fetch: core::ptr::null_mut(),
            report_start: core::ptr::null_mut(),
            report_end: core::ptr::null_mut(),
        }
    }
}

/// `UsbdHcTD_t` (HC area is the OHCI TD word0).
#[repr(C)]
pub struct HcTd {
    /// OHCI TD control word.
    pub hc_area: u32,
    /// Current buffer pointer.
    pub cur_buf_ptr: *mut c_void,
    /// Next TD.
    pub next: *mut HcTd,
    /// Buffer end.
    pub buffer_end: *mut c_void,
}

impl HcTd {
    const fn new() -> Self {
        Self {
            hc_area: 0,
            cur_buf_ptr: core::ptr::null_mut(),
            next: core::ptr::null_mut(),
            buffer_end: core::ptr::null_mut(),
        }
    }
}

/// `UsbdHcIsoTD_t`.
#[repr(C)]
pub struct HcIsoTd {
    /// OHCI iso TD word0.
    pub hc_area: u32,
    /// Buffer page 0.
    pub buffer_page0: *mut c_void,
    /// Next.
    pub next: *mut HcIsoTd,
    /// Buffer end.
    pub buffer_end: *mut c_void,
    /// Packet status words.
    pub psw: [u16; 8],
}

impl HcIsoTd {
    const fn new() -> Self {
        Self {
            hc_area: 0,
            buffer_page0: core::ptr::null_mut(),
            next: core::ptr::null_mut(),
            buffer_end: core::ptr::null_mut(),
            psw: [0; 8],
        }
    }
}

/// ED HC area union.
#[repr(C)]
#[derive(Clone, Copy)]
pub union HcEdArea {
    /// Fields.
    pub stru: HcEdAreaFields,
    /// Word view.
    pub as_u32: u32,
}

/// ED HC area fields.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct HcEdAreaFields {
    /// Format/flags word (low 16 of ED word0).
    pub hc_area: u16,
    /// Max packet size.
    pub max_packet_size: u16,
}

/// `UsbdHcED_t`.
#[repr(C)]
pub struct HcEd {
    /// HC control word union.
    pub hc_area: HcEdArea,
    /// TD tail.
    pub td_tail: *mut HcTd,
    /// TD head (low bits = halt/carried).
    pub td_head: *mut HcTd,
    /// Next ED.
    pub next: *mut HcEd,
}

impl HcEd {
    const fn new() -> Self {
        Self {
            hc_area: HcEdArea { as_u32: 0 },
            td_tail: core::ptr::null_mut(),
            td_head: core::ptr::null_mut(),
            next: core::ptr::null_mut(),
        }
    }
}

/// `UsbdEndpoint_t`.
#[repr(C)]
pub struct Endpoint {
    /// Id.
    pub id: u32,
    /// Queue membership.
    pub in_td_queue: u32,
    /// Next (device list).
    pub next: *mut Endpoint,
    /// Previous (device list).
    pub prev: *mut Endpoint,
    /// Busy-list next.
    pub busy_next: *mut Endpoint,
    /// Busy-list previous.
    pub busy_prev: *mut Endpoint,
    /// Owning device.
    pub device: *mut Device,
    /// IO request list start.
    pub io_req_list_start: *mut IoRequest,
    /// IO request list end.
    pub io_req_list_end: *mut IoRequest,
    /// HC endpoint.
    pub hc_ed: *mut HcEd,
    /// Endpoint type.
    pub endpoint_type: u32,
    /// Isochronous last frame number.
    pub isochron_last_frame_num: u32,
    /// Timer.
    pub timer: TimerCb,
    /// Alignment flag.
    pub align_flag: u32,
    /// Scheduling index.
    pub scheduling_index: u8,
    /// Wait-high.
    pub wait_high: u8,
    /// Wait-low.
    pub wait_low: u8,
    /// Packet size for scheduling.
    pub packet_size_for_scheduling: u8,
}

impl Endpoint {
    const fn new() -> Self {
        Self {
            id: 0,
            in_td_queue: 0,
            next: core::ptr::null_mut(),
            prev: core::ptr::null_mut(),
            busy_next: core::ptr::null_mut(),
            busy_prev: core::ptr::null_mut(),
            device: core::ptr::null_mut(),
            io_req_list_start: core::ptr::null_mut(),
            io_req_list_end: core::ptr::null_mut(),
            hc_ed: core::ptr::null_mut(),
            endpoint_type: 0,
            isochron_last_frame_num: 0,
            timer: TimerCb::new(),
            align_flag: 0,
            scheduling_index: 0,
            wait_high: 0,
            wait_low: 0,
            packet_size_for_scheduling: 0,
        }
    }
}

/// `UsbdReportDescriptor_t` header (data follows).
#[repr(C)]
pub struct ReportDescriptor {
    /// Next.
    pub next: *mut ReportDescriptor,
    /// Previous.
    pub prev: *mut ReportDescriptor,
    /// Config number.
    pub cfg_num: u32,
    /// Interface number.
    pub if_num: u32,
    /// Length.
    pub length: u32,
    // data bytes follow
}

/// `UsbdUsbHub_t`.
#[repr(C)]
pub struct UsbHubDev {
    /// Next hub.
    pub next: *mut UsbHubDev,
    /// Pad.
    pub pad1: [u32; 1],
    /// Allocated count stamp.
    pub cur_allocated_count: u32,
    /// Device.
    pub dev: *mut Device,
    /// Control endpoint.
    pub control_ep: *mut Endpoint,
    /// Status-change endpoint.
    pub status_change_ep: *mut Endpoint,
    /// Control IO request.
    pub control_io_req: IoRequest,
    /// Status IO request.
    pub status_io_req: IoRequest,
    /// Max power.
    pub max_power: u32,
    /// Self-powered flag.
    pub is_self_powered: u32,
    /// Hub descriptor.
    pub desc: UsbHubDescriptor,
    /// Pad.
    pub pad2: [u32; 6],
    /// Child device count.
    pub num_child_devices: u32,
    /// Port counter.
    pub port_counter: u32,
    /// Hub status counter.
    pub hub_status_counter: u32,
    /// Hub status.
    pub hub_status: u16,
    /// Hub status change.
    pub hub_status_change: u16,
    /// Port status change.
    pub port_status_change: u32,
    /// Status-change bitmap bytes.
    pub status_change_info: [u8; 8],
    /// Pad.
    pub pad3: [u32; 6],
}

impl UsbHubDev {
    const fn new() -> Self {
        Self {
            next: core::ptr::null_mut(),
            pad1: [0; 1],
            cur_allocated_count: 0,
            dev: core::ptr::null_mut(),
            control_ep: core::ptr::null_mut(),
            status_change_ep: core::ptr::null_mut(),
            control_io_req: IoRequest::new(),
            status_io_req: IoRequest::new(),
            max_power: 0,
            is_self_powered: 0,
            desc: UsbHubDescriptor {
                b_length: 0,
                b_descriptor_type: 0,
                b_nbr_ports: 0,
                w_hub_characteristics_lb: 0,
                w_hub_characteristics_hb: 0,
                b_pwr_on2_pwr_good: 0,
                b_hub_contr_current: 0,
                device_removable: [0; 32],
            },
            pad2: [0; 6],
            num_child_devices: 0,
            port_counter: 0,
            hub_status_counter: 0,
            hub_status: 0,
            hub_status_change: 0,
            port_status_change: 0,
            status_change_info: [0; 8],
            pad3: [0; 6],
        }
    }
}

/// `HcCA` (256-byte aligned communication area).
#[repr(C, align(256))]
pub struct HcCa {
    /// Interrupt ED table.
    pub interrupt_table: [*mut HcEd; 32],
    /// Frame number.
    pub frame_number: u16,
    /// Pad.
    pub pad: u16,
    /// Done head.
    pub done_head: *mut HcTd,
    /// Reserved.
    pub reserved: [u8; 116],
    /// Pad2 (to 256 bytes).
    pub pad2: u32,
}

/// OHCI registers (`OhciRegs`).
#[repr(C)]
pub struct OhciRegs {
    /// Revision.
    pub hc_revision: u32,
    /// Control.
    pub hc_control: u32,
    /// Command status.
    pub hc_command_status: u32,
    /// Interrupt status.
    pub hc_interrupt_status: u32,
    /// Interrupt enable.
    pub hc_interrupt_enable: u32,
    /// Interrupt disable.
    pub hc_interrupt_disable: u32,
    /// HCCA pointer.
    pub hc_hcca: *mut HcCa,
    /// Period current ED.
    pub hc_period_current_ed: *mut HcEd,
    /// Control head ED.
    pub hc_control_head_ed: *mut HcEd,
    /// Control current ED.
    pub hc_control_current_ed: *mut HcEd,
    /// Bulk head ED.
    pub hc_bulk_head_ed: *mut HcEd,
    /// Bulk current ED.
    pub hc_bulk_current_ed: *mut HcEd,
    /// Done head.
    pub hc_done_head: u32,
    /// FM interval.
    pub hc_fm_interval: u32,
    /// FM remaining.
    pub hc_fm_remaining: u32,
    /// FM number.
    pub hc_fm_number: u32,
    /// Periodic start.
    pub hc_periodic_start: u32,
    /// LS threshold.
    pub hc_ls_threshold: u32,
    /// RH descriptor A.
    pub hc_rh_descriptor_a: u32,
    /// RH descriptor B.
    pub hc_rh_descriptor_b: u32,
    /// RH status.
    pub hc_rh_status: u32,
    /// RH port status.
    pub hc_rh_port_status: [u32; 2],
}

/// `UsbdMemoryPool_t`.
pub struct MemPool {
    ohci_regs: *mut OhciRegs,
    hc_hcca: *mut HcCa,
    hc_ed_buf: *mut HcEd,
    free_hc_td_list: *mut HcTd,
    hc_td_buf: *mut HcTd,
    hc_td_buf_end: *mut HcTd,
    free_hc_iso_td_list: *mut HcIsoTd,
    hc_iso_td_buf: *mut HcIsoTd,
    hc_iso_td_buf_end: *mut HcIsoTd,
    hc_td_to_io_req_lut: *mut *mut IoRequest,
    hc_iso_td_to_io_req_lut: *mut *mut IoRequest,
    io_req_buf_ptr: *mut IoRequest,
    free_io_req_list: *mut IoRequest,
    free_io_req_list_end: *mut IoRequest,
    device_tree_buf: *mut Device,
    free_device_list_start: *mut Device,
    free_device_list_end: *mut Device,
    endpoint_buf: *mut Endpoint,
    free_ep_list_start: *mut Endpoint,
    free_ep_list_end: *mut Endpoint,
    td_queue_start: *mut Endpoint,
    td_queue_end: *mut Endpoint,
    interrupt_bandwidth_scheduling_values: [u32; 32],
    delay_resets: u32,
    interrupt_counters: [i32; 9],
    timer_list_start: *mut TimerCb,
    timer_list_end: *mut TimerCb,
    device_tree_root: *mut Device,
}

/// `UsbdConfig_t`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct UsbdConfig {
    /// Max devices.
    pub max_devices: i32,
    /// Max endpoints.
    pub max_endpoints: i32,
    /// Max transfer descriptors.
    pub max_transf_desc: i32,
    /// Max iso transfer descriptors.
    pub max_iso_transf_desc: i32,
    /// Max IO requests.
    pub max_io_reqs: i32,
    /// Max static descriptor size per device.
    pub max_static_desc_size: i32,
    /// Max hub devices.
    pub max_hub_devices: i32,
    /// Max ports per hub.
    pub max_ports_per_hub: i32,
    /// Allocated size (unused accounting).
    pub allocated_size_unused: i32,
    /// HCD thread priority.
    pub hcd_thread_prio: i32,
    /// Callback thread priority.
    pub cb_thread_prio: i32,
    /// Current descriptor number (HID fetch enable).
    pub cur_desc_num: i32,
}

/// Default config; the `mini` flavor (upstream `MINI_DRIVER`)
/// starts from a zeroed config filled only by argv parameters.
const CONFIG_DEFAULT: UsbdConfig = if cfg!(feature = "mini") {
    UsbdConfig {
        max_devices: 0,
        max_endpoints: 0,
        max_transf_desc: 0,
        max_iso_transf_desc: 0,
        max_io_reqs: 0,
        max_static_desc_size: 0,
        max_hub_devices: 0,
        max_ports_per_hub: 0,
        allocated_size_unused: 0,
        hcd_thread_prio: 0,
        cb_thread_prio: 0,
        cur_desc_num: 0,
    }
} else {
    UsbdConfig {
        max_devices: 0x20,
        max_endpoints: 0x40,
        max_transf_desc: 0x80,
        max_iso_transf_desc: 0x80,
        max_io_reqs: 0x100,
        max_static_desc_size: 0x200,
        max_hub_devices: 0x8,
        max_ports_per_hub: 0x8,
        allocated_size_unused: 0,
        hcd_thread_prio: 0x1E,
        cb_thread_prio: 0x24,
        cur_desc_num: 0,
    }
};

/// HCD/callback thread stack size (16 KiB default, 2 KiB mini).
const THREAD_STACK: u32 = if cfg!(feature = "mini") { 0x800 } else { 0x4000 };

/// `UsbdKernelResources_t`.
struct KernelResources {
    usbd_sema: i32,
    hcd_tid: i32,
    hcd_irq_event: i32,
    callback_tid: i32,
    callback_event: i32,
}

/// Global state.
struct Globals {
    config: UsbdConfig,
    mem_pool: *mut MemPool,
    hcd_memory_buffer: *mut c_void,
    resources: KernelResources,
    cb_list_start: *mut IoRequest,
    cb_list_end: *mut IoRequest,
    drv_list_start: *mut LddOps,
    drv_list_end: *mut LddOps,
    drv_auto_loader: *mut LddOps,
}

static mut GLOBALS: Globals = Globals {
    config: CONFIG_DEFAULT,
    mem_pool: core::ptr::null_mut(),
    hcd_memory_buffer: core::ptr::null_mut(),
    resources: KernelResources {
        usbd_sema: -1,
        hcd_tid: -1,
        hcd_irq_event: -1,
        callback_tid: -1,
        callback_event: -1,
    },
    cb_list_start: core::ptr::null_mut(),
    cb_list_end: core::ptr::null_mut(),
    drv_list_start: core::ptr::null_mut(),
    drv_list_end: core::ptr::null_mut(),
    drv_auto_loader: core::ptr::null_mut(),
};

fn g() -> *mut Globals {
    core::hint::black_box(core::ptr::addr_of_mut!(GLOBALS))
}
fn pool() -> *mut MemPool {
    unsafe { (*g()).mem_pool }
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

/// `usbdLock` (usbd_sys.c): wait on the usbd semaphore.
#[inline(never)]
fn usbd_lock() -> i32 {
    unsafe {
        let d = g();
        WaitSema((*d).resources.usbd_sema)
    }
}
/// `usbdUnlock`.
#[inline(never)]
fn usbd_unlock() -> i32 {
    unsafe {
        let d = g();
        SignalSema((*d).resources.usbd_sema)
    }
}

// --- mem.c allocators ---

#[inline(never)]
fn fetch_device_by_id(dev_id: i32) -> *mut Device {
    unsafe {
        let d = g();
        let p = pool();
        if dev_id <= 0 || dev_id >= (*d).config.max_devices {
            return core::ptr::null_mut();
        }
        let dev = (*p).device_tree_buf.add(dev_id as usize);
        if (*dev).parent.is_null() {
            return core::ptr::null_mut();
        }
        dev
    }
}

#[inline(never)]
fn fetch_endpoint_by_id(id: i32) -> *mut Endpoint {
    unsafe {
        let d = g();
        let p = pool();
        if id < 0 || id >= (*d).config.max_endpoints {
            return core::ptr::null_mut();
        }
        let ep = (*p).endpoint_buf.add(id as usize);
        if (*ep).device.is_null() {
            return core::ptr::null_mut();
        }
        ep
    }
}

#[inline(never)]
fn attach_child_device(parent: *mut Device, port_num: u32) -> *mut Device {
    unsafe {
        let p = pool();
        let new_dev = (*p).free_device_list_start;
        if new_dev.is_null() {
            return core::ptr::null_mut();
        }
        if !(*new_dev).next.is_null() {
            (*(*new_dev).next).prev = (*new_dev).prev;
        } else {
            (*p).free_device_list_end = (*new_dev).prev;
        }
        if !(*new_dev).prev.is_null() {
            (*(*new_dev).prev).next = (*new_dev).next;
        } else {
            (*p).free_device_list_start = (*new_dev).next;
        }
        (*new_dev).endpoint_list_end = core::ptr::null_mut();
        (*new_dev).endpoint_list_start = core::ptr::null_mut();
        (*new_dev).dev_driver = core::ptr::null_mut();
        (*new_dev).device_status = DEVICE_NOTCONNECTED;
        (*new_dev).reset_flag = 0;
        (*new_dev).magic_power_value = 0;
        (*new_dev).child_list_end = core::ptr::null_mut();
        (*new_dev).child_list_start = core::ptr::null_mut();
        (*new_dev).parent = parent;
        (*new_dev).attached_to_port_no = port_num;
        (*new_dev).priv_data_field = core::ptr::null_mut();
        if !parent.is_null() {
            (*new_dev).prev = (*parent).child_list_end;
            if !(*parent).child_list_end.is_null() {
                (*(*parent).child_list_end).next = new_dev;
            } else {
                (*parent).child_list_start = new_dev;
            }
            (*new_dev).next = core::ptr::null_mut();
            (*parent).child_list_end = new_dev;
        }
        new_dev
    }
}

#[inline(never)]
fn free_device(dev: *mut Device) {
    unsafe {
        let p = pool();
        let d = g();
        if dev.is_null()
            || (dev as usize) < ((*p).device_tree_buf as usize)
            || (dev as usize)
                >= ((*p).device_tree_buf.add((*d).config.max_devices as usize) as usize)
        {
            return;
        }
        (*dev).prev = (*p).free_device_list_end;
        if !(*p).free_device_list_end.is_null() {
            (*(*p).free_device_list_end).next = dev;
        } else {
            (*p).free_device_list_start = dev;
        }
        (*dev).next = core::ptr::null_mut();
        (*p).free_device_list_end = dev;
        (*dev).parent = core::ptr::null_mut();
    }
}

#[inline(never)]
fn alloc_io_request() -> *mut IoRequest {
    unsafe {
        let p = pool();
        let res = (*p).free_io_req_list;
        if res.is_null() {
            return core::ptr::null_mut();
        }
        if !(*res).next.is_null() {
            (*(*res).next).prev = (*res).prev;
        } else {
            (*p).free_io_req_list_end = (*res).prev;
        }
        if !(*res).prev.is_null() {
            (*(*res).prev).next = (*res).next;
        } else {
            (*p).free_io_req_list = (*res).next;
        }
        res
    }
}

#[inline(never)]
fn free_io_request(req: *mut IoRequest) {
    unsafe {
        let p = pool();
        let d = g();
        if req.is_null() {
            return;
        }
        if (req as usize) < ((*p).io_req_buf_ptr as usize)
            || (req as usize)
                >= ((*p).io_req_buf_ptr.add((*d).config.max_io_reqs as usize) as usize)
        {
            (*req).busy_flag = 0;
            return;
        }
        let mut pos = (*p).free_io_req_list;
        while !pos.is_null() && pos != req {
            pos = (*pos).next;
        }
        if !pos.is_null() {
            return;
        }
        (*req).busy_flag = 0;
        (*req).prev = (*p).free_io_req_list_end;
        if !(*p).free_io_req_list_end.is_null() {
            (*(*p).free_io_req_list_end).next = req;
        } else {
            (*p).free_io_req_list = req;
        }
        (*req).next = core::ptr::null_mut();
        (*p).free_io_req_list_end = req;
    }
}

#[inline(never)]
fn alloc_endpoint_for_device(dev: *mut Device, align: u32) -> *mut Endpoint {
    unsafe {
        let p = pool();
        let new_ep = (*p).free_ep_list_start;
        if new_ep.is_null() {
            return core::ptr::null_mut();
        }
        if !(*new_ep).next.is_null() {
            (*(*new_ep).next).prev = (*new_ep).prev;
        } else {
            (*p).free_ep_list_end = (*new_ep).prev;
        }
        if !(*new_ep).prev.is_null() {
            (*(*new_ep).prev).next = (*new_ep).next;
        } else {
            (*p).free_ep_list_start = (*new_ep).next;
        }
        (*new_ep).device = dev;
        (*new_ep).io_req_list_end = core::ptr::null_mut();
        (*new_ep).io_req_list_start = core::ptr::null_mut();
        (*new_ep).busy_prev = core::ptr::null_mut();
        (*new_ep).busy_next = core::ptr::null_mut();
        (*new_ep).in_td_queue = 0;
        (*new_ep).align_flag = align;
        (*new_ep).prev = (*dev).endpoint_list_end;
        if !(*dev).endpoint_list_end.is_null() {
            (*(*dev).endpoint_list_end).next = new_ep;
        } else {
            (*dev).endpoint_list_start = new_ep;
        }
        (*new_ep).next = core::ptr::null_mut();
        (*dev).endpoint_list_end = new_ep;
        new_ep
    }
}

#[inline(never)]
fn clean_up_func(dev: *mut Device, ep: *mut Endpoint) -> i32 {
    unsafe {
        let p = pool();
        let d = g();
        if ep.is_null()
            || (ep as usize) < ((*p).endpoint_buf as usize)
            || (ep as usize) >= ((*p).endpoint_buf.add((*d).config.max_endpoints as usize) as usize)
        {
            return 0;
        }
        if (*ep).in_td_queue != NOTIN_QUEUE {
            if !(*ep).busy_next.is_null() {
                (*(*ep).busy_next).busy_prev = (*ep).busy_prev;
            } else {
                (*p).td_queue_end = (*ep).busy_prev;
            }
            if !(*ep).busy_prev.is_null() {
                (*(*ep).busy_prev).busy_next = (*ep).busy_next;
            } else {
                (*p).td_queue_start = (*ep).busy_next;
            }
            (*ep).in_td_queue = NOTIN_QUEUE;
        }
        if !(*ep).next.is_null() {
            (*(*ep).next).prev = (*ep).prev;
        } else {
            (*dev).endpoint_list_end = (*ep).prev;
        }
        if !(*ep).prev.is_null() {
            (*(*ep).prev).next = (*ep).next;
        } else {
            (*dev).endpoint_list_start = (*ep).next;
        }
        (*ep).prev = (*p).free_ep_list_end;
        if !(*p).free_ep_list_end.is_null() {
            (*(*p).free_ep_list_end).next = ep;
        } else {
            (*p).free_ep_list_start = ep;
        }
        (*ep).next = core::ptr::null_mut();
        (*p).free_ep_list_end = ep;
        (*ep).device = core::ptr::null_mut();
    }
    0
}

#[inline(never)]
fn alloc_td() -> *mut HcTd {
    unsafe {
        let p = pool();
        let res = (*p).free_hc_td_list;
        if res.is_null() {
            return core::ptr::null_mut();
        }
        (*p).free_hc_td_list = (*res).next;
        (*res).next = core::ptr::null_mut();
        res
    }
}

#[inline(never)]
fn free_td(arg: *mut HcTd) {
    unsafe {
        if arg.is_null() {
            return;
        }
        let p = pool();
        let mut pos = (*p).free_hc_td_list;
        while !pos.is_null() && arg != pos {
            pos = (*pos).next;
        }
        if !pos.is_null() {
            return;
        }
        (*arg).next = (*p).free_hc_td_list;
        (*p).free_hc_td_list = arg;
    }
}

#[inline(never)]
fn alloc_iso_td() -> *mut HcIsoTd {
    unsafe {
        let p = pool();
        let res = (*p).free_hc_iso_td_list;
        if res.is_null() {
            return core::ptr::null_mut();
        }
        (*p).free_hc_iso_td_list = (*res).next;
        (*res).next = core::ptr::null_mut();
        res
    }
}

#[inline(never)]
fn free_iso_td(arg: *mut HcIsoTd) {
    unsafe {
        if arg.is_null() {
            return;
        }
        let p = pool();
        let mut pos = (*p).free_hc_iso_td_list;
        while !pos.is_null() && arg != pos {
            pos = (*pos).next;
        }
        if !pos.is_null() {
            return;
        }
        (*arg).next = (*p).free_hc_iso_td_list;
        (*p).free_hc_iso_td_list = arg;
    }
}

// --- timer list (timer.c) ---

#[inline(never)]
fn add_timer_callback(arg: *mut TimerCb, func: TimerCallback, cb_arg: *mut c_void, delay_in: i32) -> i32 {
    unsafe {
        let p = pool();
        if (*arg).is_active != 0 {
            return -1;
        }
        (*arg).is_active = 1;
        let mut delay = delay_in;
        if delay > 0 {
            delay -= 1;
        }
        (*arg).callback_proc = Some(func);
        (*arg).callback_arg = cb_arg;
        let mut pos = (*p).timer_list_start;
        while !pos.is_null() && delay >= (*pos).delay_count as i32 {
            delay -= (*pos).delay_count as i32;
            pos = (*pos).prev;
        }
        if !pos.is_null() {
            (*arg).next = (*pos).next;
            if !(*pos).next.is_null() {
                (*(*pos).next).prev = arg;
            } else {
                (*p).timer_list_start = arg;
            }
            (*arg).prev = pos;
            (*pos).next = arg;
            (*pos).delay_count = (*pos).delay_count.wrapping_sub(delay as u32);
        } else {
            (*arg).next = (*p).timer_list_end;
            if !(*p).timer_list_end.is_null() {
                (*(*p).timer_list_end).prev = arg;
            } else {
                (*p).timer_list_start = arg;
            }
            (*p).timer_list_end = arg;
            (*arg).prev = core::ptr::null_mut();
        }
        (*arg).delay_count = delay as u32;
        (*(*p).ohci_regs).hc_interrupt_enable = OHCI_INT_SF;
    }
    0
}

#[inline(never)]
fn cancel_timer_callback(arg: *mut TimerCb) -> i32 {
    unsafe {
        let p = pool();
        if (*arg).is_active == 0 {
            return -1;
        }
        if !(*arg).prev.is_null() {
            (*(*arg).prev).next = (*arg).next;
        } else {
            (*p).timer_list_end = (*arg).next;
        }
        if !(*arg).next.is_null() {
            (*(*arg).next).prev = (*arg).prev;
        } else {
            (*p).timer_list_start = (*arg).prev;
        }
        (*arg).is_active = 0;
        (*arg).next = core::ptr::null_mut();
        (*arg).prev = core::ptr::null_mut();
    }
    0
}

#[inline(never)]
fn handle_timer_list() {
    unsafe {
        let p = pool();
        let mut timer = (*p).timer_list_start;
        if !timer.is_null() {
            if (*timer).delay_count > 0 {
                (*timer).delay_count -= 1;
            }
            loop {
                timer = (*p).timer_list_start;
                if timer.is_null() || (*timer).delay_count as i32 > 0 {
                    break;
                }
                (*p).timer_list_start = (*timer).prev;
                if !(*timer).prev.is_null() {
                    (*(*timer).prev).next = core::ptr::null_mut();
                } else {
                    (*p).timer_list_end = core::ptr::null_mut();
                }
                (*timer).next = core::ptr::null_mut();
                (*timer).prev = core::ptr::null_mut();
                (*timer).is_active = 0;
                if let Some(f) = (*timer).callback_proc {
                    f((*timer).callback_arg);
                }
            }
        }
        if (*p).timer_list_start.is_null() {
            (*(*p).ohci_regs).hc_interrupt_disable = OHCI_INT_SF;
        }
    }
}

// --- HCD (hcd.c) ---

#[inline(always)]
fn ohci() -> *mut OhciRegs {
    OHCI_REG_BASE as *mut OhciRegs
}

#[inline(never)]
fn hcd_process_intr() {
    unsafe {
        let p = pool();
        let regs = (*p).ohci_regs;
        (*p).interrupt_counters[0] += 1;
        let hcca = (*p).hc_hcca;
        let mut intr_flags = (*regs).hc_interrupt_status & (*regs).hc_interrupt_enable;
        if intr_flags & OHCI_INT_SO != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_SO;
            intr_flags &= !OHCI_INT_SO;
            (*p).interrupt_counters[1] += 1;
        }
        let mut done_queue = ((*hcca).done_head as usize & !0xF) as *mut HcTd;
        let mut prev: *mut HcTd = core::ptr::null_mut();
        if !done_queue.is_null() {
            (*hcca).done_head = core::ptr::null_mut();
            (*regs).hc_interrupt_status = OHCI_INT_WDH;
            while !done_queue.is_null() {
                let nxt = (*done_queue).next;
                (*done_queue).next = prev;
                prev = done_queue;
                done_queue = nxt;
            }
            while !prev.is_null() {
                let next_tmp = (*prev).next;
                let in_gen = (prev as usize) >= ((*p).hc_td_buf as usize)
                    && (prev as usize) < ((*p).hc_td_buf_end as usize);
                let in_iso = (prev as usize) >= ((*p).hc_iso_td_buf as usize)
                    && (prev as usize) < ((*p).hc_iso_td_buf_end as usize);
                if !in_gen && in_iso {
                    process_done_queue_iso_td(prev as *mut HcIsoTd);
                } else if in_gen {
                    process_done_queue_gen_td(prev);
                }
                prev = next_tmp;
            }
            intr_flags &= !OHCI_INT_WDH;
            (*p).interrupt_counters[2] += 1;
        }
        if intr_flags & OHCI_INT_SF != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_SF;
            handle_timer_list();
            intr_flags &= !OHCI_INT_SF;
            (*p).interrupt_counters[3] += 1;
        }
        if intr_flags & OHCI_INT_RD != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_RD;
            intr_flags &= !OHCI_INT_RD;
            (*p).interrupt_counters[4] += 1;
        }
        if intr_flags & OHCI_INT_UE != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_UE;
            intr_flags &= !OHCI_INT_UE;
            (*p).interrupt_counters[5] += 1;
        }
        if intr_flags & OHCI_INT_FNO != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_FNO;
            intr_flags &= !OHCI_INT_FNO;
            (*p).interrupt_counters[6] += 1;
        }
        if intr_flags & OHCI_INT_RHSC != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_RHSC;
            handle_rhsc();
            intr_flags &= !OHCI_INT_RHSC;
            (*p).interrupt_counters[7] += 1;
        }
        if intr_flags & OHCI_INT_OC != 0 {
            (*regs).hc_interrupt_status = OHCI_INT_OC;
            intr_flags &= !OHCI_INT_OC;
            (*p).interrupt_counters[8] += 1;
        }
        intr_flags &= !OHCI_INT_MIE;
        if intr_flags != 0 {
            (*regs).hc_interrupt_disable = intr_flags;
        }
    }
}

#[inline(never)]
fn post_intr_enable_function() {
    unsafe {
        let p = pool();
        (*(*p).ohci_regs).hc_interrupt_disable = OHCI_INT_MIE;
        let mut lw_busy: i32 = 0;
        loop {
            let val = core::ptr::read_volatile(0xBFC0_0000 as *const u32);
            core::hint::black_box(val);
            lw_busy -= 1;
            if lw_busy <= 0 {
                break;
            }
        }
        (*(*p).ohci_regs).hc_interrupt_enable = OHCI_INT_MIE;
    }
}

#[inline(never)]
fn init_hardware(regs: *mut OhciRegs) -> i32 {
    unsafe {
        (*regs).hc_interrupt_disable = !0u32;
        (*regs).hc_control &= !0x3Cu32;
        DelayThread(2000);
        (*regs).hc_command_status = OHCI_COM_HCR;
        (*regs).hc_control = 0;
        let mut i = 1;
        while i < 1000 {
            if (*regs).hc_command_status & OHCI_COM_HCR == 0 {
                return 0;
            }
            let mut lw_busy: i32 = 0;
            loop {
                let val = core::ptr::read_volatile(0xBFC0_0000 as *const u32);
                core::hint::black_box(val);
                lw_busy -= 1;
                if lw_busy <= 0 {
                    break;
                }
            }
            i += 1;
        }
    }
    -1
}

#[inline(never)]
fn init_hcd_structs() -> i32 {
    unsafe {
        let gd = g();
        let regs = ohci();
        if init_hardware(regs) < 0 {
            return -1;
        }
        core::ptr::write_volatile(0xBF80_1570 as *mut u32, core::ptr::read_volatile(0xBF80_1570 as *const u32) | 0x800_0000);
        core::ptr::write_volatile(0xBF80_1680 as *mut u32, 1);
        let cfg = (*gd).config;
        // Allocate pools (separate allocations; internal layout
        // deviation from upstream's single carved block).
        let mp_raw = alloc_wrap(core::mem::size_of::<MemPool>() as i32) as *mut MemPool;
        if mp_raw.is_null() {
            return -1;
        }
        core::ptr::write_bytes(mp_raw, 0, 1);
        (*gd).mem_pool = mp_raw;
        let p = mp_raw;
        let alloc_array = |bytes: usize| -> *mut u8 {
            let r = alloc_wrap(bytes as i32) as *mut u8;
            if !r.is_null() {
                core::ptr::write_bytes(r, 0, bytes);
            }
            r
        };
        // HCCA aligned 256
        let hcca_raw = alloc_array(256 + 256);
        if hcca_raw.is_null() {
            return -1;
        }
        let hcca_addr = (hcca_raw as usize + 255) & !0xFFusize;
        (*p).hc_hcca = hcca_addr as *mut HcCa;
        (*p).ohci_regs = regs;
        let iso_buf = alloc_array(core::mem::size_of::<HcIsoTd>() * cfg.max_iso_transf_desc as usize) as *mut HcIsoTd;
        let td_buf = alloc_array(core::mem::size_of::<HcTd>() * cfg.max_transf_desc as usize) as *mut HcTd;
        let ed_ep_buf = alloc_array(core::mem::size_of::<HcEd>() * cfg.max_endpoints as usize) as *mut HcEd;
        let ed_buf = alloc_array(core::mem::size_of::<HcEd>() * 66) as *mut HcEd;
        let ep_buf = alloc_array(core::mem::size_of::<Endpoint>() * cfg.max_endpoints as usize) as *mut Endpoint;
        let dev_buf = alloc_array(core::mem::size_of::<Device>() * cfg.max_devices as usize) as *mut Device;
        let ioreq_buf = alloc_array(core::mem::size_of::<IoRequest>() * cfg.max_io_reqs as usize) as *mut IoRequest;
        let iso_lut = alloc_array(core::mem::size_of::<*mut IoRequest>() * cfg.max_iso_transf_desc as usize) as *mut *mut IoRequest;
        let td_lut = alloc_array(core::mem::size_of::<*mut IoRequest>() * cfg.max_transf_desc as usize) as *mut *mut IoRequest;
        let desc_buf = alloc_array(cfg.max_static_desc_size as usize * cfg.max_devices as usize);
        if iso_buf.is_null()
            || td_buf.is_null()
            || ed_ep_buf.is_null()
            || ed_buf.is_null()
            || ep_buf.is_null()
            || dev_buf.is_null()
            || ioreq_buf.is_null()
            || iso_lut.is_null()
            || td_lut.is_null()
            || desc_buf.is_null()
        {
            return -1;
        }
        (*gd).config.allocated_size_unused += (core::mem::size_of::<MemPool>()
            + 512
            + core::mem::size_of::<HcIsoTd>() * cfg.max_iso_transf_desc as usize
            + core::mem::size_of::<HcTd>() * cfg.max_transf_desc as usize
            + core::mem::size_of::<HcEd>() * (cfg.max_endpoints + 66) as usize
            + core::mem::size_of::<Endpoint>() * cfg.max_endpoints as usize
            + core::mem::size_of::<Device>() * cfg.max_devices as usize
            + core::mem::size_of::<IoRequest>() * cfg.max_io_reqs as usize
            + core::mem::size_of::<*mut IoRequest>()
                * (cfg.max_iso_transf_desc + cfg.max_transf_desc) as usize
            + cfg.max_static_desc_size as usize * cfg.max_devices as usize) as i32;
        (*p).hc_ed_buf = ed_buf;
        (*p).hc_iso_td_to_io_req_lut = iso_lut;
        (*p).hc_td_to_io_req_lut = td_lut;
        (*p).endpoint_buf = ep_buf;
        (*p).hc_hcca = hcca_addr as *mut HcCa;
        (*p).device_tree_buf = dev_buf;
        (*p).io_req_buf_ptr = ioreq_buf;
        // endpoints free list + hcEds
        let mut i = 0;
        while i < cfg.max_endpoints as usize {
            let ep = ep_buf.add(i);
            (*ep).id = i as u32;
            (*ep).hc_ed = ed_ep_buf.add(i);
            (*ep).prev = (*p).free_ep_list_end;
            if !(*p).free_ep_list_end.is_null() {
                (*(*p).free_ep_list_end).next = ep;
            } else {
                (*p).free_ep_list_start = ep;
            }
            (*ep).next = core::ptr::null_mut();
            (*p).free_ep_list_end = ep;
            i += 1;
        }
        (*p).td_queue_end = core::ptr::null_mut();
        (*p).td_queue_start = core::ptr::null_mut();
        // devices free list
        let mut i = 0;
        while i < cfg.max_devices as usize {
            let dev = dev_buf.add(i);
            (*dev).function_address = i as u8;
            (*dev).id = i as u32;
            (*dev).static_desc_ptr = desc_buf.add(cfg.max_static_desc_size as usize * i);
            (*dev).prev = (*p).free_device_list_end;
            if !(*p).free_device_list_end.is_null() {
                (*(*p).free_device_list_end).next = dev;
            } else {
                (*p).free_device_list_start = dev;
            }
            (*dev).next = core::ptr::null_mut();
            (*p).free_device_list_end = dev;
            i += 1;
        }
        (*p).device_tree_root = attach_child_device(core::ptr::null_mut(), 0);
        (*(*p).device_tree_root).magic_power_value = 2;
        attach_child_device((*p).device_tree_root, 1);
        attach_child_device((*p).device_tree_root, 2);
        // io requests free list
        let mut i = 0;
        while i < cfg.max_io_reqs as usize {
            let rq = ioreq_buf.add(i);
            (*rq).id = i as u32;
            (*rq).prev = (*p).free_io_req_list_end;
            if !(*p).free_io_req_list_end.is_null() {
                (*(*p).free_io_req_list_end).next = rq;
            } else {
                (*p).free_io_req_list = rq;
            }
            (*rq).next = core::ptr::null_mut();
            (*p).free_io_req_list_end = rq;
            i += 1;
        }
        (*p).free_hc_td_list = td_buf;
        (*p).hc_td_buf = td_buf;
        (*p).hc_td_buf_end = td_buf.add(cfg.max_transf_desc as usize);
        let mut i = 0;
        while i + 1 < cfg.max_transf_desc as usize {
            (*td_buf.add(i)).next = td_buf.add(i + 1);
            i += 1;
        }
        (*p).free_hc_iso_td_list = iso_buf;
        (*p).hc_iso_td_buf = iso_buf;
        (*p).hc_iso_td_buf_end = iso_buf.add(cfg.max_iso_transf_desc as usize);
        let mut i = 0;
        while i + 1 < cfg.max_iso_transf_desc as usize {
            (*iso_buf.add(i)).next = iso_buf.add(i + 1);
            i += 1;
        }
        // interrupt ED tree (63 entries)
        let hcca = (*p).hc_hcca;
        let mut i = 0usize;
        while i < 63 {
            let ed = ed_buf.add(i);
            (*ed).hc_area.as_u32 = HCED_SKIP;
            (*ed).next = if i > 0 { ed_buf.add((i - 1) >> 1) } else { core::ptr::null_mut() };
            let intr_id = i as i32 - 31;
            if intr_id >= 0 {
                let mapped = ((intr_id & 1) << 4)
                    + ((intr_id & 2) << 2)
                    + (intr_id & 4)
                    + ((intr_id & 8) >> 2)
                    + ((intr_id & 0x10) >> 4);
                (*hcca).interrupt_table[mapped as usize] = ed;
            }
            i += 1;
        }
        let ctl_ed = ed_buf.add(TYPE_CONTROL as usize);
        (*ctl_ed).hc_area.as_u32 = HCED_SKIP;
        (*regs).hc_control_head_ed = ctl_ed;
        let bulk_ed = ed_buf.add(TYPE_BULK as usize);
        (*bulk_ed).hc_area.as_u32 = HCED_SKIP;
        (*regs).hc_bulk_head_ed = bulk_ed;
        let iso_ed = ed_buf.add(TYPE_ISOCHRON as usize);
        (*iso_ed).hc_area.as_u32 = HCED_SKIP;
        (*ed_buf).next = iso_ed;
        (*regs).hc_hcca = hcca;
        (*regs).hc_fm_interval = 0x2778_2EDF;
        (*regs).hc_periodic_start = 0x2A2F;
        (*regs).hc_interrupt_enable = OHCI_INT_SO | OHCI_INT_WDH | OHCI_INT_UE | OHCI_INT_FNO
            | OHCI_INT_RHSC | OHCI_INT_MIE;
        (*regs).hc_control |= OHCI_CTR_CBSR
            | OHCI_CTR_PLE
            | OHCI_CTR_IE
            | OHCI_CTR_CLE
            | OHCI_CTR_BLE
            | OHCI_CTR_USB_OPERATIONAL;
        0
    }
}

#[inline(never)]
fn deinit_hcd() {
    unsafe {
        let p = pool();
        let gd = g();
        init_hardware(ohci());
        let mut i = (*p).free_device_list_start;
        while !i.is_null() {
            let mut desc = (*i).report_start;
            while !desc.is_null() {
                let next = (*desc).next;
                free_wrap(desc as *mut c_void);
                desc = next;
            }
            i = (*i).next;
        }
        let _ = gd;
    }
}

// --- done queue processing (td_queue.c) ---

#[inline(never)]
fn check_gen_td_queue() {
    unsafe {
        let p = pool();
        if (*p).free_hc_td_list.is_null() {
            return;
        }
        let mut cur = (*p).td_queue_start;
        while !cur.is_null() && (*cur).in_td_queue != GENTD_QUEUE {
            cur = (*cur).busy_next;
        }
        if !cur.is_null() {
            handle_io_req_list(cur);
        }
    }
}

#[inline(never)]
fn check_iso_td_queue() {
    unsafe {
        let p = pool();
        if (*p).free_hc_iso_td_list.is_null() {
            return;
        }
        let mut cur = (*p).td_queue_start;
        while !cur.is_null() && (*cur).in_td_queue != ISOTD_QUEUE {
            cur = (*cur).busy_next;
        }
        if !cur.is_null() {
            handle_io_req_list(cur);
        }
    }
}

#[inline(never)]
fn td_index(td: *const HcTd) -> usize {
    unsafe {
        let p = pool();
        (td as usize - (*p).hc_td_buf as usize) / core::mem::size_of::<HcTd>()
    }
}
#[inline(never)]
fn iso_td_index(td: *const HcIsoTd) -> usize {
    unsafe {
        let p = pool();
        (td as usize - (*p).hc_iso_td_buf as usize) / core::mem::size_of::<HcIsoTd>()
    }
}

#[inline(never)]
fn process_done_queue_gen_td(arg: *mut HcTd) {
    unsafe {
        let p = pool();
        let td_area = (*arg).hc_area;
        let cur_buf = (*arg).cur_buf_ptr;
        let buffer_end = (*arg).buffer_end;
        let lut = (*p).hc_td_to_io_req_lut.add(td_index(arg));
        let hc_res = td_area >> 28;
        let req1 = *lut;
        *lut = core::ptr::null_mut();
        if req1.is_null() {
            return;
        }
        free_td(arg);
        if !buffer_end.is_null() && td_area & 0x180000 != 0 {
            (*req1).transferred_bytes = if cur_buf.is_null() {
                (*req1).length
            } else {
                (cur_buf as usize - (*req1).dest_ptr as usize) as u32
            };
        }
        if (*req1).result_code == USB_RC_OK as u32 {
            (*req1).result_code = hc_res;
        }
        let mut first: *mut IoRequest = core::ptr::null_mut();
        let mut last: *mut IoRequest = core::ptr::null_mut();
        if hc_res != 0 || td_area & 0xE0_0000 != 0xE0_0000 {
            (*req1).prev = core::ptr::null_mut();
            first = req1;
            (*req1).next = core::ptr::null_mut();
            last = req1;
        }
        let ed = (*(*req1).endpoint).hc_ed;
        if hc_res != 0 && ((*ed).td_head as usize & 1) != 0 {
            let mut cur = ((*ed).td_head as usize & !0xF) as *mut HcTd;
            while !cur.is_null() && cur != (*ed).td_tail {
                let nxt = (*cur).next;
                free_td(cur);
                let lut2 = (*p).hc_td_to_io_req_lut.add(td_index(cur));
                let req2 = *lut2;
                *lut2 = core::ptr::null_mut();
                cur = nxt;
                if req2.is_null() {
                    continue;
                }
                let mut in_list = false;
                let mut lp = first;
                while !lp.is_null() {
                    if lp == req2 {
                        in_list = true;
                        break;
                    }
                    lp = (*lp).next;
                }
                if in_list {
                    continue;
                }
                (*req2).result_code = USB_RC_ABORTED as u32;
                (*req2).prev = last;
                if !last.is_null() {
                    (*last).next = req2;
                } else {
                    first = req2;
                }
                (*req2).next = core::ptr::null_mut();
                last = req2;
            }
            (*ed).td_head = (*ed).td_tail;
        }
        let mut pos = first;
        while !pos.is_null() {
            (*pos).busy_flag = 0;
            let next_tmp = (*pos).next;
            if !(*(*pos).endpoint).device.is_null() {
                if let Some(cb) = (*pos).callback_proc {
                    cb(pos);
                }
            } else {
                free_io_request(pos);
            }
            pos = next_tmp;
        }
        check_gen_td_queue();
    }
}

#[inline(never)]
fn process_done_queue_iso_td(arg: *mut HcIsoTd) {
    unsafe {
        let p = pool();
        let hc_area = (*arg).hc_area;
        let psw_tmp = (*arg).psw[0] as u32;
        let td_hc_res = hc_area >> 28;
        let psw_res = psw_tmp >> 12;
        let lut = (*p).hc_iso_td_to_io_req_lut.add(iso_td_index(arg));
        let psw_ofs = psw_tmp & 0x7FF;
        let req1 = *lut;
        *lut = core::ptr::null_mut();
        if req1.is_null() {
            return;
        }
        if (*req1).req.num_packets != 0 {
            core::ptr::copy_nonoverlapping(
                (*arg).psw.as_ptr(),
                (*req1).req.packets.as_mut_ptr() as *mut u16,
                8,
            );
        }
        free_iso_td(arg);
        (*req1).transferred_bytes = 0;
        if (*req1).req.num_packets != 0 {
            (*req1).result_code = td_hc_res;
        } else {
            (*req1).result_code = td_hc_res | (psw_res << 4);
            if td_hc_res == USB_RC_OK as u32
                && (psw_res == USB_RC_OK as u32 || psw_res == USB_RC_DATAUNDER as u32)
            {
                let ed_flags = (*(*(*req1).endpoint).hc_ed).hc_area.as_u32;
                if ed_flags & HCED_DIR_MASK == HCED_DIR_IN {
                    (*req1).transferred_bytes = psw_ofs;
                } else {
                    (*req1).transferred_bytes = (*req1).length;
                }
            }
        }
        (*req1).prev = core::ptr::null_mut();
        let mut list_start = req1;
        (*req1).next = core::ptr::null_mut();
        let mut list_end = req1;
        let ed = (*(*req1).endpoint).hc_ed;
        if ((*ed).td_head as usize & 1) != 0 {
            let mut cur = ((*ed).td_head as usize & !0xF) as *mut HcIsoTd;
            while !cur.is_null() && cur != (*ed).td_tail as *mut HcIsoTd {
                let nxt = (*cur).next;
                free_iso_td(cur);
                let lut2 = (*p).hc_iso_td_to_io_req_lut.add(iso_td_index(cur));
                let req2 = *lut2;
                *lut2 = core::ptr::null_mut();
                cur = nxt;
                if !req2.is_null() {
                    let mut in_list = false;
                    let mut lp = list_start;
                    while !lp.is_null() {
                        if lp == req2 {
                            in_list = true;
                            break;
                        }
                        lp = (*lp).next;
                    }
                    if !in_list {
                        (*req2).result_code = USB_RC_ABORTED as u32;
                        (*req2).prev = list_end;
                        if !list_end.is_null() {
                            (*list_end).next = req2;
                        } else {
                            list_start = req2;
                        }
                        (*req2).next = core::ptr::null_mut();
                        list_end = req2;
                    }
                }
            }
            (*ed).td_head = (*ed).td_tail;
        }
        let mut pos = list_start;
        while !pos.is_null() {
            (*pos).busy_flag = 0;
            let next_tmp = (*pos).next;
            if !(*(*pos).endpoint).device.is_null() {
                if let Some(cb) = (*pos).callback_proc {
                    cb(pos);
                }
            } else {
                free_io_request(pos);
            }
            pos = next_tmp;
        }
        check_iso_td_queue();
    }
}

// --- io_request.c (TD setup) ---

/// TD_HCAREA shifted into the high half-word (as at the call sites).
#[inline(always)]
fn td_hcarea(cc: u32, t: u32, di: u32, dp: u32, r: u32) -> u32 {
    ((cc << 12) | (t << 8) | (di << 5) | (dp << 3) | (r << 2)) << 16
}
/// TD_SETUP.
const TD_SETUP: u32 = 0;
/// TD_OUT.
const TD_OUT: u32 = 1;
/// TD_IN.
const TD_IN: u32 = 2;

/// `ED_HALTED(ed)`.
#[inline(always)]
fn ed_halted(ed: *const HcEd) -> bool {
    unsafe { ((*ed).td_head as usize & 1) != 0 }
}
/// `ED_SKIPPED(ed)`.
#[inline(always)]
fn ed_skipped(ed: *const HcEd) -> bool {
    unsafe { (*ed).hc_area.stru.hc_area & HCED_SKIP as u16 != 0 }
}

#[inline(never)]
fn unlink_ep_from_td_queue(ep: *mut Endpoint) {
    unsafe {
        let p = pool();
        if !(*ep).busy_next.is_null() {
            (*(*ep).busy_next).busy_prev = (*ep).busy_prev;
        } else {
            (*p).td_queue_end = (*ep).busy_prev;
        }
        if !(*ep).busy_prev.is_null() {
            (*(*ep).busy_prev).busy_next = (*ep).busy_next;
        } else {
            (*p).td_queue_start = (*ep).busy_next;
        }
        (*ep).in_td_queue = NOTIN_QUEUE;
    }
}

#[inline(never)]
fn enqueue_ep_td_queue(ep: *mut Endpoint, queue: u32) {
    unsafe {
        let p = pool();
        (*ep).busy_prev = (*p).td_queue_end;
        if !(*p).td_queue_end.is_null() {
            (*(*p).td_queue_end).busy_next = ep;
        } else {
            (*p).td_queue_start = ep;
        }
        (*ep).busy_next = core::ptr::null_mut();
        (*p).td_queue_end = ep;
        (*ep).in_td_queue = queue;
    }
}

#[inline(never)]
fn unlink_io_req(ep: *mut Endpoint, cur: *mut IoRequest) {
    unsafe {
        if !(*cur).next.is_null() {
            (*(*cur).next).prev = (*cur).prev;
        } else {
            (*ep).io_req_list_end = (*cur).prev;
        }
        if !(*cur).prev.is_null() {
            (*(*cur).prev).next = (*cur).next;
        } else {
            (*ep).io_req_list_start = (*cur).next;
        }
    }
}

#[inline(never)]
fn finish_setup(ep: *mut Endpoint) -> i32 {
    unsafe {
        if !(*ep).io_req_list_start.is_null() {
            return 1;
        }
        if (*ep).in_td_queue == NOTIN_QUEUE {
            return 1;
        }
        unlink_ep_from_td_queue(ep);
    }
    1
}

#[inline(never)]
fn ep_error_unqueue(ep: *mut Endpoint) -> i32 {
    unsafe {
        if (*ep).in_td_queue != NOTIN_QUEUE {
            unlink_ep_from_td_queue(ep);
        }
    }
    0
}

#[inline(never)]
fn setup_control_transfer(ep: *mut Endpoint) -> i32 {
    unsafe {
        let p = pool();
        let regs = (*p).ohci_regs;
        let ed = (*ep).hc_ed;
        if (*ed).td_tail.is_null()
            || ed_halted(ed)
            || ed_skipped(ed)
            || (*ep).io_req_list_start.is_null()
        {
            return ep_error_unqueue(ep);
        }
        let cur = (*ep).io_req_list_start;
        let mut data_td: *mut HcTd = core::ptr::null_mut();
        if !(*cur).dest_ptr.is_null() && (*cur).length as i32 > 0 {
            data_td = alloc_td();
            if data_td.is_null() {
                if (*ep).in_td_queue != NOTIN_QUEUE {
                    return 0;
                }
                enqueue_ep_td_queue(ep, GENTD_QUEUE);
                return 0;
            }
        }
        let status_td = alloc_td();
        let tail_td = alloc_td();
        if status_td.is_null() || tail_td.is_null() {
            free_td(data_td);
            free_td(status_td);
            free_td(tail_td);
            if (*ep).in_td_queue != NOTIN_QUEUE {
                return 0;
            }
            enqueue_ep_td_queue(ep, GENTD_QUEUE);
            return 0;
        }
        unlink_io_req(ep, cur);
        let tail = (*ed).td_tail;
        (*tail).hc_area = td_hcarea(USB_RC_NOTACCESSED as u32, 2, 7, TD_SETUP, 0);
        (*tail).cur_buf_ptr = core::ptr::addr_of_mut!((*cur).dev_req) as *mut c_void;
        (*tail).next = if !data_td.is_null() { data_td } else { status_td };
        (*tail).buffer_end =
            (core::ptr::addr_of_mut!((*cur).dev_req) as usize + core::mem::size_of::<UsbDeviceRequest>() - 1)
                as *mut c_void;
        *(*p).hc_td_to_io_req_lut.add(td_index(tail)) = cur;
        let dir_in = (*cur).dev_req.requesttype & USB_ENDPOINT_DIR_MASK == USB_DIR_IN;
        if !data_td.is_null() {
            (*data_td).hc_area = if !dir_in {
                td_hcarea(USB_RC_NOTACCESSED as u32, 3, 7, TD_OUT, 1)
            } else {
                td_hcarea(USB_RC_NOTACCESSED as u32, 3, 7, TD_IN, 1)
            };
            (*data_td).next = status_td;
            (*data_td).cur_buf_ptr = (*cur).dest_ptr;
            (*data_td).buffer_end =
                ((*cur).dest_ptr as usize + (*cur).length as usize - 1) as *mut c_void;
            *(*p).hc_td_to_io_req_lut.add(td_index(data_td)) = cur;
        }
        (*status_td).hc_area = if !dir_in {
            td_hcarea(USB_RC_NOTACCESSED as u32, 3, 0, TD_IN, 0)
        } else {
            td_hcarea(USB_RC_NOTACCESSED as u32, 3, 0, TD_OUT, 0)
        };
        (*status_td).cur_buf_ptr = core::ptr::null_mut();
        (*status_td).next = tail_td;
        (*status_td).buffer_end = core::ptr::null_mut();
        *(*p).hc_td_to_io_req_lut.add(td_index(status_td)) = cur;
        (*ed).td_tail = tail_td;
        (*regs).hc_command_status |= OHCI_COM_CLF;
        finish_setup(ep)
    }
}

#[inline(never)]
fn setup_isochron_transfer(ep: *mut Endpoint) -> i32 {
    unsafe {
        let p = pool();
        let ed = (*ep).hc_ed;
        if (*ed).td_tail.is_null()
            || ed_halted(ed)
            || ed_skipped(ed)
            || (*ep).io_req_list_start.is_null()
        {
            return ep_error_unqueue(ep);
        }
        let cur = (*ep).io_req_list_start;
        let cur_td = (*ed).td_tail as *mut HcIsoTd;
        let new_td = alloc_iso_td();
        if new_td.is_null() {
            if (*ep).in_td_queue != NOTIN_QUEUE {
                return 0;
            }
            enqueue_ep_td_queue(ep, ISOTD_QUEUE);
            return 0;
        }
        unlink_io_req(ep, cur);
        let mut frame_no: u16 = if ((*ed).td_head as usize & !0xF) == (*ed).td_tail as usize {
            (*(*p).hc_hcca).frame_number.wrapping_add(2)
        } else {
            (*ep).isochron_last_frame_num as u16
        };
        frame_no = frame_no.wrapping_add(((*cur).wait_frames & 0xFFFF) as u16);
        let packets = (*cur).req.num_packets;
        (*ep).isochron_last_frame_num =
            (if packets != 0 { packets & 0xFFFF } else { 1 }).wrapping_add(frame_no as u32);
        (*cur_td).buffer_page0 = ((*cur).dest_ptr as usize & !0xFFF) as *mut c_void;
        (*cur_td).buffer_end = core::ptr::null_mut();
        if !(*cur).dest_ptr.is_null() && (*cur).length as i32 > 0 {
            (*cur_td).buffer_end =
                ((*cur).dest_ptr as usize + (*cur).length as usize - 1) as *mut c_void;
        }
        if packets != 0 {
            (*cur_td).hc_area = ((packets - 1) << 24) | frame_no as u32
                | ((USB_RC_NOTACCESSED as u32) << 28);
            let mut psw_tmp = ((*cur).dest_ptr as usize & 0xFFF) as u32
                | ((USB_RC_NOTACCESSED as u32) << 12);
            let mut i = 0u32;
            while i < packets {
                *(*cur_td).psw.as_mut_ptr().add(i as usize) = psw_tmp as u16;
                psw_tmp += (*(*cur).req.packets.as_ptr().add(i as usize)).0 as u32;
                i += 1;
            }
        } else {
            (*cur_td).hc_area = frame_no as u32 | ((USB_RC_NOTACCESSED as u32) << 28);
            *(*cur_td).psw.as_mut_ptr() = (((*cur).dest_ptr as usize & 0xFFF) as u32
                | ((USB_RC_NOTACCESSED as u32) << 12)) as u16;
        }
        (*cur_td).next = new_td;
        *(*p).hc_iso_td_to_io_req_lut.add(iso_td_index(cur_td)) = cur;
        (*ed).td_tail = new_td as *mut HcTd;
        finish_setup(ep)
    }
}

#[inline(never)]
fn setup_bulk_transfer(ep: *mut Endpoint) -> i32 {
    unsafe {
        let p = pool();
        let regs = (*p).ohci_regs;
        let ed = (*ep).hc_ed;
        if (*ed).td_tail.is_null()
            || ed_halted(ed)
            || ed_skipped(ed)
            || (*ep).io_req_list_start.is_null()
        {
            return ep_error_unqueue(ep);
        }
        let cur = (*ep).io_req_list_start;
        let cur_td = (*ed).td_tail;
        let new_td = alloc_td();
        if new_td.is_null() {
            if (*ep).in_td_queue != NOTIN_QUEUE {
                return 0;
            }
            enqueue_ep_td_queue(ep, GENTD_QUEUE);
            return 0;
        }
        unlink_io_req(ep, cur);
        (*cur_td).hc_area = td_hcarea(USB_RC_NOTACCESSED as u32, 0, 0, 3, 1);
        (*cur_td).next = new_td;
        (*cur_td).cur_buf_ptr = (*cur).dest_ptr;
        (*cur_td).buffer_end = core::ptr::null_mut();
        if !(*cur).dest_ptr.is_null() && (*cur).length as i32 > 0 {
            (*cur_td).buffer_end =
                ((*cur).dest_ptr as usize + (*cur).length as usize - 1) as *mut c_void;
        }
        *(*p).hc_td_to_io_req_lut.add(td_index(cur_td)) = cur;
        (*ed).td_tail = new_td;
        if (*ep).endpoint_type == TYPE_BULK {
            (*regs).hc_command_status |= OHCI_COM_BLF;
        }
        finish_setup(ep)
    }
}

#[inline(never)]
fn handle_io_req_list(ep: *mut Endpoint) {
    unsafe {
        match (*ep).endpoint_type {
            TYPE_CONTROL => {
                setup_control_transfer(ep);
            }
            TYPE_ISOCHRON => {
                setup_isochron_transfer(ep);
            }
            _ => {
                setup_bulk_transfer(ep);
            }
        }
    }
}

// --- endpoint.c ---

#[inline(never)]
fn add_to_hc_endpoint_list(typ: u32, ed: *mut HcEd) {
    unsafe {
        let p = pool();
        let head = (*p).hc_ed_buf.add(typ as usize);
        (*ed).next = (*head).next;
        (*head).next = ed;
    }
}

#[inline(never)]
fn remove_hc_ed_from_list(typ: i32, hc_ed: *mut HcEd) {
    unsafe {
        let p = pool();
        let mut prev = (*p).hc_ed_buf.add(typ as usize);
        let mut pos = (*prev).next;
        while !pos.is_null() && pos != hc_ed {
            prev = pos;
            pos = (*pos).next;
        }
        if !pos.is_null() {
            (*prev).next = (*pos).next;
        }
    }
}

#[inline(never)]
fn setup_bandwidth_interrupt_scheduling(
    ep: *mut Endpoint,
    endp_desc: *const UsbEndpointDescriptor,
    is_low_speed: i32,
) -> i32 {
    unsafe {
        let p = pool();
        let max_packet =
            (*endp_desc).w_max_packet_size_lb as i32 + (((*endp_desc).w_max_packet_size_hb as i32) << 8);
        let interval = (*endp_desc).b_interval;
        let (mut endp_type, wait_high, wait_low): (i32, i32, i32) = if interval >= 0x20 {
            (31, 1, 32)
        } else if interval >= 0x10 {
            (15, 2, 16)
        } else if interval >= 8 {
            (7, 4, 8)
        } else if interval >= 4 {
            (3, 8, 4)
        } else if interval >= 2 {
            (1, 16, 2)
        } else {
            (0, 32, 1)
        };
        let vals = (*p).interrupt_bandwidth_scheduling_values.as_mut_ptr();
        let mut scheduling_index: i32 = 0;
        if wait_low >= 2 {
            scheduling_index = -1;
            let mut max_value_sum: i32 = 0;
            let mut i = 0;
            while i < wait_low {
                let mut value_sum: i32 = 0;
                let mut vp = vals.add(i as usize);
                let mut j = 0;
                while j < wait_high {
                    value_sum += *vp as i32;
                    vp = vp.add(wait_low as usize);
                    j += 1;
                }
                if scheduling_index < 0 || value_sum < max_value_sum {
                    scheduling_index = i;
                    max_value_sum = value_sum;
                }
                i += 1;
            }
            endp_type += scheduling_index;
        }
        let mut packet_size_for_scheduling = max_packet + 13;
        if max_packet >= 65 {
            packet_size_for_scheduling = 77;
        }
        (*ep).scheduling_index = scheduling_index as u8;
        (*ep).wait_high = wait_high as u8;
        (*ep).wait_low = wait_low as u8;
        (*ep).packet_size_for_scheduling = packet_size_for_scheduling as u8;
        if is_low_speed != 0 {
            packet_size_for_scheduling *= 8;
        }
        let mut vp = vals.add(scheduling_index as usize);
        let mut i = 0;
        while i < wait_high {
            *vp = (*vp).wrapping_add(packet_size_for_scheduling as u32);
            vp = vp.add(wait_low as usize);
            i += 1;
        }
        endp_type
    }
}

#[inline(never)]
fn remove_endpoint_from_bandwidth_queue(ep: *mut Endpoint, is_low_speed: i32) {
    unsafe {
        let p = pool();
        let mut vp = (*p)
            .interrupt_bandwidth_scheduling_values
            .as_mut_ptr()
            .add((*ep).scheduling_index as usize);
        let mut i = 0u32;
        while i < (*ep).wait_high as u32 {
            let sub = ((*ep).packet_size_for_scheduling as u32) * (if is_low_speed != 0 { 8 } else { 1 });
            *vp = (*vp).wrapping_sub(sub);
            if *vp as i32 > 0 {
                // keep
            } else if (*vp as i32) < 0 {
                *vp = 0;
            }
            vp = vp.add((*ep).wait_low as usize);
            i += 1;
        }
    }
}

#[inline(never)]
fn open_device_endpoint(
    dev: *mut Device,
    endp_desc: *const UsbEndpointDescriptor,
    align_in: u32,
) -> *mut Endpoint {
    unsafe {
        let mut align_flag = align_in;
        let mut td: *mut HcTd = core::ptr::null_mut();
        let mut endp_type: u32 = 0;
        let new_ep = alloc_endpoint_for_device(dev, align_in);
        if new_ep.is_null() {
            return core::ptr::null_mut();
        }
        if !endp_desc.is_null() {
            let mut hc_max = (*endp_desc).w_max_packet_size_lb as i32
                + (((*endp_desc).w_max_packet_size_hb as i32) << 8);
            let xfer = (*endp_desc).bm_attributes & USB_ENDPOINT_XFERTYPE_MASK;
            match xfer {
                USB_ENDPOINT_XFER_CONTROL => {
                    endp_type = TYPE_CONTROL;
                }
                USB_ENDPOINT_XFER_ISOC => {
                    endp_type = TYPE_ISOCHRON;
                    td = alloc_iso_td() as *mut HcTd;
                    if td.is_null() {
                        clean_up_func(dev, new_ep);
                        return core::ptr::null_mut();
                    }
                    align_flag = 1;
                }
                USB_ENDPOINT_XFER_BULK => {
                    endp_type = TYPE_BULK;
                    if (*endp_desc).b_endpoint_address & USB_ENDPOINT_DIR_MASK == USB_DIR_IN {
                        align_flag = 1;
                    }
                }
                USB_ENDPOINT_XFER_INT => {
                    endp_type = setup_bandwidth_interrupt_scheduling(
                        new_ep,
                        endp_desc,
                        (*dev).is_low_speed as i32,
                    ) as u32;
                    if (*endp_desc).b_endpoint_address & USB_ENDPOINT_DIR_MASK == USB_DIR_IN {
                        align_flag = 1;
                    }
                }
                _ => {}
            }
            if align_flag == 0 && hc_max > 62 {
                hc_max = 62;
            }
            let mut flags: u32 = ((hc_max << 16) & 0x7FF_0000) as u32;
            if endp_type == TYPE_ISOCHRON {
                flags |= HCED_ISOC;
            }
            if (*dev).is_low_speed != 0 {
                flags |= HCED_SPEED;
            }
            flags |= ((*endp_desc).b_endpoint_address as u32 & 0x1F) << 7;
            if (*endp_desc).b_endpoint_address & USB_ENDPOINT_DIR_MASK == USB_DIR_IN {
                flags |= HCED_DIR_IN;
            } else {
                flags |= HCED_DIR_OUT;
            }
            (*(*new_ep).hc_ed).hc_area.as_u32 = flags | ((*dev).function_address as u32 & 0x7F);
        } else {
            (*(*new_ep).hc_ed).hc_area.as_u32 = 0x80000;
            if (*dev).is_low_speed != 0 {
                (*(*new_ep).hc_ed).hc_area.as_u32 |= HCED_SPEED;
            }
            endp_type = TYPE_CONTROL;
        }
        (*new_ep).endpoint_type = endp_type;
        if td.is_null() {
            td = alloc_td();
            if td.is_null() {
                clean_up_func(dev, new_ep);
                return core::ptr::null_mut();
            }
        }
        (*(*new_ep).hc_ed).td_head = td;
        (*(*new_ep).hc_ed).td_tail = td;
        add_to_hc_endpoint_list(endp_type & 0xFF, (*new_ep).hc_ed);
        new_ep
    }
}

#[inline(never)]
fn kill_endpoint_inner(ep: *mut Endpoint) {
    unsafe {
        let p = pool();
        let gd = g();
        let hc_ed = (*ep).hc_ed;
        if (*ep).endpoint_type == TYPE_ISOCHRON {
            let mut i = 0;
            while i < (*gd).config.max_iso_transf_desc {
                let lut = (*p).hc_iso_td_to_io_req_lut.add(i as usize);
                let req = *lut;
                if !req.is_null() && (*req).endpoint == ep {
                    free_io_request(req);
                    *lut = core::ptr::null_mut();
                    free_iso_td((*p).hc_iso_td_buf.add(i as usize));
                }
                i += 1;
            }
            free_iso_td((*hc_ed).td_tail as *mut HcIsoTd);
            (*hc_ed).td_tail = core::ptr::null_mut();
        } else {
            let mut i = 0;
            while i < (*gd).config.max_transf_desc {
                let lut = (*p).hc_td_to_io_req_lut.add(i as usize);
                let req = *lut;
                if !req.is_null() && (*req).endpoint == ep {
                    free_io_request(req);
                    *lut = core::ptr::null_mut();
                    free_td((*p).hc_td_buf.add(i as usize));
                }
                i += 1;
            }
            free_td((*hc_ed).td_tail);
            (*hc_ed).td_tail = core::ptr::null_mut();
        }
        (*hc_ed).td_head = core::ptr::null_mut();
        while !(*ep).io_req_list_start.is_null() {
            let req = (*ep).io_req_list_start;
            unlink_io_req(ep, req);
            free_io_request(req);
        }
        // Upstream dereferences ep->m_correspDevice (already NULLed by
        // removeEndpointFromDevice); guard against the null device.
        let low = if (*ep).device.is_null() {
            0
        } else {
            (*(*ep).device).is_low_speed as i32
        };
        remove_endpoint_from_bandwidth_queue(ep, low);
        if (*ep).in_td_queue != NOTIN_QUEUE {
            unlink_ep_from_td_queue(ep);
        }
        (*ep).prev = (*p).free_ep_list_end;
        if !(*p).free_ep_list_end.is_null() {
            (*(*p).free_ep_list_end).next = ep;
        } else {
            (*p).free_ep_list_start = ep;
        }
        (*ep).next = core::ptr::null_mut();
        (*p).free_ep_list_end = ep;
    }
}

#[inline(never)]
extern "C" fn kill_endpoint(arg: *mut c_void) {
    kill_endpoint_inner(arg as *mut Endpoint);
}

#[inline(never)]
fn remove_endpoint_from_device(dev: *mut Device, ep: *mut Endpoint) -> i32 {
    unsafe {
        let p = pool();
        (*(*ep).hc_ed).hc_area.stru.hc_area |= HCED_SKIP as u16;
        remove_hc_ed_from_list((*ep).endpoint_type as i32, (*ep).hc_ed);
        if !(*ep).next.is_null() {
            (*(*ep).next).prev = (*ep).prev;
        } else {
            (*dev).endpoint_list_end = (*ep).prev;
        }
        if !(*ep).prev.is_null() {
            (*(*ep).prev).next = (*ep).next;
        } else {
            (*dev).endpoint_list_start = (*ep).next;
        }
        (*ep).device = core::ptr::null_mut();
        add_timer_callback(
            core::ptr::addr_of_mut!((*ep).timer),
            kill_endpoint,
            ep as *mut c_void,
            200,
        );
        let _ = p;
    }
    0
}

// --- hub_resets.c ---

/// `C_PORT_FLAGS` (hub_resets.c).
const C_PORT_FLAGS: u32 = (1 << C_PORT_CONNECTION)
    | (1 << C_PORT_ENABLE)
    | (1 << C_PORT_SUSPEND)
    | (1 << C_PORT_OVER_CURRENT)
    | (1 << C_PORT_RESET);

#[inline(never)]
fn usbd_reboot_inner() {
    unsafe {
        let p = pool();
        if p.is_null() || (*p).ohci_regs.is_null() {
            return;
        }
        let regs = (*p).ohci_regs;
        *(*regs).hc_rh_port_status.as_mut_ptr() = 1 << PORT_RESET;
        *(*regs).hc_rh_port_status.as_mut_ptr().add(1) = 1 << PORT_RESET;
    }
}

#[inline(never)]
fn hub_reset_device(dev_ptr: *mut Device) {
    unsafe {
        let p = pool();
        if (*p).delay_resets != 0 {
            (*dev_ptr).device_status = DEVICE_RESETDELAYED;
        } else {
            (*p).delay_resets = 1;
            (*dev_ptr).device_status = DEVICE_RESETPENDING;
            (*dev_ptr).reset_flag = 1;
            if (*dev_ptr).parent == (*p).device_tree_root {
                let idx = ((*dev_ptr).attached_to_port_no - 1) as usize;
                *(*(*p).ohci_regs).hc_rh_port_status.as_mut_ptr().add(idx) = 1 << PORT_RESET;
            } else {
                hub_reset_device_port(dev_ptr);
            }
        }
    }
}

#[inline(never)]
extern "C" fn hub_reset_device_timer(arg: *mut c_void) {
    hub_reset_device(arg as *mut Device);
}

#[inline(never)]
fn check_delayed_resets_tree(tree: *mut Device) -> i32 {
    unsafe {
        let mut dev = (*tree).child_list_start;
        while !dev.is_null() {
            let next = (*dev).next;
            if (*dev).device_status == DEVICE_RESETDELAYED {
                hub_reset_device(dev);
                return 1;
            }
            if !(*dev).child_list_start.is_null()
                && ((*dev).device_status as i32 - 7) as u8 & 1 == 1
                || !(*dev).child_list_start.is_null()
                    && ((*dev).device_status as i32 - 7) as u8 == 0
            {
                // (status - 7) in 0..2, i.e. FETCHINGDESCRIPTOR/READY
                if (*dev).device_status == DEVICE_FETCHINGDESCRIPTOR
                    || (*dev).device_status == DEVICE_READY
                {
                    if check_delayed_resets_tree(dev) != 0 {
                        return 1;
                    }
                }
            }
            dev = next;
        }
    }
    0
}

#[inline(never)]
fn check_delayed_resets(dev: *mut Device) -> i32 {
    unsafe {
        let p = pool();
        (*p).delay_resets = 0;
        (*dev).reset_flag = 0;
        check_delayed_resets_tree((*p).device_tree_root);
    }
    0
}

#[inline(never)]
fn handle_rhsc() {
    unsafe {
        let p = pool();
        let regs = (*p).ohci_regs;
        let mut port_num: u32 = 0;
        let mut port = (*(*p).device_tree_root).child_list_start;
        while !port.is_null() {
            let next = (*port).next;
            let status = *(*regs).hc_rh_port_status.as_ptr().add(port_num as usize);
            *(*regs).hc_rh_port_status.as_mut_ptr().add(port_num as usize) = C_PORT_FLAGS;
            if status & (1 << PORT_CONNECTION) != 0 {
                if (*port).device_status >= DEVICE_CONNECTED
                    && status & (1 << C_PORT_CONNECTION) != 0
                {
                    flush_port(port);
                }
                if (*port).device_status == DEVICE_NOTCONNECTED {
                    (*port).device_status = DEVICE_CONNECTED;
                    add_timer_callback(
                        core::ptr::addr_of_mut!((*port).timer),
                        hub_reset_device_timer,
                        port as *mut c_void,
                        501,
                    );
                } else if (*port).device_status == DEVICE_RESETPENDING
                    && status & (1 << PORT_RESET) == 0
                {
                    (*port).device_status = DEVICE_RESETCOMPLETE;
                    (*port).is_low_speed = if status & (1 << PORT_LOW_SPEED) != 0 {
                        1
                    } else {
                        0
                    };
                    if !open_device_endpoint(port, core::ptr::null(), 0).is_null() {
                        hub_timed_set_func_address(port);
                    }
                }
            } else {
                flush_port(port);
            }
            port_num += 1;
            port = next;
        }
    }
}

// --- device_driver.c ---

#[inline(never)]
fn call_usb_driver_func(
    func: Option<extern "C" fn(i32) -> i32>,
    dev_id: i32,
    _gp_seg: *mut c_void,
) -> i32 {
    match func {
        None => 0,
        Some(f) => {
            usbd_unlock();
            let res = f(dev_id);
            usbd_lock();
            res
        }
    }
}

#[inline(never)]
fn probe_device_tree(tree: *mut Device, drv: *mut LddOps) {
    unsafe {
        let mut cur = (*tree).child_list_start;
        while !cur.is_null() {
            let next = (*cur).next;
            if (*cur).device_status == DEVICE_READY {
                if !(*cur).dev_driver.is_null() {
                    if !(*cur).child_list_start.is_null() {
                        probe_device_tree(cur, drv);
                    }
                } else {
                    (*cur).priv_data_field = core::ptr::null_mut();
                    if call_usb_driver_func((*drv).probe, (*cur).id as i32, (*drv).gp) != 0 {
                        (*cur).dev_driver = drv;
                        call_usb_driver_func((*drv).connect, (*cur).id as i32, (*drv).gp);
                    }
                }
            }
            cur = next;
        }
    }
}

#[inline(never)]
fn do_register_driver(drv: *mut LddOps, gp_seg: *mut c_void) -> i32 {
    unsafe {
        let gd = g();
        if !(*drv).next.is_null()
            || !(*drv).prev.is_null()
            || (*drv).name.is_null()
            || (*drv).reserved1 != 0
            || (*drv).reserved2 != 0
        {
            return USB_RC_BADDRIVER;
        }
        if (*gd).drv_list_start == drv {
            return USB_RC_BUSY;
        }
        (*drv).gp = gp_seg;
        (*drv).prev = (*gd).drv_list_end;
        if !(*gd).drv_list_end.is_null() {
            (*(*gd).drv_list_end).next = drv;
        } else {
            (*gd).drv_list_start = drv;
        }
        (*drv).next = core::ptr::null_mut();
        (*gd).drv_list_end = drv;
        if (*drv).probe.is_some() {
            probe_device_tree((*pool()).device_tree_root, drv);
        }
    }
    USB_RC_OK
}

#[inline(never)]
fn do_register_auto_loader(drv: *mut LddOps, gp_seg: *mut c_void) -> i32 {
    unsafe {
        let gd = g();
        if !(*drv).next.is_null()
            || !(*drv).prev.is_null()
            || (*drv).name.is_null()
            || (*drv).reserved1 != 0
            || (*drv).reserved2 != 0
        {
            return USB_RC_BADDRIVER;
        }
        if !(*gd).drv_auto_loader.is_null() {
            return USB_RC_BUSY;
        }
        (*drv).gp = gp_seg;
        (*gd).drv_auto_loader = drv;
        if (*drv).probe.is_some() {
            probe_device_tree((*pool()).device_tree_root, drv);
        }
    }
    USB_RC_OK
}

#[inline(never)]
fn disconnect_driver(tree: *mut Device, drv: *mut LddOps) {
    unsafe {
        if (*tree).dev_driver == drv {
            if !(*tree).endpoint_list_start.is_null() {
                let mut ep = (*(*tree).endpoint_list_start).next;
                while !ep.is_null() {
                    let next_ep = (*ep).next;
                    remove_endpoint_from_device(tree, ep);
                    ep = next_ep;
                }
            }
            (*tree).dev_driver = core::ptr::null_mut();
            (*tree).priv_data_field = core::ptr::null_mut();
        }
        let mut child = (*tree).child_list_start;
        while !child.is_null() {
            let next = (*child).next;
            disconnect_driver(child, drv);
            child = next;
        }
    }
}

#[inline(never)]
fn do_unregister_driver(drv: *mut LddOps) -> i32 {
    unsafe {
        let gd = g();
        let mut pos = (*gd).drv_list_start;
        while !pos.is_null() && pos != drv {
            pos = (*pos).next;
        }
        if pos.is_null() {
            return USB_RC_BADDRIVER;
        }
        if !(*drv).next.is_null() {
            (*(*drv).next).prev = (*drv).prev;
        } else {
            (*gd).drv_list_end = (*drv).prev;
        }
        if !(*drv).prev.is_null() {
            (*(*drv).prev).next = (*drv).next;
        } else {
            (*gd).drv_list_start = (*drv).next;
        }
        disconnect_driver((*pool()).device_tree_root, drv);
    }
    USB_RC_OK
}

#[inline(never)]
fn do_unregister_auto_loader() -> i32 {
    unsafe {
        (*g()).drv_auto_loader = core::ptr::null_mut();
    }
    USB_RC_OK
}

// --- report_descriptor_init.c ---

#[inline(never)]
fn rd_u8(base: *const u8, off: usize) -> u8 {
    unsafe { *base.add(off) }
}

#[inline(never)]
fn handle_static_device_descriptor(
    dev: *mut Device,
    start: *mut u8,
    end: *mut u8,
) -> i32 {
    unsafe {
        (*dev).report_start = core::ptr::null_mut();
        (*dev).report_end = core::ptr::null_mut();
        let mut cfg_num: u32 = 0;
        let mut if_num: u32 = 0;
        let end_addr = end as usize;
        let mut cur = start;
        while (cur as usize) < end_addr {
            let b_length = rd_u8(cur, 0) as u32;
            if b_length < 2 {
                break;
            }
            if end_addr - (cur as usize) < b_length as usize {
                break;
            }
            match rd_u8(cur, 1) {
                2 => {
                    if (b_length as i32) >= 9 {
                        cfg_num = rd_u8(cur, 5) as u32;
                    }
                }
                4 => {
                    if (b_length as i32) >= 9 {
                        if_num = rd_u8(cur, 2) as u32;
                    }
                }
                0x21 => {
                    let num_desc = rd_u8(cur, 5) as usize;
                    let mut i = 0usize;
                    while i < num_desc {
                        let item = cur.add(6 + i * 3);
                        if rd_u8(item, 0) == 0x22 {
                            let w_len = rd_u8(item, 1) as u32 | ((rd_u8(item, 2) as u32) << 8);
                            let mut state: i32 = 0;
                            CpuSuspendIntr(&mut state);
                            let hid = AllocSysMemory(
                                1,
                                (w_len + core::mem::size_of::<ReportDescriptor>() as u32) as i32,
                                core::ptr::null_mut(),
                            ) as *mut ReportDescriptor;
                            CpuResumeIntr(state);
                            if !hid.is_null() {
                                (*hid).if_num = if_num;
                                (*hid).length = w_len;
                                (*hid).cfg_num = cfg_num;
                                (*hid).prev = (*dev).report_end;
                                if !(*dev).report_end.is_null() {
                                    (*(*dev).report_end).next = hid;
                                } else {
                                    (*dev).report_start = hid;
                                }
                                (*hid).next = core::ptr::null_mut();
                                (*dev).report_end = hid;
                            }
                        }
                        i += 1;
                    }
                }
                _ => {}
            }
            cur = cur.add(b_length as usize);
        }
    }
    0
}

// --- device.c ---

#[inline(never)]
fn do_get_device_static_descriptor(
    dev_id: i32,
    data: *mut c_void,
    typ: u8,
) -> *mut c_void {
    unsafe {
        let dev = fetch_device_by_id(dev_id);
        if dev.is_null() {
            return core::ptr::null_mut();
        }
        let mut desc_buf: *mut u8 = if !data.is_null() {
            let base = data as *mut u8;
            base.add(*base as usize)
        } else {
            (*dev).static_desc_ptr
        };
        let end_ptr = (*dev).static_desc_end_ptr;
        while rd_u8(desc_buf, 0) >= 2 && (desc_buf as usize) < end_ptr as usize {
            if typ == 0 || rd_u8(desc_buf, 1) == typ {
                return desc_buf as *mut c_void;
            }
            desc_buf = desc_buf.add(rd_u8(desc_buf, 0) as usize);
        }
        core::ptr::null_mut()
    }
}

#[inline(never)]
fn do_get_device_location(dev_in: *mut Device, path: *mut u8) -> i32 {
    unsafe {
        let root = (*pool()).device_tree_root;
        let mut tmp_path = [0u8; 16];
        let tmp = tmp_path.as_mut_ptr();
        let mut dev = dev_in;
        let mut count: i32 = 0;
        while count < 6 && dev != root {
            *tmp.add(count as usize) = (*dev).attached_to_port_no as u8;
            count += 1;
            dev = (*dev).parent;
        }
        if dev != root {
            return USB_RC_BADHUBDEPTH;
        }
        if count >= 6 {
            return USB_RC_BADHUBDEPTH;
        }
        let mut cp = 0i32;
        while cp < 7 {
            *path.add(cp as usize) = if cp < count {
                *tmp.add((count - (cp + 1)) as usize)
            } else {
                0
            };
            cp += 1;
        }
    }
    USB_RC_OK
}

#[inline(never)]
fn do_open_endpoint(
    dev: *mut Device,
    endp_desc: *const UsbEndpointDescriptor,
    align_flag: u32,
) -> *mut Endpoint {
    unsafe {
        if (*dev).parent.is_null() {
            return core::ptr::null_mut();
        }
        if endp_desc.is_null() {
            return (*dev).endpoint_list_start;
        }
        open_device_endpoint(dev, endp_desc, align_flag)
    }
}

#[inline(never)]
fn do_close_endpoint(ep: *mut Endpoint) -> i32 {
    unsafe {
        if (*(*ep).device).endpoint_list_start == ep {
            return 0;
        }
        remove_endpoint_from_device((*ep).device, ep)
    }
}

#[inline(never)]
fn attach_io_req_to_endpoint(
    ep: *mut Endpoint,
    req: *mut IoRequest,
    dest_data: *mut c_void,
    length: u16,
    callback: Option<InternCallback>,
) -> i32 {
    unsafe {
        if (*ep).device.is_null() {
            return USB_RC_BUSY;
        }
        if (*req).busy_flag != 0 {
            return USB_RC_BUSY;
        }
        (*req).busy_flag = 1;
        (*req).endpoint = ep;
        (*req).dest_ptr = dest_data;
        (*req).length = length as u32;
        (*req).result_code = USB_RC_OK as u32;
        (*req).callback_proc = callback;
        (*req).prev = (*ep).io_req_list_end;
        if !(*ep).io_req_list_end.is_null() {
            (*(*ep).io_req_list_end).next = req;
        } else {
            (*ep).io_req_list_start = req;
        }
        (*req).next = core::ptr::null_mut();
        (*ep).io_req_list_end = req;
        handle_io_req_list(ep);
    }
    USB_RC_OK
}

#[inline(never)]
fn do_control_transfer(
    ep: *mut Endpoint,
    req: *mut IoRequest,
    request_type: u8,
    request: u8,
    value: u16,
    index: u16,
    length: u16,
    dest_data: *mut c_void,
    callback: Option<InternCallback>,
) -> i32 {
    unsafe {
        if (*req).busy_flag != 0 {
            return USB_RC_BUSY;
        }
        (*req).dev_req.requesttype = request_type;
        (*req).dev_req.request = request;
        (*req).dev_req.value = value;
        (*req).dev_req.index = index;
        (*req).dev_req.length = length;
        attach_io_req_to_endpoint(ep, req, dest_data, length, callback)
    }
}

#[inline(never)]
fn connect_new_device(dev: *mut Device) {
    unsafe {
        let gd = g();
        (*dev).device_status = DEVICE_READY;
        let mut drv = (*gd).drv_list_start;
        while !drv.is_null() {
            (*dev).priv_data_field = core::ptr::null_mut();
            if call_usb_driver_func((*drv).probe, (*dev).id as i32, (*drv).gp) != 0 {
                (*dev).dev_driver = drv;
                call_usb_driver_func((*drv).connect, (*dev).id as i32, (*drv).gp);
                return;
            }
            drv = (*drv).next;
        }
        let drv = (*gd).drv_auto_loader;
        if !drv.is_null() {
            (*dev).priv_data_field = core::ptr::null_mut();
            if call_usb_driver_func((*drv).probe, (*dev).id as i32, (*drv).gp) != 0 {
                (*dev).dev_driver = drv;
                call_usb_driver_func((*drv).connect, (*dev).id as i32, (*drv).gp);
                return;
            }
        }
    }
}

#[inline(never)]
extern "C" fn fetch_next_report_descriptor_cb(req: *mut IoRequest) {
    unsafe {
        let dev = (*(*req).endpoint).device;
        (*dev).report_cur_for_fetch = (*(*dev).report_cur_for_fetch).next;
        if !(*dev).report_cur_for_fetch.is_null() {
            fetch_next_report_descriptor(req);
        } else {
            connect_new_device(dev);
        }
    }
}

#[inline(never)]
fn fetch_next_report_descriptor(req: *mut IoRequest) {
    unsafe {
        let dev = (*(*req).endpoint).device;
        let cur = (*dev).report_cur_for_fetch;
        let data_ptr =
            (cur as *mut u8).add(core::mem::size_of::<ReportDescriptor>()) as *mut c_void;
        do_control_transfer(
            (*req).endpoint,
            core::ptr::addr_of_mut!((*dev).io_request),
            USB_DIR_IN | USB_RECIP_INTERFACE,
            USB_REQ_GET_DESCRIPTOR,
            0x2200,
            (*cur).if_num as u16,
            (*cur).length as u16,
            data_ptr,
            Some(fetch_next_report_descriptor_cb),
        );
    }
}

#[inline(never)]
fn kill_device(dev: *mut Device, ep: *mut Endpoint) {
    remove_endpoint_from_device(dev, ep);
    check_delayed_resets(dev);
    hub_reset_device(dev);
}

#[inline(never)]
fn rd_u16le(base: *const u8, off: usize) -> u16 {
    unsafe { rd_u8(base, off) as u16 | ((rd_u8(base, off + 1) as u16) << 8) }
}

#[inline(never)]
extern "C" fn fetch_config_descriptors(req: *mut IoRequest) {
    unsafe {
        let gd = g();
        let dev = (*(*req).endpoint).device;
        let static_ptr = (*dev).static_desc_ptr;
        if (*dev).fetch_descriptor_counter as i32 > 0 && (*req).result_code != USB_RC_OK as u32 {
            kill_device(dev, (*req).endpoint);
            return;
        }
        let counter = (*dev).fetch_descriptor_counter;
        (*dev).fetch_descriptor_counter = counter.wrapping_add(1);
        let fetch_desc_2 = counter & 1;
        let cur_desc_num = (counter >> 1) as i32;
        let dest_data = (*dev).static_desc_end_ptr;
        if cur_desc_num > 0 && fetch_desc_2 == 0 {
            let total = rd_u16le(dest_data, 2) as usize;
            (*dev).static_desc_end_ptr = dest_data.add(total);
        }
        let read_len: i32 = if fetch_desc_2 != 0 {
            rd_u16le(dest_data, 2) as i32
        } else {
            4
        };
        if ((*dev).static_desc_ptr as usize) + ((*gd).config.max_static_desc_size as usize)
            < (dest_data as usize + read_len as usize)
        {
            return;
        }
        if cur_desc_num < rd_u8(static_ptr, 17) as i32 {
            do_control_transfer(
                (*req).endpoint,
                core::ptr::addr_of_mut!((*dev).io_request),
                USB_DIR_IN | USB_RECIP_DEVICE,
                USB_REQ_GET_DESCRIPTOR,
                (cur_desc_num as u16) | ((USB_DT_CONFIG as u16) << 8),
                0,
                read_len as u16,
                dest_data as *mut c_void,
                Some(fetch_config_descriptors),
            );
            return;
        }
        (*dev).report_start = core::ptr::null_mut();
        if (*gd).config.cur_desc_num != 0 {
            handle_static_device_descriptor(
                dev,
                (*dev).static_desc_ptr,
                (*dev).static_desc_end_ptr,
            );
            if !(*dev).report_start.is_null() {
                (*dev).report_cur_for_fetch = (*dev).report_start;
                fetch_next_report_descriptor(req);
                return;
            }
        }
        connect_new_device(dev);
    }
}

#[inline(never)]
extern "C" fn request_device_descriptor_cb(req: *mut IoRequest) {
    unsafe {
        let dev = (*(*req).endpoint).device;
        if (*req).result_code != USB_RC_OK as u32 {
            kill_device(dev, (*req).endpoint);
            return;
        }
        if (*req).transferred_bytes >= core::mem::size_of::<UsbDeviceDescriptor>() as u32 {
            (*dev).fetch_descriptor_counter = 0;
            (*dev).static_desc_end_ptr = (*dev).static_desc_ptr
                .add(core::mem::size_of::<UsbDeviceDescriptor>());
            fetch_config_descriptors(req);
            return;
        }
        let max_pkt0 = rd_u8((*dev).static_desc_ptr, 7) as u16;
        let hc_ed = (*(*req).endpoint).hc_ed;
        (*hc_ed).hc_area.stru.max_packet_size =
            ((*hc_ed).hc_area.stru.max_packet_size & 0xF800) | max_pkt0;
        (*req).length = core::mem::size_of::<UsbDeviceDescriptor>() as u32;
        request_device_descriptor(req);
    }
}

#[inline(never)]
fn request_device_descriptor(req: *mut IoRequest) {
    unsafe {
        let dev = (*(*req).endpoint).device;
        (*dev).static_desc_end_ptr = (*dev).static_desc_ptr;
        do_control_transfer(
            (*req).endpoint,
            core::ptr::addr_of_mut!((*dev).io_request),
            USB_DIR_IN | USB_RECIP_DEVICE,
            USB_REQ_GET_DESCRIPTOR,
            (USB_DT_DEVICE as u16) << 8,
            0,
            (*req).length as u16,
            (*dev).static_desc_ptr as *mut c_void,
            Some(request_device_descriptor_cb),
        );
    }
}

#[inline(never)]
extern "C" fn hub_peek_device_descriptor(userdata: *mut c_void) {
    unsafe {
        let req = userdata as *mut IoRequest;
        (*req).length = 8;
        request_device_descriptor(req);
        check_delayed_resets((*(*req).endpoint).device);
    }
}

#[inline(never)]
extern "C" fn hub_set_func_address_cb(req: *mut IoRequest) {
    unsafe {
        let dev = (*(*req).endpoint).device;
        let (cb_func, cb_arg, cb_delay): (TimerCallback, *mut c_void, i32) =
            if (*req).result_code == USB_RC_NORESPONSE as u32 {
                (*dev).function_delay <<= 1;
                if (*dev).function_delay > 0x500 {
                    kill_device(dev, (*req).endpoint);
                    return;
                }
                (
                    hub_set_func_address,
                    (*req).endpoint as *mut c_void,
                    ((*dev).function_delay | 1) as i32,
                )
            } else {
                (*(*(*req).endpoint).hc_ed).hc_area.stru.hc_area |=
                    ((*dev).function_address & 0x7F) as u16;
                (*dev).device_status = DEVICE_FETCHINGDESCRIPTOR;
                (hub_peek_device_descriptor, req as *mut c_void, 5)
            };
        add_timer_callback(
            core::ptr::addr_of_mut!((*dev).timer),
            cb_func,
            cb_arg,
            cb_delay,
        );
    }
}

#[inline(never)]
extern "C" fn hub_set_func_address(userdata: *mut c_void) {
    unsafe {
        let ep = userdata as *mut Endpoint;
        let dev = (*ep).device;
        do_control_transfer(
            ep,
            core::ptr::addr_of_mut!((*dev).io_request),
            USB_DIR_OUT | USB_RECIP_DEVICE,
            USB_REQ_SET_ADDRESS,
            (*dev).function_address as u16,
            0,
            0,
            core::ptr::null_mut(),
            Some(hub_set_func_address_cb),
        );
    }
}

#[inline(never)]
fn hub_timed_set_func_address(dev: *mut Device) -> i32 {
    unsafe {
        (*dev).function_delay = 20;
        add_timer_callback(
            core::ptr::addr_of_mut!((*dev).timer),
            hub_set_func_address,
            (*dev).endpoint_list_start as *mut c_void,
            21,
        );
    }
    0
}

#[inline(never)]
fn flush_port(dev: *mut Device) {
    unsafe {
        if (*dev).device_status != DEVICE_NOTCONNECTED {
            (*dev).device_status = DEVICE_NOTCONNECTED;
            if !(*dev).dev_driver.is_null() {
                let drv = (*dev).dev_driver;
                call_usb_driver_func((*drv).disconnect, (*dev).id as i32, (*drv).gp);
            }
            (*dev).dev_driver = core::ptr::null_mut();
            if (*dev).timer.is_active != 0 {
                cancel_timer_callback(core::ptr::addr_of_mut!((*dev).timer));
            }
            while !(*dev).endpoint_list_start.is_null() {
                remove_endpoint_from_device(dev, (*dev).endpoint_list_start);
            }
            while !(*dev).report_start.is_null() {
                let desc = (*dev).report_start;
                if !(*desc).next.is_null() {
                    (*(*desc).next).prev = (*desc).prev;
                } else {
                    (*dev).report_end = (*desc).prev;
                }
                if !(*desc).prev.is_null() {
                    (*(*desc).prev).next = (*desc).next;
                } else {
                    (*dev).report_start = (*desc).next;
                }
                free_wrap(desc as *mut c_void);
            }
            while !(*dev).child_list_start.is_null() {
                let child = (*dev).child_list_start;
                if !(*child).next.is_null() {
                    (*(*child).next).prev = (*child).prev;
                } else {
                    (*dev).child_list_end = (*child).prev;
                }
                if !(*child).prev.is_null() {
                    (*(*child).prev).next = (*child).next;
                } else {
                    (*dev).child_list_start = (*child).next;
                }
                flush_port(child);
                free_device(child);
            }
            (*dev).io_request.busy_flag = 0;
        }
        if (*dev).reset_flag != 0 {
            check_delayed_resets(dev);
        }
    }
}

#[inline(never)]
fn usbd_init_inner() -> i32 {
    if init_hcd_structs() < 0 {
        return -1;
    }
    if init_hub_driver() < 0 {
        return -1;
    }
    0
}

// --- hub.c ---

static mut HUB_BUFFER_LIST: *mut UsbHubDev = core::ptr::null_mut();
static mut HUB_BUFFER_LIST_MEMORY: *mut c_void = core::ptr::null_mut();
static mut HUB_ALLOCATED_COUNT: i32 = 0;

static mut USB_HUB_DRIVER: LddOps = LddOps {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    name: b"hub\0".as_ptr(),
    probe: Some(hub_drv_probe),
    connect: Some(hub_drv_connect),
    disconnect: Some(hub_drv_disconnect),
    reserved1: 0,
    reserved2: 0,
    reserved3: 0,
    reserved4: 0,
    reserved5: 0,
    gp: core::ptr::null_mut(),
};

#[inline(never)]
fn hub_ptr() -> *mut *mut UsbHubDev {
    core::hint::black_box(core::ptr::addr_of_mut!(HUB_BUFFER_LIST))
}

#[inline(never)]
fn hub_alloc_count_take() -> u32 {
    unsafe {
        let p = core::hint::black_box(core::ptr::addr_of_mut!(HUB_ALLOCATED_COUNT));
        let v = *p;
        *p += 1;
        v as u32
    }
}

#[inline(never)]
fn alloc_hub_buffer() -> *mut UsbHubDev {
    unsafe {
        let listp = hub_ptr();
        let mut res = *listp;
        if res.is_null() {
            return core::ptr::null_mut();
        }
        *listp = (*res).next;
        (*res).desc.b_descriptor_type = 0;
        (*res).status_io_req.busy_flag = 0;
        (*res).control_io_req.busy_flag = 0;
        (*res).cur_allocated_count = hub_alloc_count_take();
        res = res;
        res
    }
}

#[inline(never)]
fn free_hub_buffer(hub: *mut UsbHubDev) {
    unsafe {
        if hub.is_null() {
            return;
        }
        let listp = hub_ptr();
        (*hub).next = *listp;
        *listp = hub;
    }
}

#[inline(never)]
fn fetch_port_elem_by_number(hub_device: *mut Device, port_in: i32) -> *mut Device {
    unsafe {
        let mut port = port_in;
        let mut res = (*hub_device).child_list_start;
        while !res.is_null() && port > 0 {
            port -= 1;
            res = (*res).next;
        }
        res
    }
}

#[inline(never)]
fn get_hub_status_change(hub: *mut UsbHubDev) {
    unsafe {
        if (*hub).status_io_req.busy_flag != 0 {
            return;
        }
        attach_io_req_to_endpoint(
            (*hub).status_change_ep,
            core::ptr::addr_of_mut!((*hub).status_io_req),
            (*hub).status_change_info.as_mut_ptr() as *mut c_void,
            (((*hub).num_child_devices + 7) >> 3) as u16,
            Some(hub_status_change_callback),
        );
    }
}

#[inline(never)]
fn hub_control_transfer(
    hub_dev: *mut UsbHubDev,
    request_type: u8,
    request: u8,
    value: u16,
    index: u16,
    length: u16,
    dest_data: *mut c_void,
    callback: Option<InternCallback>,
) {
    unsafe {
        if (*hub_dev).control_io_req.busy_flag != 0 {
            return;
        }
        do_control_transfer(
            (*hub_dev).control_ep,
            core::ptr::addr_of_mut!((*hub_dev).control_io_req),
            request_type,
            request,
            value,
            index,
            length,
            dest_data,
            callback,
        );
    }
}

#[inline(never)]
extern "C" fn hub_get_port_status_callback(req: *mut IoRequest) {
    unsafe {
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        let mut feature: i32 = -1;
        if (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        if (*hub).port_status_change & (1 << C_PORT_CONNECTION) != 0 {
            let port = fetch_port_elem_by_number(
                (*(*hub).control_ep).device,
                (*hub).port_counter as i32,
            );
            if port.is_null() {
                hub_status_change_callback(core::ptr::addr_of_mut!((*hub).status_io_req));
                return;
            }
            if (*port).device_status >= DEVICE_CONNECTED {
                flush_port(port);
            }
            feature = C_PORT_CONNECTION as i32;
        } else if (*hub).port_status_change & (1 << C_PORT_ENABLE) != 0 {
            feature = C_PORT_ENABLE as i32;
        } else if (*hub).port_status_change & (1 << C_PORT_SUSPEND) != 0 {
            feature = C_PORT_SUSPEND as i32;
        } else if (*hub).port_status_change & (1 << C_PORT_OVER_CURRENT) != 0 {
            feature = C_PORT_OVER_CURRENT as i32;
        } else if (*hub).port_status_change & (1 << C_PORT_RESET) != 0 {
            feature = C_PORT_RESET as i32;
        }
        if feature >= 0 {
            (*hub).port_status_change &= !(1u32 << feature);
            hub_control_transfer(
                hub,
                USB_DIR_OUT | USB_RT_PORT,
                USB_REQ_CLEAR_FEATURE,
                feature as u16,
                (*hub).port_counter as u16,
                0,
                core::ptr::null_mut(),
                Some(hub_get_port_status_callback),
            );
            return;
        }
        let port = fetch_port_elem_by_number(
            (*(*hub).control_ep).device,
            (*hub).port_counter as i32,
        );
        if !port.is_null() {
            if (*hub).port_status_change & (1 << PORT_CONNECTION) != 0 {
                if (*port).device_status == DEVICE_NOTCONNECTED {
                    (*port).device_status = DEVICE_CONNECTED;
                    add_timer_callback(
                        core::ptr::addr_of_mut!((*port).timer),
                        hub_reset_device_timer,
                        port as *mut c_void,
                        501,
                    );
                    return;
                }
                if (*port).device_status == DEVICE_RESETPENDING
                    && (*hub).port_status_change & (1 << PORT_ENABLE) != 0
                {
                    (*port).device_status = DEVICE_RESETCOMPLETE;
                    (*port).is_low_speed = if (*hub).port_status_change & (1 << PORT_LOW_SPEED) != 0 {
                        1
                    } else {
                        0
                    };
                    if !open_device_endpoint(port, core::ptr::null(), 0).is_null() {
                        hub_timed_set_func_address(port);
                        (*hub).hub_status_counter = 0;
                    }
                }
            } else {
                flush_port(port);
            }
        }
        hub_status_change_callback(core::ptr::addr_of_mut!((*hub).status_io_req));
    }
}

#[inline(never)]
extern "C" fn hub_device_reset_callback(req: *mut IoRequest) {
    unsafe {
        if (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        get_hub_status_change((*req).user_callback_arg as *mut UsbHubDev);
    }
}

#[inline(never)]
fn hub_reset_device_port(dev: *mut Device) {
    unsafe {
        let priv_hub = (*(*dev).parent).priv_data_field as *mut UsbHubDev;
        (*priv_hub).hub_status_counter = (*dev).attached_to_port_no;
        hub_control_transfer(
            priv_hub,
            USB_DIR_OUT | USB_RT_PORT,
            USB_REQ_SET_FEATURE,
            PORT_RESET as u16,
            (*dev).attached_to_port_no as u16,
            0,
            core::ptr::null_mut(),
            Some(hub_device_reset_callback),
        );
    }
}

#[inline(never)]
fn hub_calculate_magic_power_value(hub_device: *mut UsbHubDev) {
    unsafe {
        let dev = (*hub_device).dev;
        let magic = (*dev).magic_power_value as i32;
        if magic != 0 {
            if magic >= 0 && magic < 6 && magic >= 3 {
                if (*hub_device).hub_status & 1 != 0 {
                    (*dev).magic_power_value = 4;
                } else {
                    (*dev).magic_power_value = 5;
                }
            }
        } else if (*hub_device).is_self_powered != 0 {
            if ((*hub_device).max_power as i32) <= 0 {
                (*dev).magic_power_value = 2;
            } else {
                (*dev).magic_power_value = 3;
            }
        } else if ((*hub_device).max_power as i32) > 0 {
            (*dev).magic_power_value = 1;
        } else {
            (*dev).magic_power_value = 0;
        }
    }
}

#[inline(never)]
fn hub_get_hub_status_cb_ptr() -> InternCallback {
    let p = core::hint::black_box(hub_get_hub_status_callback as *const c_void);
    unsafe { core::mem::transmute(p) }
}

#[inline(never)]
extern "C" fn hub_get_hub_status_callback(req: *mut IoRequest) {
    unsafe {
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        if (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        if (*hub).hub_status_change & ((1u16) << C_HUB_LOCAL_POWER) != 0 {
            (*hub).hub_status_change &= !((1u16) << C_HUB_LOCAL_POWER);
            hub_control_transfer(
                hub,
                USB_DIR_OUT | USB_RT_HUB,
                USB_REQ_CLEAR_FEATURE,
                C_HUB_LOCAL_POWER as u16,
                0,
                0,
                core::ptr::null_mut(),
                Some(hub_get_hub_status_cb_ptr()),
            );
            hub_calculate_magic_power_value(hub);
        } else if (*hub).hub_status_change & ((1u16) << C_HUB_OVER_CURRENT) != 0 {
            (*hub).hub_status_change &= !((1u16) << C_HUB_OVER_CURRENT);
            hub_control_transfer(
                hub,
                USB_DIR_OUT | USB_RT_HUB,
                USB_REQ_CLEAR_FEATURE,
                C_HUB_OVER_CURRENT as u16,
                0,
                0,
                core::ptr::null_mut(),
                Some(hub_get_hub_status_cb_ptr()),
            );
        } else {
            hub_status_change_callback(core::ptr::addr_of_mut!((*hub).status_io_req));
        }
    }
}

#[inline(never)]
extern "C" fn hub_status_change_callback(req: *mut IoRequest) {
    unsafe {
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        if (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        let info = (*hub).status_change_info.as_mut_ptr();
        if *info & 1 != 0 {
            *info &= !1u8;
            hub_control_transfer(
                hub,
                USB_DIR_IN | USB_RT_HUB,
                USB_REQ_GET_STATUS,
                0,
                0,
                4,
                core::ptr::addr_of_mut!((*hub).hub_status) as *mut c_void,
                Some(hub_get_hub_status_callback),
            );
            return;
        }
        let mut port = (*hub).hub_status_counter as i32;
        if port <= 0 {
            port = 1;
            if (*hub).num_child_devices as i32 <= 0 {
                get_hub_status_change(hub);
                return;
            }
            while (*info.add((port >> 3) as usize) >> (port & 7)) & 1 == 0 {
                port += 1;
                if ((*hub).num_child_devices as i32) < port {
                    get_hub_status_change(hub);
                    return;
                }
            }
        } else if (*info.add((port >> 3) as usize) >> (port & 7)) & 1 == 0 {
            get_hub_status_change(hub);
            return;
        }
        *info.add((port >> 3) as usize) &= !((1u32 << (port & 7)) as u8);
        (*hub).port_counter = port as u32;
        hub_control_transfer(
            hub,
            USB_DIR_IN | USB_RT_PORT,
            USB_REQ_GET_STATUS,
            0,
            (*hub).port_counter as u16,
            4,
            core::ptr::addr_of_mut!((*hub).port_status_change) as *mut c_void,
            Some(hub_get_port_status_callback),
        );
    }
}

#[inline(never)]
extern "C" fn hub_set_port_power(req: *mut IoRequest) {
    unsafe {
        let gd = g();
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        if (*hub).port_counter as i32 > 0 && (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        (*hub).port_counter += 1;
        if ((*hub).num_child_devices as i32) < (*hub).port_counter as i32
            || (*gd).config.max_ports_per_hub < (*hub).port_counter as i32
        {
            get_hub_status_change(hub);
        } else {
            hub_control_transfer(
                hub,
                USB_DIR_OUT | USB_RT_PORT,
                USB_REQ_SET_FEATURE,
                PORT_POWER as u16,
                (*hub).port_counter as u16,
                0,
                core::ptr::null_mut(),
                Some(hub_set_port_power),
            );
        }
    }
}

#[inline(never)]
extern "C" fn hub_setup_ports(req: *mut IoRequest) {
    unsafe {
        let gd = g();
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        if (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        hub_calculate_magic_power_value(hub);
        (*hub).hub_status_counter = 0;
        (*hub).port_counter = 0;
        (*hub).num_child_devices = (*hub).desc.b_nbr_ports as u32;
        let mut i: u32 = 0;
        while (i as i32) < ((*hub).num_child_devices as i32)
            && (i as i32) < (*gd).config.max_ports_per_hub
        {
            if attach_child_device((*(*hub).control_ep).device, i + 1).is_null() {
                (*hub).num_child_devices = i;
                break;
            }
            i += 1;
        }
        if (*hub).num_child_devices as i32 > 0 {
            hub_set_port_power(req);
        }
    }
}

#[inline(never)]
extern "C" fn hub_check_ports(req: *mut IoRequest) {
    unsafe {
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        hub_control_transfer(
            hub,
            USB_DIR_IN | USB_RT_HUB,
            USB_REQ_GET_STATUS,
            0,
            0,
            4,
            core::ptr::addr_of_mut!((*hub).hub_status) as *mut c_void,
            Some(hub_setup_ports),
        );
    }
}

#[inline(never)]
extern "C" fn hub_check_ports_cb(req: *mut IoRequest) {
    if unsafe { (*req).result_code } != USB_RC_OK as u32 {
        return;
    }
    hub_check_ports(req);
}

#[inline(never)]
extern "C" fn hub_check_device_desc(req: *mut IoRequest) {
    unsafe {
        let hub = (*req).user_callback_arg as *mut UsbHubDev;
        if (*req).result_code != USB_RC_OK as u32 {
            return;
        }
        if (*hub).desc.b_descriptor_type == USB_DT_HUB {
            hub_check_ports(req);
        } else {
            hub_control_transfer(
                hub,
                USB_DIR_IN | USB_RT_HUB,
                USB_REQ_GET_DESCRIPTOR,
                (USB_DT_HUB as u16) << 8,
                0,
                core::mem::size_of::<UsbHubDescriptor>() as u16,
                core::ptr::addr_of_mut!((*hub).desc) as *mut c_void,
                Some(hub_check_ports_cb),
            );
        }
    }
}

#[inline(never)]
extern "C" fn hub_drv_connect(dev_id: i32) -> i32 {
    unsafe {
        let dev = fetch_device_by_id(dev_id);
        if dev.is_null() {
            return -1;
        }
        let conf_desc = do_get_device_static_descriptor(dev_id, core::ptr::null_mut(), USB_DT_CONFIG)
            as *const UsbConfigDescriptor;
        if conf_desc.is_null() || (*conf_desc).b_num_interfaces != 1 {
            return -1;
        }
        let intf_desc = do_get_device_static_descriptor(
            dev_id,
            conf_desc as *mut c_void,
            USB_DT_INTERFACE,
        ) as *const UsbInterfaceDescriptor;
        if intf_desc.is_null() || (*intf_desc).b_num_endpoints != 1 {
            return -1;
        }
        let endp_desc = do_get_device_static_descriptor(
            dev_id,
            intf_desc as *mut c_void,
            USB_DT_ENDPOINT,
        ) as *const UsbEndpointDescriptor;
        if endp_desc.is_null() {
            return -1;
        }
        if (*endp_desc).b_endpoint_address & USB_ENDPOINT_DIR_MASK != USB_DIR_IN {
            return -1;
        }
        if (*endp_desc).bm_attributes & USB_ENDPOINT_XFERTYPE_MASK != USB_ENDPOINT_XFER_INT {
            return -1;
        }
        let hub_desc = do_get_device_static_descriptor(dev_id, endp_desc as *mut c_void, USB_DT_HUB);
        let hub_device = alloc_hub_buffer();
        if hub_device.is_null() {
            return -1;
        }
        (*dev).priv_data_field = hub_device as *mut c_void;
        (*hub_device).dev = dev;
        (*hub_device).control_ep = (*dev).endpoint_list_start;
        (*hub_device).status_change_ep = do_open_endpoint(dev, endp_desc, 0);
        if (*hub_device).status_change_ep.is_null() {
            free_hub_buffer(hub_device);
            return -1;
        }
        (*hub_device).status_io_req.user_callback_arg = hub_device as *mut c_void;
        (*hub_device).control_io_req.user_callback_arg = hub_device as *mut c_void;
        (*hub_device).max_power = (*conf_desc).max_power as u32;
        (*hub_device).is_self_powered = (((*conf_desc).bm_attributes >> 6) & 1) as u32;
        hub_calculate_magic_power_value(hub_device);
        if !hub_desc.is_null() {
            let src = hub_desc as *const u8;
            let len = if rd_u8(src, 0) as usize <= core::mem::size_of::<UsbHubDescriptor>() {
                rd_u8(src, 0) as usize
            } else {
                core::mem::size_of::<UsbHubDescriptor>()
            };
            core::ptr::copy_nonoverlapping(
                src,
                core::ptr::addr_of_mut!((*hub_device).desc) as *mut u8,
                len,
            );
        }
        hub_control_transfer(
            hub_device,
            USB_DIR_OUT | USB_RECIP_DEVICE,
            USB_REQ_SET_CONFIGURATION,
            (*conf_desc).b_configuration_value as u16,
            0,
            0,
            core::ptr::null_mut(),
            Some(hub_check_device_desc),
        );
    }
    0
}

#[inline(never)]
extern "C" fn hub_drv_disconnect(dev_id: i32) -> i32 {
    unsafe {
        let dev = fetch_device_by_id(dev_id);
        if dev.is_null() {
            return -1;
        }
        free_hub_buffer((*dev).priv_data_field as *mut UsbHubDev);
    }
    0
}

#[inline(never)]
extern "C" fn hub_drv_probe(dev_id: i32) -> i32 {
    unsafe {
        let dev_desc = do_get_device_static_descriptor(dev_id, core::ptr::null_mut(), USB_DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if dev_desc.is_null() {
            return 0;
        }
        if (*dev_desc).b_device_class == USB_CLASS_HUB
            && (*dev_desc).b_num_configurations == 1
        {
            1
        } else {
            0
        }
    }
}

#[inline(never)]
fn init_hub_driver() -> i32 {
    unsafe {
        let gd = g();
        let need = (*gd).config.max_hub_devices as usize * core::mem::size_of::<UsbHubDev>();
        let hub = alloc_wrap(need as i32) as *mut UsbHubDev;
        if hub.is_null() {
            return -1;
        }
        *hub_ptr() = hub;
        HUB_BUFFER_LIST_MEMORY = hub as *mut c_void;
        core::ptr::write_bytes(hub, 0, need);
        (*gd).config.allocated_size_unused += need as i32;
        let mut i = 0;
        while i < (*gd).config.max_hub_devices {
            let cur = hub.add(i as usize);
            (*cur).next = if i < (*gd).config.max_hub_devices - 1 {
                hub.add((i + 1) as usize)
            } else {
                core::ptr::null_mut()
            };
            i += 1;
        }
        do_register_driver(core::ptr::addr_of_mut!(USB_HUB_DRIVER), core::ptr::null_mut());
    }
    0
}

#[inline(never)]
fn deinit_hub_driver() {
    unsafe {
        do_unregister_driver(core::ptr::addr_of_mut!(USB_HUB_DRIVER));
        free_wrap(HUB_BUFFER_LIST_MEMORY);
    }
}

// --- usbd_api.c ---

#[inline(never)]
extern "C" fn signal_callback_thread_func(req: *mut IoRequest) {
    unsafe {
        let gd = g();
        let mut state: i32 = 0;
        CpuSuspendIntr(&mut state);
        (*req).prev = (*gd).cb_list_end;
        if (*gd).cb_list_end.is_null() {
            (*gd).cb_list_start = req;
        } else {
            (*(*gd).cb_list_end).next = req;
        }
        (*req).next = core::ptr::null_mut();
        (*gd).cb_list_end = req;
        CpuResumeIntr(state);
        SetEventFlag((*gd).resources.callback_event, 1);
    }
}

#[inline(never)]
fn signal_callback_ptr() -> InternCallback {
    let p = core::hint::black_box(signal_callback_thread_func as *const c_void);
    unsafe { core::mem::transmute(p) }
}

#[inline(never)]
fn usbd_transfer_pipe_impl(
    _gp_val: *mut c_void,
    id: i32,
    data_in: *mut c_void,
    mut length: u32,
    option: *const UsbDeviceRequest,
    callback: *mut c_void,
    cb_arg: *mut c_void,
    request: *const MultiIsoRequest,
) -> i32 {
    unsafe {
        let mut res = USB_RC_BADCONTEXT;
        if usbd_lock() != 0 {
            return res;
        }
        res = USB_RC_OK;
        let ep = fetch_endpoint_by_id(id);
        if ep.is_null() {
            res = USB_RC_BADPIPE;
        }
        let mut data = data_in;
        let mut b_num_packets: u32 = 0;
        if !request.is_null() && res == USB_RC_OK {
            b_num_packets = (*request).num_packets;
            data = (*request).buf_start;
        }
        if !request.is_null() && res == USB_RC_OK {
            if b_num_packets.wrapping_sub(1) >= 8 || data.is_null() {
                res = USB_RC_BADLENGTH;
            }
        }
        if (!request.is_null() || (!data.is_null() && (length as i32) > 0)) && res == USB_RC_OK {
            if (*ep).align_flag != 0 && (data as usize & 3) != 0 {
                res = USB_RC_BADALIGN;
            }
        }
        if !request.is_null() && res == USB_RC_OK {
            if (*ep).endpoint_type != TYPE_ISOCHRON {
                res = USB_RC_BADPIPE;
            }
        }
        if !request.is_null() && res == USB_RC_OK {
            length = 0;
            let mut i_pkt = 0u32;
            while i_pkt < b_num_packets {
                let pkt_len = (*(*request).packets.as_ptr().add(i_pkt as usize)).0 as u32;
                if (((*(*ep).hc_ed).hc_area.stru.max_packet_size & 0x7FF) as u32) < pkt_len {
                    res = USB_RC_BADLENGTH;
                    break;
                }
                length = length.wrapping_add(pkt_len);
                if (*ep).align_flag != 0
                    && (((data as usize & 0xFF) + (length as usize & 0xFF)) & 3) != 0
                {
                    res = USB_RC_BADALIGN;
                    break;
                }
                i_pkt += 1;
            }
        }
        if (!request.is_null() || (!data.is_null() && (length as i32) > 0)) && res == USB_RC_OK {
            if (((data as usize + length as usize - 1) >> 12) - (data as usize >> 12)) >= 2 {
                res = USB_RC_BADLENGTH;
            }
        }
        if request.is_null() && (!data.is_null() && (length as i32) > 0) && res == USB_RC_OK {
            match (*ep).endpoint_type {
                TYPE_CONTROL => {
                    if (data as usize & 3) != 0 && (*option).requesttype & 0x80 == 0 {
                        if (*(*ep).hc_ed).hc_area.stru.max_packet_size & 0x7FF == 64
                            && (length as i32) >= 63
                        {
                            res = USB_RC_BADALIGN;
                        }
                    }
                }
                TYPE_ISOCHRON => {
                    if (((*(*ep).hc_ed).hc_area.stru.max_packet_size & 0x7FF) as u32) < length {
                        res = USB_RC_BADLENGTH;
                    }
                }
                _ => {}
            }
        }
        let mut req: *mut IoRequest = core::ptr::null_mut();
        if res == USB_RC_OK {
            req = alloc_io_request();
            if req.is_null() {
                res = USB_RC_IOREQ;
            }
        }
        if res == USB_RC_OK {
            (*req).user_callback_arg = cb_arg;
            (*req).gp_seg = _gp_val;
            (*req).req.num_packets = 0;
            (*req).user_callback_proc = callback;
            match (*ep).endpoint_type {
                TYPE_ISOCHRON => {
                    if !request.is_null() {
                        (*req).wait_frames = (*request).rel_start_frame;
                        core::ptr::copy_nonoverlapping(
                            request,
                            core::ptr::addr_of_mut!((*req).req),
                            1,
                        );
                    } else {
                        (*req).wait_frames = option as u32;
                    }
                    res = attach_io_req_to_endpoint(
                        ep,
                        req,
                        data,
                        length as u16,
                        Some(signal_callback_ptr()),
                    );
                }
                TYPE_CONTROL => {
                    if option.is_null() {
                        free_io_request(req);
                        res = USB_RC_BADOPTION;
                    }
                    if res == USB_RC_OK && (*option).length as u32 != length {
                        free_io_request(req);
                        res = USB_RC_BADLENGTH;
                    }
                    if res == USB_RC_OK {
                        res = do_control_transfer(
                            ep,
                            req,
                            (*option).requesttype,
                            (*option).request,
                            (*option).value,
                            (*option).index,
                            (*option).length,
                            data,
                            Some(signal_callback_ptr()),
                        );
                    }
                }
                _ => {
                    res = attach_io_req_to_endpoint(
                        ep,
                        req,
                        data,
                        length as u16,
                        Some(signal_callback_ptr()),
                    );
                }
            }
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdRegisterLdd` (usbd export 4).
#[no_mangle]
pub extern "C" fn sceUsbdRegisterLdd(driver: *mut LddOps) -> i32 {
    let mut res = USB_RC_BADCONTEXT;
    if usbd_lock() != 0 {
        return res;
    }
    res = do_register_driver(driver, core::ptr::null_mut());
    usbd_unlock();
    res
}

/// `sceUsbdRegisterAutoloader` (usbd export 14).
#[no_mangle]
pub extern "C" fn sceUsbdRegisterAutoloader(drv: *mut LddOps) -> i32 {
    let mut res = USB_RC_BADCONTEXT;
    if usbd_lock() != 0 {
        return res;
    }
    res = do_register_auto_loader(drv, core::ptr::null_mut());
    usbd_unlock();
    res
}

/// `sceUsbdUnregisterLdd` (usbd export 5).
#[no_mangle]
pub extern "C" fn sceUsbdUnregisterLdd(driver: *mut LddOps) -> i32 {
    let mut res = USB_RC_BADCONTEXT;
    if usbd_lock() != 0 {
        return res;
    }
    res = do_unregister_driver(driver);
    usbd_unlock();
    res
}

/// `sceUsbdUnregisterAutoloader` (usbd export 15).
#[no_mangle]
pub extern "C" fn sceUsbdUnregisterAutoloader() -> i32 {
    let mut res = USB_RC_BADCONTEXT;
    if usbd_lock() != 0 {
        return res;
    }
    res = do_unregister_auto_loader();
    usbd_unlock();
    res
}

/// `sceUsbdScanStaticDescriptor` (usbd export 6).
#[no_mangle]
pub extern "C" fn sceUsbdScanStaticDescriptor(
    dev_id: i32,
    data: *mut c_void,
    typ: u8,
) -> *mut c_void {
    unsafe {
        let mut res: *mut c_void = core::ptr::null_mut();
        if usbd_lock() != 0 {
            return res;
        }
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() && (*dev).device_status == DEVICE_READY {
            res = do_get_device_static_descriptor(dev_id, data, typ);
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdGetDeviceLocation` (usbd export 13).
#[no_mangle]
pub extern "C" fn sceUsbdGetDeviceLocation(dev_id: i32, path: *mut u8) -> i32 {
    unsafe {
        let mut res = USB_RC_BADCONTEXT;
        if usbd_lock() != 0 {
            return res;
        }
        res = USB_RC_BADDEV;
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() && (*dev).device_status == DEVICE_READY {
            res = do_get_device_location(dev, path);
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdSetPrivateData` (usbd export 7).
#[no_mangle]
pub extern "C" fn sceUsbdSetPrivateData(dev_id: i32, data: *mut c_void) -> i32 {
    unsafe {
        let mut res = USB_RC_BADCONTEXT;
        if usbd_lock() != 0 {
            return res;
        }
        res = USB_RC_BADDEV;
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() {
            (*dev).priv_data_field = data;
            res = USB_RC_OK;
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdGetPrivateData` (usbd export 8).
#[no_mangle]
pub extern "C" fn sceUsbdGetPrivateData(dev_id: i32) -> *mut c_void {
    unsafe {
        let mut res: *mut c_void = core::ptr::null_mut();
        if usbd_lock() != 0 {
            return res;
        }
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() {
            res = (*dev).priv_data_field;
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdOpenPipe` (usbd export 9).
#[no_mangle]
pub extern "C" fn sceUsbdOpenPipe(dev_id: i32, desc: *const UsbEndpointDescriptor) -> i32 {
    unsafe {
        let mut res = -1;
        if usbd_lock() != 0 {
            return res;
        }
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() {
            let ep = do_open_endpoint(dev, desc, 0);
            if !ep.is_null() {
                res = (*ep).id as i32;
            }
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdOpenPipeAligned` (usbd export 12).
#[no_mangle]
pub extern "C" fn sceUsbdOpenPipeAligned(dev_id: i32, desc: *const UsbEndpointDescriptor) -> i32 {
    unsafe {
        let mut res = -1;
        if usbd_lock() != 0 {
            return res;
        }
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() {
            let ep = do_open_endpoint(dev, desc, 1);
            if !ep.is_null() {
                res = (*ep).id as i32;
            }
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdClosePipe` (usbd export 10).
#[no_mangle]
pub extern "C" fn sceUsbdClosePipe(id: i32) -> i32 {
    unsafe {
        let mut res = USB_RC_BADCONTEXT;
        if usbd_lock() != 0 {
            return res;
        }
        res = USB_RC_BADPIPE;
        let ep = fetch_endpoint_by_id(id);
        if !ep.is_null() {
            res = do_close_endpoint(ep);
        }
        usbd_unlock();
        res
    }
}

/// `sceUsbdTransferPipe` (usbd export 11). The callback is a
/// `sceUsbdDoneCallback` passed as a raw pointer (may be null).
#[no_mangle]
pub extern "C" fn sceUsbdTransferPipe(
    id: i32,
    data: *mut c_void,
    len: u32,
    option: *mut c_void,
    callback: *mut c_void,
    cb_arg: *mut c_void,
) -> i32 {
    usbd_transfer_pipe_impl(
        core::ptr::null_mut(),
        id,
        data,
        len,
        option as *const UsbDeviceRequest,
        callback,
        cb_arg,
        core::ptr::null(),
    )
}

/// `sceUsbdMultiIsochronousTransfer` (usbd export 18).
#[no_mangle]
pub extern "C" fn sceUsbdMultiIsochronousTransfer(
    pipe_id: i32,
    request: *const MultiIsoRequest,
    callback: *mut c_void,
    cb_arg: *mut c_void,
) -> i32 {
    usbd_transfer_pipe_impl(
        core::ptr::null_mut(),
        pipe_id,
        core::ptr::null_mut(),
        0,
        core::ptr::null(),
        callback,
        cb_arg,
        request,
    )
}

/// `sceUsbdChangeThreadPriority` (usbd export 16).
#[no_mangle]
pub extern "C" fn sceUsbdChangeThreadPriority(prio1: i32, prio2: i32) -> i32 {
    unsafe {
        let gd = g();
        let mut res = 0;
        if (*gd).config.hcd_thread_prio != prio1 {
            (*gd).config.hcd_thread_prio = prio1;
            res = ChangeThreadPriority((*gd).resources.hcd_tid, prio1);
        }
        if res == 0 && (*gd).config.cb_thread_prio != prio2 {
            (*gd).config.cb_thread_prio = prio2;
            res = ChangeThreadPriority((*gd).resources.callback_tid, prio2);
        }
        res
    }
}

/// `sceUsbdGetReportDescriptor` (usbd export 17).
#[no_mangle]
pub extern "C" fn sceUsbdGetReportDescriptor(
    dev_id: i32,
    cfg_num: i32,
    if_num: i32,
    desc: *mut *mut c_void,
    len: *mut u32,
) -> i32 {
    unsafe {
        let mut res = USB_RC_BADCONTEXT;
        if usbd_lock() != 0 {
            return res;
        }
        res = USB_RC_BADDEV;
        let mut found: *mut ReportDescriptor = core::ptr::null_mut();
        let dev = fetch_device_by_id(dev_id);
        if !dev.is_null() {
            res = USB_RC_UNKNOWN;
            let mut cur = (*dev).report_start;
            while !cur.is_null()
                && ((*cur).cfg_num as i32 != cfg_num || (*cur).if_num as i32 != if_num)
            {
                cur = (*cur).next;
            }
            found = cur;
        }
        if !found.is_null() {
            res = USB_RC_OK;
            if !desc.is_null() {
                *desc = (found as *mut u8)
                    .add(core::mem::size_of::<ReportDescriptor>()) as *mut c_void;
            }
            if !len.is_null() {
                *len = (*found).length;
            }
        }
        usbd_unlock();
        res
    }
}

// --- usbd_main.c ---

/// `usbdReboot` (usbd export 2).
#[no_mangle]
pub extern "C" fn usbdReboot(ac: i32) {
    if (ac as u32) < 2 {
        usbd_reboot_inner();
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

#[inline(never)]
extern "C" fn usbd_intr_handler(_arg: *mut c_void) -> i32 {
    unsafe {
        let gd = g();
        iSetEventFlag((*gd).resources.hcd_irq_event, 1);
    }
    0
}

#[inline(never)]
extern "C" fn hcd_irq_thread(_arg: *mut c_void) {
    unsafe {
        let gd = g();
        let mut efres: u32 = 0;
        loop {
            WaitEventFlag(
                (*gd).resources.hcd_irq_event,
                1,
                WEF_OR | WEF_CLEAR,
                &mut efres,
            );
            usbd_lock();
            hcd_process_intr();
            EnableIntr(IRQ_USB);
            post_intr_enable_function();
            usbd_unlock();
        }
    }
}

#[inline(never)]
extern "C" fn callback_thread_func(_arg: *mut c_void) {
    unsafe {
        let gd = g();
        let mut efres: u32 = 0;
        loop {
            WaitEventFlag(
                (*gd).resources.callback_event,
                1,
                WEF_OR | WEF_CLEAR,
                &mut efres,
            );
            loop {
                let mut state: i32 = 0;
                CpuSuspendIntr(&mut state);
                let req = (*gd).cb_list_start;
                if !req.is_null() {
                    if !(*req).next.is_null() {
                        (*(*req).next).prev = (*req).prev;
                    } else {
                        (*gd).cb_list_end = (*req).prev;
                    }
                    if !(*req).prev.is_null() {
                        (*(*req).prev).next = (*req).next;
                    } else {
                        (*gd).cb_list_start = (*req).next;
                    }
                }
                CpuResumeIntr(state);
                if req.is_null() {
                    break;
                }
                let req_copy = core::ptr::read(req);
                usbd_lock();
                free_io_request(req);
                usbd_unlock();
                if !req_copy.user_callback_proc.is_null() {
                    if req_copy.req.num_packets != 0 {
                        let f: MultiIsoDoneCallback =
                            core::mem::transmute(req_copy.user_callback_proc);
                        let mut copy_req = req_copy.req;
                        f(
                            req_copy.result_code as i32,
                            &mut copy_req as *mut MultiIsoRequest,
                            req_copy.user_callback_arg,
                        );
                    } else {
                        let f: UsbdDoneCallback =
                            core::mem::transmute(req_copy.user_callback_proc);
                        f(
                            req_copy.result_code as i32,
                            req_copy.transferred_bytes as i32,
                            req_copy.user_callback_arg,
                        );
                    }
                }
            }
        }
    }
}

struct ArgOption {
    param: *const u8,
    param_len: usize,
    value: *mut i32,
    value2: *mut i32,
}

#[inline(never)]
fn parse_option_input(option: &ArgOption, arguments: *const u8) {
    unsafe {
        let mut value_1: i32 = 0;
        let mut p = arguments;
        while *p != 0 && *p != b',' {
            if (*p).wrapping_sub(b'0') >= 9 {
                return;
            }
            value_1 = value_1 * 10 + ((*p - b'0') as i32);
            p = p.add(1);
        }
        let has_value2 = !option.value2.is_null();
        if (has_value2 && *p != b',') || (!has_value2 && *p == b',') {
            return;
        }
        if arguments < p {
            *option.value = value_1;
        }
        if !has_value2 {
            return;
        }
        let mut value_2: i32 = 0;
        let p2_start = p.add(1);
        let mut p2 = p2_start;
        while *p2 != 0 {
            if (*p2).wrapping_sub(b'0') >= 9 {
                return;
            }
            value_2 = value_2 * 10 + ((*p2 - b'0') as i32);
            p2 = p2.add(1);
        }
        if p2_start < p2 {
            *option.value2 = value_2;
        }
    }
}

extern "C" {
    /// `usbd` v1.2 export table (defined in asm below).
    static _exp_usbd: IrxExportTable;
}

#[inline(never)]
fn resources_ptr() -> *mut KernelResources {
    unsafe { core::ptr::addr_of_mut!((*g()).resources) }
}

#[inline(never)]
fn cleanup_failed_init() {
    unsafe {
        let gd = g();
        if (*gd).resources.callback_tid > 0 {
            DeleteThread((*gd).resources.callback_tid);
        }
        if (*gd).resources.callback_event > 0 {
            DeleteEventFlag((*gd).resources.callback_event);
        }
        if (*gd).resources.hcd_tid > 0 {
            DeleteThread((*gd).resources.hcd_tid);
        }
        if (*gd).resources.hcd_irq_event > 0 {
            DeleteEventFlag((*gd).resources.hcd_irq_event);
        }
        if (*gd).resources.usbd_sema > 0 {
            DeleteSema((*gd).resources.usbd_sema);
        }
        ReleaseIntrHandler(
            IRQ_USB,
            usbd_intr_handler as *const c_void,
            resources_ptr() as *mut c_void,
        );
    }
}

#[inline(never)]
fn usbd_module_unload() -> i32 {
    unsafe {
        let gd = g();
        if ReleaseLibraryEntries(core::ptr::addr_of!(_exp_usbd)) == 0 {
            return MODULE_REMOVABLE_END;
        }
        DisableIntr(IRQ_USB);
        ReleaseIntrHandler(
            IRQ_USB,
            usbd_intr_handler as *const c_void,
            resources_ptr() as *mut c_void,
        );
        TerminateThread((*gd).resources.hcd_tid);
        TerminateThread((*gd).resources.callback_tid);
        DeleteThread((*gd).resources.hcd_tid);
        DeleteThread((*gd).resources.callback_tid);
        DeleteEventFlag((*gd).resources.hcd_irq_event);
        DeleteEventFlag((*gd).resources.callback_event);
        DeleteSema((*gd).resources.usbd_sema);
        deinit_hcd();
        deinit_hub_driver();
    }
    MODULE_NO_RESIDENT_END
}

/// Module entry point (`_start` in ps2sdk): argc < 0 means unload.
#[no_mangle]
pub extern "C" fn iop_main(ac: i32, argv: *mut u8) -> i32 {
    unsafe {
        if ac < 0 {
            return usbd_module_unload();
        }
        let gd = g();
        // SupportedArgs (usbd_main.c): name= fields into usbConfig.
        let opts: [ArgOption; 10] = [
            ArgOption { param: b"dev=\0".as_ptr(), param_len: 4, value: core::ptr::addr_of_mut!((*gd).config.max_devices), value2: core::ptr::null_mut() },
            ArgOption { param: b"ed=\0".as_ptr(), param_len: 3, value: core::ptr::addr_of_mut!((*gd).config.max_endpoints), value2: core::ptr::null_mut() },
            ArgOption { param: b"gtd=\0".as_ptr(), param_len: 4, value: core::ptr::addr_of_mut!((*gd).config.max_transf_desc), value2: core::ptr::null_mut() },
            ArgOption { param: b"itd=\0".as_ptr(), param_len: 4, value: core::ptr::addr_of_mut!((*gd).config.max_iso_transf_desc), value2: core::ptr::null_mut() },
            ArgOption { param: b"ioreq=\0".as_ptr(), param_len: 6, value: core::ptr::addr_of_mut!((*gd).config.max_io_reqs), value2: core::ptr::null_mut() },
            ArgOption { param: b"conf=\0".as_ptr(), param_len: 5, value: core::ptr::addr_of_mut!((*gd).config.max_static_desc_size), value2: core::ptr::null_mut() },
            ArgOption { param: b"hub=\0".as_ptr(), param_len: 4, value: core::ptr::addr_of_mut!((*gd).config.max_hub_devices), value2: core::ptr::null_mut() },
            ArgOption { param: b"port=\0".as_ptr(), param_len: 5, value: core::ptr::addr_of_mut!((*gd).config.max_ports_per_hub), value2: core::ptr::null_mut() },
            ArgOption { param: b"thpri=\0".as_ptr(), param_len: 6, value: core::ptr::addr_of_mut!((*gd).config.hcd_thread_prio), value2: core::ptr::addr_of_mut!((*gd).config.cb_thread_prio) },
            ArgOption { param: b"reportd=\0".as_ptr(), param_len: 8, value: core::ptr::addr_of_mut!((*gd).config.cur_desc_num), value2: core::ptr::null_mut() },
        ];
        let av = argv as *mut *mut u8;
        let mut i = 1;
        while i < ac {
            let p_args = *av.add(i as usize);
            if !p_args.is_null() {
                let mut oi = 0usize;
                while oi < opts.len() {
                    let opt = opts.get_unchecked(oi);
                    let mut j = 0usize;
                    while j < opt.param_len && *opt.param.add(j) == *p_args.add(j) {
                        j += 1;
                    }
                    if j == opt.param_len {
                        parse_option_input(opt, p_args);
                        break;
                    }
                    oi += 1;
                }
            }
            i += 1;
        }
        let intrstate = DisableIntr(IRQ_USB);
        if RegisterIntrHandler(
            IRQ_USB,
            1,
            usbd_intr_handler as *const c_void,
            resources_ptr() as *mut c_void,
        ) != 0
        {
            if intrstate == IRQ_USB {
                EnableIntr(IRQ_USB);
            }
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(core::ptr::addr_of!(_exp_usbd)) != 0 {
            cleanup_failed_init();
            return MODULE_NO_RESIDENT_END;
        }
        let sema = IopSema {
            attr: prussia_iop_kernel::sema::SA_THPRI,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*gd).resources.usbd_sema = CreateSema(core::ptr::addr_of!(sema) as *const c_void);
        if (*gd).resources.usbd_sema < 0 {
            cleanup_failed_init();
            return MODULE_NO_RESIDENT_END;
        }
        let ef = IopEvent { attr: EA_SINGLE, option: 0, bits: 0 };
        (*gd).resources.hcd_irq_event = CreateEventFlag(core::ptr::addr_of!(ef) as *const c_void);
        if (*gd).resources.hcd_irq_event < 0 {
            cleanup_failed_init();
            return MODULE_NO_RESIDENT_END;
        }
        let th_hcd = IopThread::new(
            hcd_irq_thread,
            (*gd).config.hcd_thread_prio,
            THREAD_STACK,
        );
        (*gd).resources.hcd_tid = CreateThread(core::ptr::addr_of!(th_hcd) as *mut c_void);
        if (*gd).resources.hcd_tid < 0
            || StartThread((*gd).resources.hcd_tid, core::ptr::null_mut()) != 0
        {
            cleanup_failed_init();
            return MODULE_NO_RESIDENT_END;
        }
        let ef2 = IopEvent { attr: EA_SINGLE, option: 0, bits: 0 };
        (*gd).resources.callback_event = CreateEventFlag(core::ptr::addr_of!(ef2) as *const c_void);
        if (*gd).resources.callback_event < 0 {
            cleanup_failed_init();
            return MODULE_NO_RESIDENT_END;
        }
        let th_cb = IopThread::new(
            callback_thread_func,
            (*gd).config.cb_thread_prio,
            THREAD_STACK,
        );
        (*gd).resources.callback_tid = CreateThread(core::ptr::addr_of!(th_cb) as *mut c_void);
        if (*gd).resources.callback_tid < 0
            || StartThread((*gd).resources.callback_tid, core::ptr::null_mut()) != 0
            || usbd_init_inner() < 0
        {
            cleanup_failed_init();
            return MODULE_NO_RESIDENT_END;
        }
        EnableIntr(IRQ_USB);
        MODULE_RESIDENT_END
    }
}

// Export table (`usbd` v1.2), laid out exactly as ps2sdk's
// exports.tab: header (magic 0x41c00000, next=0, version, mode=0,
// name[8]) then one .word per entry, terminated by a zero word.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_usbd\n",
    "_exp_usbd:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0102\n",
    ".short 0\n",
    ".ascii \"usbd\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word usbdReboot\n",
    ".word _retonly\n",
    ".word sceUsbdRegisterLdd\n",
    ".word sceUsbdUnregisterLdd\n",
    ".word sceUsbdScanStaticDescriptor\n",
    ".word sceUsbdSetPrivateData\n",
    ".word sceUsbdGetPrivateData\n",
    ".word sceUsbdOpenPipe\n",
    ".word sceUsbdClosePipe\n",
    ".word sceUsbdTransferPipe\n",
    ".word sceUsbdOpenPipeAligned\n",
    ".word sceUsbdGetDeviceLocation\n",
    ".word sceUsbdRegisterAutoloader\n",
    ".word sceUsbdUnregisterAutoloader\n",
    ".word sceUsbdChangeThreadPriority\n",
    ".word sceUsbdGetReportDescriptor\n",
    ".word sceUsbdMultiIsochronousTransfer\n",
    ".word 0\n",
);
