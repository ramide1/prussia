//! `PS2 USB keyboard driver` IOP module (ps2sdk
//! `iop/usb/keyboard` port, Academic Free License 2.0
//! upstream): a usbd logical device driver (LDD "PS2Kbd") for
//! HID boot-protocol keyboards plus the plain ioman device
//! `usbkbd:` (character device, file `dev`) that programs
//! read through the EE fileio client. Normal mode translates
//! HID reports through the US keymap tables into ASCII
//! (escape-prefixed pairs for special keys); raw mode emits
//! `PS2KBD_RAWKEY_DOWN/UP` + HID usage pairs. A repeat thread
//! re-queues the last key at the configured repeat rate
//! (initial delay 1000 ms, then every `kbd_repeatrate` ms),
//! Num/Caps/Scroll lock keys toggle the per-device LED state
//! (reported via SET_REPORT), and the `usbkbd:` ioctl surface
//! (readmode/LEDs/repeat rate/keymaps/block mode/flush/reset)
//! matches upstream `ps2kbd.h`.
//!
//! Transliteration notes / upstream quirks preserved:
//! - Probe/connect descriptor walks and control-transfer
//!   macros mirror the mouse driver (usbd_macro equivalents
//!   over `sceUsbdTransferPipe`); connect finds the free slot
//!   before allocating (unlike the mouse driver) and zeroes
//!   the device struct.
//! - Data-receive errors stop the re-arm chain (unlike mouse,
//!   DATAOVER is not tolerated here — any nonzero result
//!   returns without re-arming).
//! - `fio_read` re-signals the buffer sema after polling and
//!   polls it once per consumed byte, exactly upstream.
//! - `ps2kbd_getkeys_raw` early-returns on a full buffer
//!   without signaling the accumulated byte count (upstream).
//! - Numpad handling drops the numpad-5 key when numlock is
//!   off unless a special mapping exists (upstream quirk).
//! - `fio_ioctl` unknown commands return `-EPERM`; write/
//!   lseek/remove/mkdir/rmdir/dopen/dclose/dread/getstat/
//!   chstat are `-EIO` stubs; init/format return 0.
//!
//! Deviations (safety only): the UTF-16 string copy in the
//! getstring callback is capped at 49 chars (upstream can
//! overflow its 50-byte stack buffer for long strings).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! keyboard.irx target/iop/release/prussia_iop_usb_keyboard`.
//!
//! NOTE on statics access: via the `black_box` accessors below
//! (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

mod keymap;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AddDrv, AllocSysMemory, CancelAlarm, CreateEventFlag, CreateSema, CreateThread, DeleteSema,
    FreeSysMemory, Kprintf, PollSema, SetAlarm, SignalSema, StartThread, SysClock, USec2SysClock,
    WaitEventFlag, WaitSema, iSetAlarm, iSetEventFlag,
};
use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::ioman::{
    EIO, EPERM, IopDevice, IopDeviceOps, IopFile, IoDirent, IoStat, IOP_DT_CHAR,
};
use prussia_iop_kernel::sema::IopSema;
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    sceUsbdOpenPipe, sceUsbdRegisterLdd, sceUsbdScanStaticDescriptor, sceUsbdSetPrivateData,
    sceUsbdTransferPipe, LddOps, UsbConfigDescriptor, UsbDeviceDescriptor, UsbDeviceRequest,
    UsbEndpointDescriptor, UsbInterfaceDescriptor, UsbdDoneCallback,
};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("PS2 USB keyboard driver", 1, 1);

/// Max keyboards (upstream `PS2KBD_MAXDEV`).
const MAXDEV: usize = 2;
/// Keys per HID report.
const MAXKEYS: usize = 6;
/// Line buffer size (upstream `PS2KBD_DEFLINELEN`).
const DEFLINELEN: u32 = 4096;
/// Default repeat interval ms (upstream `PS2KBD_DEFREPEATRATE`).
const DEFREPEATRATE: u32 = 100;
/// Repeat start delay ms (upstream `PS2KBD_REPEATWAIT`).
const REPEATWAIT_MS: u32 = 1000;
/// HID usage NumLock.
const KEY_NUMLOCK: u8 = 0x53;
/// HID usage CapsLock.
const KEY_CAPSLOCK: u8 = 0x39;
/// HID usage ScrollLock.
const KEY_SCRLOCK: u8 = 0x47;
/// Numpad usage range.
const NUMPAD_START: u8 = 0x54;
const NUMPAD_END: u8 = 0x63;
/// `SEMA_ZERO` (thsemap poll-empty code upstream checks).
const SEMA_ZERO: i32 = -419;
// Read modes (ps2kbd.h).
const READMODE_NORMAL: i32 = 1;
const READMODE_RAW: i32 = 2;
// Blocking mode (ps2kbd.h).
const BLOCKING: i32 = 1;
const NONBLOCKING: i32 = 0;
// LED bits (ps2kbd.h).
const LED_NUMLOCK: u8 = 1;
const LED_CAPSLOCK: u8 = 2;
const LED_SCRLOCK: u8 = 4;
const LED_MASK: u8 = 0x1F;
// Modifier masks (ps2kbd.h).
const MOD_CTRL: u8 = (1 << 0) | (1 << 4);
const MOD_SHIFT: u8 = (1 << 1) | (1 << 5);
const MOD_ALT: u8 = (1 << 2) | (1 << 6);
/// Escape prefix for special keys.
const ESCAPE_KEY: u8 = 0x1B;
/// Raw-mode key-down state byte.
const RAWKEY_DOWN: u8 = 0xF0;
/// Raw-mode key-up state byte.
const RAWKEY_UP: u8 = 0xF1;
// IOCTLs (ps2kbd.h).
const IOCTL_SETREADMODE: i32 = 1;
const IOCTL_SETLEDS: i32 = 2;
const IOCTL_SETREPEATRATE: i32 = 3;
const IOCTL_SETKEYMAP: i32 = 4;
const IOCTL_SETCTRLMAP: i32 = 5;
const IOCTL_SETALTMAP: i32 = 6;
const IOCTL_SETSPECIALMAP: i32 = 7;
const IOCTL_SETBLOCKMODE: i32 = 8;
const IOCTL_FLUSHBUFFER: i32 = 9;
const IOCTL_RESETKEYMAP: i32 = 10;
// USB constants (usbd.h).
const DT_DEVICE: u8 = 1;
const DT_CONFIG: u8 = 2;
const DT_STRING: u8 = 3;
const CLASS_PER_INTERFACE: u8 = 0;
const CLASS_HID: u8 = 3;
const SUBCLASS_BOOT: u8 = 1;
const HIDPROTO_KEYBOARD: u8 = 1;
const REQ_SET_CONFIGURATION: u8 = 9;
const REQ_SET_REPORT: u8 = 9;
const REQ_SET_IDLE: u8 = 0x0A;
const REQ_GET_DESCRIPTOR: u8 = 6;
const DIR_IN: u8 = 0x80;
const RC_OK: i32 = 0;

/// HID modifier usage codes for raw mode (upstream keyModValue).
const KEYMOD_VALUE: [u8; 8] = [0xE0, 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7];

/// `kbd_data_recv` (upstream): one HID boot-keyboard report.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct KbdDataRecv {
    mod_keys: u8,
    reserved: u8,
    keycodes: [u8; MAXKEYS],
}

/// `kbd_dev` (upstream): per-device LDD state (sysmem).
#[repr(C)]
struct KbdDev {
    config_endp: i32,
    data_endp: i32,
    packet_size: i32,
    dev_id: i32,
    interface_no: i32,
    repeatkeys: [u8; 2],
    eventmask: u32,
    led_status: u8,
    old_data: KbdDataRecv,
    data: KbdDataRecv,
}

impl KbdDev {
    fn blank() -> Self {
        Self {
            config_endp: 0,
            data_endp: 0,
            packet_size: 0,
            dev_id: 0,
            interface_no: 0,
            repeatkeys: [0; 2],
            eventmask: 0,
            led_status: 0,
            old_data: KbdDataRecv::default(),
            data: KbdDataRecv::default(),
        }
    }
}

/// `string_descriptor` (upstream): getstring transfer state.
#[repr(C)]
struct StringDesc {
    buf: [u8; 200],
    desc: *const u8,
}

struct Inner {
    readmode: i32,
    blocking: i32,
    repeatrate: u32,
    devices: [*mut KbdDev; MAXDEV],
    dev_count: i32,
    line_buffer: *mut u8,
    line_start: u32,
    line_end: u32,
    line_size: u32,
    line_sema: i32,
    buffer_sema: i32,
    keymap: [u8; 256],
    shiftkeymap: [u8; 256],
    keycap: [u8; 256],
    special_keys: [u8; 256],
    control_map: [u8; 256],
    alt_map: [u8; 256],
    repeat_tid: i32,
    eventid: i32,
}

static mut DATA: Inner = Inner {
    readmode: 0,
    blocking: 0,
    repeatrate: 0,
    devices: [core::ptr::null_mut(); MAXDEV],
    dev_count: 0,
    line_buffer: core::ptr::null_mut(),
    line_start: 0,
    line_end: 0,
    line_size: 0,
    line_sema: 0,
    buffer_sema: 0,
    keymap: [0; 256],
    shiftkeymap: [0; 256],
    keycap: [0; 256],
    special_keys: [0; 256],
    control_map: [0; 256],
    alt_map: [0; 256],
    repeat_tid: 0,
    eventid: 0,
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

// --- usbd_macro.h equivalents over sceUsbdTransferPipe ---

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

/// SetConfiguration macro equivalent (usbd_macro.h).
#[inline(never)]
fn set_configuration(ep_id: i32, config: i32, done_cb: UsbdDoneCallback, arg: *mut c_void) -> i32 {
    control_transfer(ep_id, 0, REQ_SET_CONFIGURATION, config, 0, 0, core::ptr::null_mut(), done_cb, arg)
}

/// Probe endpoint-error print (single materialization site).
#[inline(never)]
fn print_endpoint_error() {
    unsafe {
        Kprintf(b"ERROR: Endpoint not interrupt type and/or an input\n\0".as_ptr());
    }
}

/// `ps2kbd_probe` (upstream LDD probe hook).
extern "C" fn kbd_probe(dev_id: i32) -> i32 {
    unsafe {
        let d = data();
        if (*d).dev_count >= MAXDEV as i32 {
            Kprintf(b"ERROR: Maximum keyboard devices reached\n\0".as_ptr());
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
            || (*intf).b_interface_protocol != HIDPROTO_KEYBOARD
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
        Kprintf(b"PS2KBD: Found a keyboard device\n\0".as_ptr());
    }
    1
}

/// `usb_getstring` (upstream): async string descriptor fetch
/// (language index 0x0409, as upstream keyboard code).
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
                0x0409,
                (core::mem::size_of::<StringDesc>() - 4) as i32,
                data_ptr as *mut c_void,
                kbd_getstring_set,
                data_ptr as *mut c_void,
            );
            if ret != RC_OK {
                Kprintf(b"PS2KBD: Error sending string descriptor request\n\0".as_ptr());
                FreeSysMemory(data_ptr as *mut c_void);
            }
        }
    }
}

/// `ps2kbd_getstring_set` (upstream done callback).
extern "C" fn kbd_getstring_set(result: i32, bytes: i32, arg: *mut c_void) {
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
            Kprintf(b"PS2KBD %s: %s\n\0".as_ptr(), (*sd).desc, string.as_ptr());
        }
        FreeSysMemory(arg);
    }
}

/// `ps2kbd_connect` (upstream LDD connect hook).
extern "C" fn kbd_connect(dev_id: i32) -> i32 {
    unsafe {
        let dev = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), DT_DEVICE)
            as *const UsbDeviceDescriptor;
        if dev.is_null() {
            Kprintf(b"ERROR: Couldn't get device descriptor\n\0".as_ptr());
            return 1;
        }
        let conf = sceUsbdScanStaticDescriptor(dev_id, dev as *mut c_void, DT_CONFIG)
            as *const UsbConfigDescriptor;
        if conf.is_null() {
            Kprintf(b"ERROR: Couldn't get configuration descriptor\n\0".as_ptr());
            return 1;
        }
        let intf = (conf as *const u8).add((*conf).b_length as usize)
            as *const UsbInterfaceDescriptor;
        let endp = (intf as *const u8).add((*intf).b_length as usize)
            as *const UsbEndpointDescriptor;
        let endp = (endp as *const u8).add((*endp).b_length as usize)
            as *const UsbEndpointDescriptor;

        let d = data();
        let mut dev_loop = 0usize;
        while dev_loop < MAXDEV {
            if (*(*d).devices.as_ptr().add(dev_loop)).is_null() {
                break;
            }
            dev_loop += 1;
        }
        if dev_loop == MAXDEV {
            Kprintf(b"ERROR: Device Weirdness!!\n\0".as_ptr());
            return 1;
        }

        let curr_dev = AllocSysMemory(
            0,
            core::mem::size_of::<KbdDev>() as i32,
            core::ptr::null_mut(),
        ) as *mut KbdDev;
        if curr_dev.is_null() {
            Kprintf(b"ERROR: Couldn't allocate a device point for the kbd\n\0".as_ptr());
            return 1;
        }
        (*d).devices.as_mut_ptr().add(dev_loop).write(curr_dev);
        *curr_dev = KbdDev::blank();
        (*curr_dev).config_endp = sceUsbdOpenPipe(dev_id, core::ptr::null());
        (*curr_dev).data_endp = sceUsbdOpenPipe(dev_id, endp);
        let mut packet_size = ((*endp).w_max_packet_size_lb as i32)
            | (((*endp).w_max_packet_size_hb as i32) << 8);
        (*curr_dev).eventmask = 1 << dev_loop;
        if packet_size as u32 > core::mem::size_of::<KbdDataRecv>() as u32 {
            packet_size = core::mem::size_of::<KbdDataRecv>() as i32;
        }
        (*curr_dev).packet_size = packet_size;

        if (*dev).i_manufacturer != 0 {
            usb_getstring(
                (*curr_dev).config_endp,
                (*dev).i_manufacturer,
                b"Keyboard Manufacturer\0".as_ptr(),
            );
        }
        if (*dev).i_product != 0 {
            usb_getstring(
                (*curr_dev).config_endp,
                (*dev).i_product,
                b"Keyboard Product\0".as_ptr(),
            );
        }

        (*curr_dev).dev_id = dev_id;
        (*curr_dev).interface_no = (*intf).b_interface_number as i32;
        (*curr_dev).led_status = 0;

        sceUsbdSetPrivateData(dev_id, curr_dev as *mut c_void);
        set_configuration(
            (*curr_dev).config_endp,
            (*conf).b_configuration_value as i32,
            kbd_config_set,
            curr_dev as *mut c_void,
        );
        (*d).dev_count += 1;
        Kprintf(b"PS2KBD: Connected device\n\0".as_ptr());
    }
    0
}

/// `ps2kbd_disconnect` (upstream LDD disconnect hook).
extern "C" fn kbd_disconnect(dev_id: i32) -> i32 {
    unsafe {
        let d = data();
        let mut dev_loop = 0usize;
        while dev_loop < MAXDEV {
            let cur = *(*d).devices.as_ptr().add(dev_loop);
            if !cur.is_null() && (*cur).dev_id == dev_id {
                (*d).dev_count -= 1;
                FreeSysMemory(cur as *mut c_void);
                (*d).devices.as_mut_ptr().add(dev_loop).write(core::ptr::null_mut());
                Kprintf(b"PS2KBD: Disconnected device\n\0".as_ptr());
                break;
            }
            dev_loop += 1;
        }
    }
    0
}

/// `ps2kbd_config_set` (upstream done callback): SET_IDLE next.
extern "C" fn kbd_config_set(result: i32, bytes: i32, arg: *mut c_void) {
    if result != RC_OK {
        unsafe {
            Kprintf(
                b"PS2KEYBOARD: Configuration set error res %d, bytes %d, arg %p\n\0".as_ptr(),
                result,
                bytes,
                arg as *const c_void,
            );
        }
        return;
    }
    unsafe {
        let dev = arg as *mut KbdDev;
        if !dev.is_null() {
            control_transfer(
                (*dev).config_endp,
                0x21,
                REQ_SET_IDLE,
                0,
                (*dev).interface_no,
                0,
                core::ptr::null_mut(),
                kbd_idlemode_set,
                arg,
            );
        }
    }
}

/// `ps2kbd_idlemode_set` (upstream done callback): start reports.
extern "C" fn kbd_idlemode_set(result: i32, bytes: i32, arg: *mut c_void) {
    if result != RC_OK {
        unsafe {
            Kprintf(
                b"PS2KBD: Idlemode set error res %d, bytes %d, arg %p\n\0".as_ptr(),
                result,
                bytes,
                arg as *const c_void,
            );
        }
        return;
    }
    unsafe {
        let dev = arg as *mut KbdDev;
        if !dev.is_null() {
            let endp = (*dev).data_endp;
            let packet_size = (*dev).packet_size;
            interrupt_transfer(
                endp,
                core::ptr::addr_of_mut!((*dev).data) as *mut c_void,
                packet_size,
                kbd_data_recv,
                arg,
            );
        }
    }
}

/// `ps2kbd_led_set` (upstream done callback): no-op.
extern "C" fn kbd_led_set(_result: i32, _bytes: i32, _arg: *mut c_void) {}

/// Send SET_REPORT(0x200) with the device LED state.
#[inline(never)]
fn send_leds(dev: *mut KbdDev) {
    unsafe {
        control_transfer(
            (*dev).config_endp,
            0x21,
            REQ_SET_REPORT,
            0x200,
            (*dev).interface_no,
            1,
            core::ptr::addr_of_mut!((*dev).led_status) as *mut c_void,
            kbd_led_set,
            dev as *mut c_void,
        );
    }
}

/// `ps2kbd_build_uniquekeys` (upstream): keys in `new_` not in `old`.
#[inline(never)]
fn build_uniquekeys(res: *mut u8, new_: *const u8, old: *const u8) {
    unsafe {
        let mut loop_res = 0usize;
        let mut loop_new = 0usize;
        while loop_new < MAXKEYS {
            let nk = *new_.add(loop_new);
            if nk != 0 {
                let mut found = false;
                let mut loop_old = 0usize;
                while loop_old < MAXKEYS {
                    if nk == *old.add(loop_old) {
                        found = true;
                        break;
                    }
                    loop_old += 1;
                }
                if !found {
                    *res.add(loop_res) = nk;
                    loop_res += 1;
                }
            }
            loop_new += 1;
        }
    }
}

/// `ps2kbd_repeathandler` (upstream alarm callback): sets the
/// device's repeat event bit and re-arms at the repeat rate.
extern "C" fn repeat_handler(arg: *mut c_void) -> u32 {
    unsafe {
        let dev = arg as *mut KbdDev;
        let d = data();
        iSetEventFlag((*d).eventid, (*dev).eventmask);
        let mut t = SysClock { lo: 0, hi: 0 };
        USec2SysClock((*d).repeatrate.wrapping_mul(1000), &mut t);
        iSetAlarm(&t, repeat_handler, arg);
        t.hi
    }
}

#[inline(never)]
fn map_at(map: *const u8, idx: u8) -> u8 {
    unsafe { *map.add(idx as usize) }
}

/// Append one byte to the line ring (upstream `%=` wrap).
#[inline(never)]
fn ring_push(d: *mut Inner, b: u8) {
    unsafe {
        let p = (*d).line_end as usize;
        *(*d).line_buffer.add(p) = b;
        (*d).line_end = ((*d).line_end + 1) % (*d).line_size;
    }
}

#[inline(never)]
fn temp_pos(d: *mut Inner) -> u32 {
    unsafe {
        if (*d).line_start < (*d).line_end {
            (*d).line_start + (*d).line_size
        } else {
            (*d).line_start
        }
    }
}

/// `ps2kbd_getkeys` (upstream): translate unique keys to the
/// line buffer in normal mode.
#[inline(never)]
fn getkeys(key_mods: u8, led_status: u8, keys: *const u8, dev: *mut KbdDev) {
    unsafe {
        let d = data();
        let tpos = temp_pos(d);
        let keymap = core::ptr::addr_of!((*d).keymap) as *const u8;
        let shiftkeymap = core::ptr::addr_of!((*d).shiftkeymap) as *const u8;
        let keycap = core::ptr::addr_of!((*d).keycap) as *const u8;
        let special = core::ptr::addr_of!((*d).special_keys) as *const u8;
        let control_map = core::ptr::addr_of!((*d).control_map) as *const u8;
        let alt_map = core::ptr::addr_of!((*d).alt_map) as *const u8;
        let mut byte_count: i32 = 0;
        let mut loop_key = 0usize;
        while loop_key < MAXKEYS {
            let curr_key = *keys.add(loop_key);
            let mut c0: u8 = 0;
            let mut c1: u8 = 0;
            if (*d).line_end == tpos.wrapping_sub(1) {
                break;
            }
            if curr_key != 0 {
                if curr_key >= NUMPAD_START && curr_key <= NUMPAD_END {
                    if led_status & LED_NUMLOCK != 0 {
                        let v = map_at(keymap, curr_key);
                        if v != 0 {
                            c0 = v;
                        }
                    } else if map_at(special, curr_key) != 0 {
                        c0 = ESCAPE_KEY;
                        c1 = map_at(special, curr_key);
                    } else if map_at(keymap, curr_key) != b'5' {
                        c0 = map_at(keymap, curr_key);
                    }
                } else if map_at(special, curr_key) != 0 {
                    c0 = ESCAPE_KEY;
                    c1 = map_at(special, curr_key);
                } else if key_mods & MOD_CTRL != 0 {
                    let v = map_at(control_map, curr_key);
                    if v != 0 {
                        c0 = v;
                    }
                } else if key_mods & MOD_ALT != 0 {
                    let v = map_at(alt_map, curr_key);
                    if v != 0 {
                        c0 = v;
                    }
                } else if key_mods & MOD_SHIFT != 0 {
                    if (led_status & LED_CAPSLOCK) != 0 && map_at(keycap, curr_key) != 0 {
                        c0 = map_at(keymap, curr_key);
                    } else {
                        c0 = map_at(shiftkeymap, curr_key);
                    }
                } else if map_at(keymap, curr_key) != 0 {
                    if (led_status & LED_CAPSLOCK) != 0 && map_at(keycap, curr_key) != 0 {
                        c0 = map_at(shiftkeymap, curr_key);
                    } else {
                        c0 = map_at(keymap, curr_key);
                    }
                }
            }
            if c0 == ESCAPE_KEY && c1 != 0 {
                if (*d).line_end != tpos.wrapping_sub(2) {
                    ring_push(d, c0);
                    ring_push(d, c1);
                    byte_count += 2;
                }
                (*dev).repeatkeys[0] = c0;
                (*dev).repeatkeys[1] = c1;
            } else if c0 != 0 {
                ring_push(d, c0);
                byte_count += 1;
                (*dev).repeatkeys[0] = c0;
                (*dev).repeatkeys[1] = 0;
            }
            loop_key += 1;
        }
        if byte_count > 0 {
            let mut t = SysClock { lo: 0, hi: 0 };
            USec2SysClock(REPEATWAIT_MS * 1000, &mut t);
            SetAlarm(&t, repeat_handler, dev as *mut c_void);
        }
        let mut i = 0;
        while i < byte_count {
            SignalSema((*d).buffer_sema);
            i += 1;
        }
    }
}

/// `ps2kbd_getkeys_raw` (upstream): state+usage pairs.
/// Preserves the upstream early return on a full buffer
/// (accumulated bytes are then never signaled by this call).
#[inline(never)]
fn getkeys_raw(new_mods: u8, old_mods: u8, new_: *const u8, old: *const u8) {
    unsafe {
        let d = data();
        let tpos = temp_pos(d);
        let key_mods = new_mods ^ old_mods;
        let key_mods_map = new_mods & key_mods;
        let mut byte_count: i32 = 0;
        let mut loop_key = 0usize;
        while loop_key < 8 {
            let curr_mod: u8 = 1 << loop_key;
            if key_mods & curr_mod != 0 {
                if (*d).line_end == tpos.wrapping_sub(2) {
                    return;
                }
                let curr_key = *KEYMOD_VALUE.as_ptr().add(loop_key);
                if key_mods_map & curr_mod != 0 {
                    ring_push(d, RAWKEY_DOWN);
                } else {
                    ring_push(d, RAWKEY_UP);
                }
                ring_push(d, curr_key);
                byte_count += 2;
            }
            loop_key += 1;
        }
        let mut loop_key = 0usize;
        while loop_key < MAXKEYS {
            if (*d).line_end == tpos.wrapping_sub(2) {
                return;
            }
            let nk = *new_.add(loop_key);
            if nk != 0 {
                ring_push(d, RAWKEY_DOWN);
                ring_push(d, nk);
                byte_count += 2;
            }
            loop_key += 1;
        }
        let mut loop_key = 0usize;
        while loop_key < MAXKEYS {
            if (*d).line_end == tpos.wrapping_sub(2) {
                return;
            }
            let ok = *old.add(loop_key);
            if ok != 0 {
                ring_push(d, RAWKEY_UP);
                ring_push(d, ok);
                byte_count += 2;
            }
            loop_key += 1;
        }
        let mut i = 0;
        while i < byte_count {
            SignalSema((*d).buffer_sema);
            i += 1;
        }
    }
}

/// `ps2kbd_data_recv` (upstream done callback).
extern "C" fn kbd_data_recv(result: i32, bytes: i32, arg: *mut c_void) {
    if result != RC_OK {
        unsafe {
            Kprintf(
                b"PS2KEYBOARD: Data Recv set res %d, bytes %d, arg %p\n\0".as_ptr(),
                result,
                bytes,
                arg as *const c_void,
            );
        }
        return;
    }
    unsafe {
        let dev = arg as *mut KbdDev;
        if dev.is_null() {
            Kprintf(b"PS2KBD: dev == NULL\n\0".as_ptr());
            return;
        }
        let d = data();
        CancelAlarm(repeat_handler, dev as *mut c_void);
        let mut phantom = true;
        let mut loop_ = 0usize;
        while loop_ < MAXKEYS {
            if *(*dev).data.keycodes.as_ptr().add(loop_) != 1 {
                phantom = false;
                break;
            }
            loop_ += 1;
        }
        if !phantom {
            let mut unique_keys = [0u8; MAXKEYS];
            let mut missing_keys = [0u8; MAXKEYS];
            build_uniquekeys(
                unique_keys.as_mut_ptr(),
                (*dev).data.keycodes.as_ptr(),
                (*dev).old_data.keycodes.as_ptr(),
            );
            build_uniquekeys(
                missing_keys.as_mut_ptr(),
                (*dev).old_data.keycodes.as_ptr(),
                (*dev).data.keycodes.as_ptr(),
            );
            if (*d).readmode == READMODE_NORMAL {
                let mut led_status = (*dev).led_status;
                let mut loop_key = 0usize;
                while loop_key < MAXKEYS {
                    let k = *unique_keys.as_ptr().add(loop_key);
                    match k {
                        KEY_NUMLOCK => {
                            led_status ^= LED_NUMLOCK;
                            *unique_keys.as_mut_ptr().add(loop_key) = 0;
                        }
                        KEY_CAPSLOCK => {
                            led_status ^= LED_CAPSLOCK;
                            *unique_keys.as_mut_ptr().add(loop_key) = 0;
                        }
                        KEY_SCRLOCK => {
                            led_status ^= LED_SCRLOCK;
                            *unique_keys.as_mut_ptr().add(loop_key) = 0;
                        }
                        _ => {}
                    }
                    loop_key += 1;
                }
                if led_status != (*dev).led_status {
                    (*dev).led_status = led_status & LED_MASK;
                    send_leds(dev);
                }
                WaitSema((*d).line_sema);
                getkeys(
                    (*dev).data.mod_keys,
                    (*dev).led_status,
                    unique_keys.as_ptr(),
                    dev,
                );
                SignalSema((*d).line_sema);
            } else {
                WaitSema((*d).line_sema);
                getkeys_raw(
                    (*dev).data.mod_keys,
                    (*dev).old_data.mod_keys,
                    unique_keys.as_ptr(),
                    missing_keys.as_ptr(),
                );
                SignalSema((*d).line_sema);
            }
            (*dev).old_data = (*dev).data;
        }
        let endp = (*dev).data_endp;
        let packet_size = (*dev).packet_size;
        interrupt_transfer(
            endp,
            core::ptr::addr_of_mut!((*dev).data) as *mut c_void,
            packet_size,
            kbd_data_recv,
            arg,
        );
    }
}

/// `flushbuffer` (upstream): reset ring + recreate the count sema.
#[inline(never)]
fn flushbuffer() {
    unsafe {
        let d = data();
        (*d).line_start = 0;
        (*d).line_end = 0;
        core::ptr::write_bytes((*d).line_buffer, 0, (*d).line_size as usize);
        DeleteSema((*d).buffer_sema);
        let s = IopSema {
            attr: 0,
            option: 0,
            initial: 0,
            max: (*d).line_size as i32,
        };
        (*d).buffer_sema = CreateSema(&s as *const IopSema as *const c_void);
        if (*d).buffer_sema <= 0 {
            Kprintf(b"PS2KBD: Error creating buffer sema\n\0".as_ptr());
        }
    }
}

/// `ps2kbd_ioctl_setreadmode` (upstream).
#[inline(never)]
fn ioctl_setreadmode(readmode: u32) {
    unsafe {
        let d = data();
        if readmode as i32 == (*d).readmode {
            return;
        }
        if readmode == READMODE_NORMAL as u32 || readmode == READMODE_RAW as u32 {
            let mut dev_loop = 0usize;
            while dev_loop < MAXDEV {
                let dev = *(*d).devices.as_ptr().add(dev_loop);
                CancelAlarm(repeat_handler, dev as *mut c_void);
                dev_loop += 1;
            }
            WaitSema((*d).line_sema);
            (*d).readmode = readmode as i32;
            flushbuffer();
            SignalSema((*d).line_sema);
        }
    }
}

#[inline(never)]
fn set_map(dst: *mut u8, src: *const u8) {
    unsafe {
        WaitSema((*data()).line_sema);
        core::ptr::copy_nonoverlapping(src, dst, 256);
        SignalSema((*data()).line_sema);
    }
}

/// `ps2kbd_ioctl_setleds` (upstream): apply to all devices.
#[inline(never)]
fn ioctl_setleds(mut led_status: u8) {
    unsafe {
        let d = data();
        led_status &= LED_MASK;
        let mut dev_loop = 0usize;
        while dev_loop < MAXDEV {
            let dev = *(*d).devices.as_ptr().add(dev_loop);
            if !dev.is_null() {
                if led_status != (*dev).led_status {
                    (*dev).led_status = led_status & LED_MASK;
                    send_leds(dev);
                }
            }
            dev_loop += 1;
        }
    }
}

/// `ps2kbd_ioctl_resetkeymap` (upstream): restore US defaults.
#[inline(never)]
fn ioctl_resetkeymap() {
    unsafe {
        let d = data();
        WaitSema((*d).line_sema);
        core::ptr::copy_nonoverlapping(
            keymap::US_KEYMAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).keymap) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_SHIFTKEYMAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).shiftkeymap) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_KEYCAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).keycap) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_SPECIAL_KEYS.as_ptr(),
            core::ptr::addr_of_mut!((*d).special_keys) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_CONTROL_MAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).control_map) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_ALT_MAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).alt_map) as *mut u8,
            256,
        );
        SignalSema((*d).line_sema);
    }
}

// --- ioman file device `usbkbd:` (upstream fio_*) ---

extern "C" fn fio_init(_driver: *mut IopDevice) -> i32 {
    0
}
extern "C" fn fio_format(_f: *mut IopFile) -> i32 {
    0
}

extern "C" fn fio_open(_f: *mut IopFile, name: *const u8, _mode: i32) -> i32 {
    unsafe {
        let mut i = 0usize;
        loop {
            let c = *name.add(i);
            let want = *b"dev\0".as_ptr().add(i);
            if c != want {
                return -EPERM;
            }
            if c == 0 {
                return 0;
            }
            i += 1;
        }
    }
}

extern "C" fn fio_read(_f: *mut IopFile, buf: *mut u8, size_in: i32) -> i32 {
    unsafe {
        let d = data();
        let mut size = size_in;
        if (*d).readmode == READMODE_RAW {
            size &= !1;
        }
        let mut ret = PollSema((*d).buffer_sema);
        if ret < 0 {
            if ret == SEMA_ZERO && (*d).blocking == BLOCKING {
                ret = WaitSema((*d).buffer_sema);
                if ret < 0 {
                    return 0;
                }
            } else {
                return 0;
            }
        }
        SignalSema((*d).buffer_sema);
        ret = WaitSema((*d).line_sema);
        if ret < 0 {
            return 0;
        }
        let mut count: i32 = 0;
        while count < size && (*d).line_start != (*d).line_end {
            *buf.add(count as usize) = *(*d).line_buffer.add((*d).line_start as usize);
            (*d).line_start += 1;
            (*d).line_start %= (*d).line_size;
            count += 1;
            PollSema((*d).buffer_sema);
        }
        SignalSema((*d).line_sema);
        count
    }
}

extern "C" fn fio_ioctl(_f: *mut IopFile, cmd: i32, param: *mut c_void) -> i32 {
    unsafe {
        let d = data();
        match cmd {
            IOCTL_SETREADMODE => {
                let v = (param as *mut u32).read_unaligned();
                ioctl_setreadmode(v);
            }
            IOCTL_SETKEYMAP => {
                // kbd_keymap { keymap, shiftkeymap, keycap } contiguous.
                set_map(
                    core::ptr::addr_of_mut!((*d).keymap) as *mut u8,
                    param as *const u8,
                );
                set_map(
                    core::ptr::addr_of_mut!((*d).shiftkeymap) as *mut u8,
                    (param as *const u8).add(256),
                );
                set_map(
                    core::ptr::addr_of_mut!((*d).keycap) as *mut u8,
                    (param as *const u8).add(512),
                );
            }
            IOCTL_SETALTMAP => set_map(
                core::ptr::addr_of_mut!((*d).alt_map) as *mut u8,
                param as *const u8,
            ),
            IOCTL_SETCTRLMAP => set_map(
                core::ptr::addr_of_mut!((*d).control_map) as *mut u8,
                param as *const u8,
            ),
            IOCTL_SETSPECIALMAP => set_map(
                core::ptr::addr_of_mut!((*d).special_keys) as *mut u8,
                param as *const u8,
            ),
            IOCTL_FLUSHBUFFER => {
                WaitSema((*d).line_sema);
                flushbuffer();
                SignalSema((*d).line_sema);
            }
            IOCTL_SETLEDS => {
                ioctl_setleds(*(param as *const u8));
            }
            IOCTL_SETBLOCKMODE => {
                let v = (param as *mut u32).read_unaligned() as i32;
                if v == BLOCKING || v == NONBLOCKING {
                    (*d).blocking = v;
                }
            }
            IOCTL_RESETKEYMAP => ioctl_resetkeymap(),
            IOCTL_SETREPEATRATE => {
                (*d).repeatrate = (param as *mut u32).read_unaligned();
            }
            _ => return -EPERM,
        }
    }
    0
}

extern "C" fn fio_close(_f: *mut IopFile) -> i32 {
    0
}
extern "C" fn dev_ret0(_device: *mut IopDevice) -> i32 {
    0
}
extern "C" fn ret_eio_file(_f: *mut IopFile) -> i32 {
    -EIO
}
extern "C" fn ret_eio_write(_f: *mut IopFile, _ptr: *const u8, _size: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_lseek(_f: *mut IopFile, _pos: i32, _mode: i32) -> i32 {
    -EIO
}
extern "C" fn ret_eio_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    -EIO
}
extern "C" fn ret_eio_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    -EIO
}
extern "C" fn ret_eio_dread(_f: *mut IopFile, _buf: *mut IoDirent) -> i32 {
    -EIO
}

/// Upstream `fio_ops` table (plain ioman, 17 slots).
static FIO_OPS: IopDeviceOps = IopDeviceOps {
    init: fio_init,
    deinit: dev_ret0,
    format: fio_format,
    open: fio_open,
    close: fio_close,
    read: fio_read,
    write: ret_eio_write,
    lseek: ret_eio_lseek,
    ioctl: fio_ioctl,
    remove: ret_eio_str,
    mkdir: ret_eio_str,
    rmdir: ret_eio_str,
    dopen: ret_eio_str,
    dclose: ret_eio_file,
    dread: ret_eio_dread,
    getstat: ret_eio_getstat,
    chstat: ret_eio_chstat,
};

extern "C" fn ret_eio_getstat(_f: *mut IopFile, _name: *const u8, _stat: *mut IoStat) -> i32 {
    -EIO
}
extern "C" fn ret_eio_chstat(
    _f: *mut IopFile,
    _name: *const u8,
    _stat: *mut IoStat,
    _mask: u32,
) -> i32 {
    -EIO
}

/// Upstream `kbd_filedrv`: name "usbkbd", type IOP_DT_CHAR, version 0.
static mut KBD_FILEDRV: IopDevice = IopDevice {
    name: b"usbkbd\0".as_ptr(),
    device_type: IOP_DT_CHAR,
    version: 0,
    desc: b"USB Keyboard FIO driver\0".as_ptr(),
    ops: core::ptr::addr_of!(FIO_OPS),
};

#[inline(never)]
fn kbd_filedrv_ptr() -> *const IopDevice {
    core::hint::black_box(core::ptr::addr_of!(KBD_FILEDRV))
}

/// `sceUsbdLddOps` record (upstream `kbd_driver`).
static mut KBD_DRIVER: LddOps = LddOps {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    name: b"PS2Kbd\0".as_ptr(),
    probe: Some(kbd_probe),
    connect: Some(kbd_connect),
    disconnect: Some(kbd_disconnect),
    reserved1: 0,
    reserved2: 0,
    reserved3: 0,
    reserved4: 0,
    reserved5: 0,
    gp: core::ptr::null_mut(),
};

#[inline(never)]
fn kbd_driver_ptr() -> *mut LddOps {
    core::hint::black_box(core::ptr::addr_of_mut!(KBD_DRIVER))
}

/// `repeat_thread` (upstream): key-repeat queue thread.
extern "C" fn repeat_thread(_arg: *mut c_void) {
    loop {
        unsafe {
            let d = data();
            let mut eventmask: u32 = 0;
            WaitEventFlag((*d).eventid, 0xFFFF_FFFF, 0x01 | 0x10, &mut eventmask);
            let mut dev_loop = 0usize;
            while dev_loop < MAXDEV {
                let dev = *(*d).devices.as_ptr().add(dev_loop);
                if (eventmask & (1 << dev_loop)) != 0 && !dev.is_null() {
                    WaitSema((*d).line_sema);
                    let tpos = temp_pos(d);
                    let rk0 = (*dev).repeatkeys[0];
                    let rk1 = (*dev).repeatkeys[1];
                    if rk0 != 0 && rk1 != 0 {
                        if (*d).line_end != tpos.wrapping_sub(2) {
                            ring_push(d, rk0);
                            ring_push(d, rk1);
                            SignalSema((*d).buffer_sema);
                            SignalSema((*d).buffer_sema);
                        }
                    } else if rk0 != 0 {
                        if (*d).line_end != tpos.wrapping_sub(1) {
                            ring_push(d, rk0);
                            SignalSema((*d).buffer_sema);
                        }
                    }
                    SignalSema((*d).line_sema);
                }
                dev_loop += 1;
            }
        }
    }
}

/// `init_repeatthread` (upstream).
#[inline(never)]
fn init_repeatthread() -> i32 {
    unsafe {
        let d = data();
        let event = IopEvent {
            attr: 0,
            option: 0,
            bits: 0,
        };
        (*d).eventid = CreateEventFlag(&event as *const IopEvent as *const c_void);
        let param = IopThread {
            attr: 0x0200_0000, // TH_C
            option: 0,
            func: repeat_thread as *const c_void,
            stack_size: 0x800,
            priority: 40,
        };
        (*d).repeat_tid = CreateThread(&param as *const IopThread as *mut c_void);
        if (*d).repeat_tid > 0 {
            StartThread((*d).repeat_tid, core::ptr::null_mut());
            return 0;
        }
    }
    1
}

/// `ps2kbd_init` (upstream).
#[inline(never)]
fn ps2kbd_init() -> i32 {
    unsafe {
        let d = data();
        let s1 = IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        (*d).line_sema = CreateSema(&s1 as *const IopSema as *const c_void);
        if (*d).line_sema <= 0 {
            Kprintf(b"PS2KBD: Error creating sema\n\0".as_ptr());
            return 1;
        }
        let s2 = IopSema {
            attr: 0,
            option: 0,
            initial: 0,
            max: DEFLINELEN as i32,
        };
        (*d).buffer_sema = CreateSema(&s2 as *const IopSema as *const c_void);
        if (*d).buffer_sema <= 0 {
            Kprintf(b"PS2KBD: Error creating buffer sema\n\0".as_ptr());
            return 1;
        }
        (*d).line_buffer = AllocSysMemory(0, DEFLINELEN as i32, core::ptr::null_mut()) as *mut u8;
        if (*d).line_buffer.is_null() {
            Kprintf(b"PS2KBD: Error allocating line buffer\n\0".as_ptr());
            return 1;
        }
        (*d).line_start = 0;
        (*d).line_end = 0;
        (*d).line_size = DEFLINELEN;
        core::ptr::write_bytes((*d).line_buffer, 0, DEFLINELEN as usize);

        (*d).devices = [core::ptr::null_mut(); MAXDEV];
        (*d).dev_count = 0;
        (*d).blocking = NONBLOCKING;
        (*d).readmode = READMODE_NORMAL;
        (*d).repeatrate = DEFREPEATRATE;
        core::ptr::copy_nonoverlapping(
            keymap::US_KEYMAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).keymap) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_SHIFTKEYMAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).shiftkeymap) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_KEYCAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).keycap) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_SPECIAL_KEYS.as_ptr(),
            core::ptr::addr_of_mut!((*d).special_keys) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_CONTROL_MAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).control_map) as *mut u8,
            256,
        );
        core::ptr::copy_nonoverlapping(
            keymap::US_ALT_MAP.as_ptr(),
            core::ptr::addr_of_mut!((*d).alt_map) as *mut u8,
            256,
        );

        if AddDrv(kbd_filedrv_ptr() as *const c_void) < 0 {
            Kprintf(b"PS2KBD: Error adding ioman driver\n\0".as_ptr());
            return 1;
        }
        let _ = init_repeatthread();
        if sceUsbdRegisterLdd(kbd_driver_ptr()) != RC_OK {
            Kprintf(b"PS2KBD: Error registering USB devices\n\0".as_ptr());
            return 1;
        }
    }
    0
}

/// Module entry (upstream `_start`): always resident.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    let _ = ps2kbd_init();
    unsafe {
        Kprintf(b"PS2KBD - USB Keyboard Library\n\0".as_ptr());
    }
    MODULE_RESIDENT_END
}
