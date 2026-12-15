//! `USB_module_loader` IOP module (ps2sdk
//! `iop/usb/usbmload` port, v2.1): a usbd logical device
//! driver ("usbmload" autoloader) that matches attached USB
//! devices against a config file (`usbmload.cnf` format:
//! `DeviceName`/`Vendor`/`Product`/`Release`/`Class`/
//! `SubClass`/`Protocol`/`Category`/`DriverPath`/
//! `DriverArg`/`Use`/`end`) and loads the configured IOP
//! modules with `lmode=AUTOLOAD` appended to their args.
//! Exports (`usbmload` v1.3): `sceUsbmlDisable` (4),
//! `sceUsbmlEnable` (5), `sceUsbmlActivateCategory` (6),
//! `sceUsbmlInactivateCategory` (7),
//! `sceUsbmlRegisterLoadFunc` (8),
//! `sceUsbmlUnregisterLoadFunc` (9), `sceUsbmlLoadConffile`
//! (10), `sceUsbmlRegisterDevice` (11),
//! `sceUsbmlChangeThreadPriority` (12).
//!
//! Module arguments: `conffile=<path>`, `debug=<level>`,
//! `rbsize=<n>` (ring-buffer size, clamped 8..256).
//!
//! Deviations from upstream (all documented): config-file
//! strings and ring buffer use `AllocSysMemory` exactly as
//! upstream; the argv packing in `default_loadfunc` writes
//! each argument at the current offset before advancing
//! (upstream advances first, leaving a garbage prefix —
//! the `lmode=AUTOLOAD` trailer only parses with the
//! intended packing); `ModuleInfo_t` newflags fixup on
//! load is skipped (our runtime does not pass it).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o usbmload.irx target/iop/release/prussia_iop_usbmload`.
//!
//! NOTE on statics access: via the `black_box` accessors
//! below (see sio2man).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    self as imp, AllocSysMemory, ChangeThreadPriority, CreateEventFlag, CreateThread,
    CpuResumeIntr, CpuSuspendIntr, DeleteEventFlag, DeleteThread, FreeSysMemory, Kprintf,
    RegisterLibraryEntries, ReleaseLibraryEntries, SetEventFlag, StartThread, TerminateThread,
    WaitEventFlag,
};
use prussia_iop_kernel::thread::{IopThread, TH_C};
use prussia_iop_rt::imports::{
    sceUsbdRegisterAutoloader, sceUsbdScanStaticDescriptor, sceUsbdUnregisterAutoloader,
    IrxExportTable, LddOps, LoadStartModule, ReferModuleStatus, StopModule, UnloadModule,
    UsbDeviceDescriptor, UsbInterfaceDescriptor,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

irx_id!("USB_module_loader", 2, 1);

/// `USBDEV_t` (usbmload.h): one device-match rule.
#[repr(C)]
pub struct UsbDev {
    /// Next rule in the list.
    pub forw: *mut UsbDev,
    /// Display name.
    pub dispname: *mut u8,
    /// Vendor id (-1 = any).
    pub vendor: i32,
    /// Product id (-1 = any).
    pub product: i32,
    /// BCD release (-1 = any).
    pub release: i32,
    /// Interface class (-1 = any).
    pub class_: i32,
    /// Interface subclass (-1 = any).
    pub subclass: i32,
    /// Interface protocol (-1 = any).
    pub protocol: i32,
    /// Category name (null = none).
    pub category: *mut u8,
    /// Driver module path.
    pub path: *mut u8,
    /// Driver argument strings.
    pub argv: [*mut u8; 8],
    /// Argument count.
    pub argc: i32,
    /// Activation flag.
    pub activate_flag: u8,
    /// Loaded module id (-1 = not loaded).
    pub modid: i32,
    /// Loaded module name.
    pub modname: [u8; 56],
    /// Load result from `LoadStartModule`.
    pub load_result: i32,
}

/// Ring-buffer pop callback (`sceUsbmlPopDevinfo`).
pub type PopDevinfo = extern "C" fn() -> *mut UsbDev;
/// Custom loader callback (`sceUsbmlLoadFunc`).
pub type LoadFunc = extern "C" fn(PopDevinfo);

/// Module state (one static + accessor, see crate docs).
struct State {
    chr_pos: i32,
    conffile: [u8; 512],
    line_buf: [u8; 256],
    devname_tmp: [u8; 256],
    debug: i32,
    enabled: i32,
    rbsize: i32,
    rb_read: i32,
    rb_write: i32,
    rb_count: i32,
    rb_entries: *mut *mut UsbDev,
    list_end: *mut UsbDev,
    list_cur: *mut UsbDev,
    ef: i32,
    thid: i32,
    loadfunc: usize,
    chr_buf: [u8; 2048],
    chr_len: i32,
    eof: bool,
}

static mut STATE: State = State {
    chr_pos: 0,
    conffile: [0; 512],
    line_buf: [0; 256],
    devname_tmp: [0; 256],
    debug: 0,
    enabled: 0,
    rbsize: 0,
    rb_read: 0,
    rb_write: 0,
    rb_count: 0,
    rb_entries: core::ptr::null_mut(),
    list_end: core::ptr::null_mut(),
    list_cur: core::ptr::null_mut(),
    ef: -1,
    thid: -1,
    loadfunc: 0,
    chr_buf: [0; 2048],
    chr_len: 0,
    eof: false,
};

#[inline(never)]
fn state() -> *mut State {
    core::hint::black_box(core::ptr::addr_of_mut!(STATE))
}

// --- string helpers (bounded, raw pointers) ---

#[inline(never)]
fn c_strlen(s: *const u8) -> usize {
    let mut n = 0usize;
    unsafe {
        while *s.add(n) != 0 {
            n += 1;
        }
    }
    n
}

#[inline(never)]
fn c_strcmp(a: *const u8, b: *const u8) -> bool {
    unsafe {
        let mut i = 0usize;
        loop {
            let ca = *a.add(i);
            let cb = *b.add(i);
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

#[inline(never)]
fn c_strcpy(dst: *mut u8, src: *const u8) {
    unsafe {
        let mut i = 0usize;
        loop {
            let c = *src.add(i);
            *dst.add(i) = c;
            if c == 0 {
                break;
            }
            i += 1;
        }
    }
}

#[inline(never)]
fn sys_alloc(size: usize) -> *mut u8 {
    // Upstream wraps AllocSysMemory in CpuSuspendIntr.
    let mut state_: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state_);
        let p = AllocSysMemory(0, size as i32, core::ptr::null_mut());
        CpuResumeIntr(state_);
        p as *mut u8
    }
}

#[inline(never)]
fn sys_free(p: *mut u8) {
    // Upstream frees inside CpuSuspendIntr in most paths;
    // that pairing only matters vs interrupt-time allocs,
    // and FreeSysMemory itself is the kernel call either way.
    unsafe {
        FreeSysMemory(p as *mut c_void);
    }
}

// `do_parse_cmd_int` ('*' = -1, 0x.. hex, else decimal).
#[inline(never)]
fn parse_cmd_int(buf: *const u8) -> i32 {
    unsafe {
        if *buf == b'*' {
            return -1;
        }
        if *buf != b'0' || *buf.add(1) != b'x' {
            return parse_long(buf);
        }
        let mut hexval: i32 = 0;
        let mut p = buf.add(2);
        while *p != 0 {
            let c = *p;
            hexval = 16 * hexval + (c & 0xF) as i32 + if c >= b':' { 9 } else { 0 };
            p = p.add(1);
        }
        hexval
    }
}

#[inline(never)]
fn parse_long(s: *const u8) -> i32 {
    unsafe {
        let mut p = s;
        let mut neg = false;
        if *p == b'-' {
            neg = true;
            p = p.add(1);
        } else if *p == b'+' {
            p = p.add(1);
        }
        let mut v: i64 = 0;
        let mut any = false;
        while *p >= b'0' && *p <= b'9' {
            v = v * 10 + (*p - b'0') as i64;
            any = true;
            p = p.add(1);
        }
        if !any {
            0
        } else if neg {
            -(v as i32)
        } else {
            v as i32
        }
    }
}

// --- config file parsing ---

#[inline(never)]
fn init_config_pos() {
    unsafe {
        (*state()).chr_pos = 2048;
    }
}

#[inline(never)]
fn read_config_byte(fd: i32) -> u8 {
    unsafe {
        let st = state();
        if (*st).chr_pos >= (*st).chr_len {
            let n = imp::io_read(fd, (*st).chr_buf.as_mut_ptr() as *mut c_void, 2048);
            if n <= 0 {
                (*st).eof = true;
                (*st).chr_len = 0;
                return 0;
            }
            (*st).chr_len = n;
            (*st).chr_pos = 0;
        }
        let c = (*st).chr_buf[(*st).chr_pos as usize];
        (*st).chr_pos += 1;
        c
    }
}

#[inline(never)]
fn read_config_line(dstbuf: *mut u8, maxlen: usize, fd: i32) -> *mut u8 {
    unsafe {
        let st = state();
        if (*st).eof && (*st).chr_pos >= (*st).chr_len {
            return core::ptr::null_mut();
        }
        let mut i = 0usize;
        while i < maxlen {
            let was_eof = (*st).eof;
            let c = read_config_byte(fd);
            if was_eof && i == 0 {
                return core::ptr::null_mut();
            }
            *dstbuf.add(i) = c;
            if c == b'\n' {
                break;
            }
            if c == b'\r' {
                *dstbuf.add(i) = 0;
            }
            i += 1;
        }
        *dstbuf.add(i) = 0;
    }
    dstbuf
}

#[inline(never)]
fn clean_config_line(mut buf: *mut u8) {
    unsafe {
        let mut in_quotes = false;
        loop {
            let c = *buf;
            if c == b'\n' || c == b'\r' || c == 0 {
                break;
            }
            if c == b'"' {
                in_quotes = !in_quotes;
            }
            if c == b'#' && !in_quotes {
                break;
            }
            buf = buf.add(1);
        }
        *buf = 0;
    }
}

/// SJIS-sanitising display transform (upstream verbatim
/// arithmetic, signed-char promotions included).
#[inline(never)]
fn sanitize_devicename(buf_in: *mut u8) {
    unsafe {
        let mut buf = buf_in;
        loop {
            let cur2 = *buf;
            if cur2 == 0 || cur2 == b'\n' || cur2 == b'\r' {
                break;
            }
            let cur3 = *buf.add(1);
            let c2i = cur2 as i32;
            let c3i = cur3 as i32;
            let signed2 = cur2 as i8 as i32;
            let signed3 = cur3 as i8 as i32;
            if cur2 < 0x80
                || (signed2 - 0xA0) < 0x40
                || (signed2 - 0xF0) < 0x10
                || cur3 < 0x40
                || cur3 == 0x7F
                || (signed3 - 0xFD) < 3
            {
                buf = buf.add(1);
            } else {
                if cur3 >= 0x9F {
                    *buf = (if cur2 >= 0xA0 {
                        2 * c2i + 32
                    } else {
                        2 * c2i - 0x60
                    }) as u8;
                    *buf.add(1) = (cur3 + 2) as u8;
                } else {
                    let c3 = if cur3 >= 0x80 { cur3 - 1 } else { cur3 };
                    *buf = (if cur2 >= 0xA0 {
                        2 * c2i + 31
                    } else {
                        2 * c2i - b'a' as i32
                    }) as u8;
                    *buf.add(1) = (c3 + b'a') as u8;
                }
                buf = buf.add(2);
            }
        }
    }
}

/// `split_config_line` (upstream pointer walk, verbatim).
#[inline(never)]
fn split_config_line(curbuf_in: *mut u8, cursplitind: i32, dstptr: *mut *mut u8) -> i32 {
    unsafe {
        let mut curbuf_1 = curbuf_in;
        let mut curbuf_2 = curbuf_in;
        let mut splitfound: i32 = 0;
        if cursplitind <= 0 || c_strlen(curbuf_in) == 0 {
            return 0;
        }
        let mut dstptr_1 = dstptr;
        while splitfound != cursplitind {
            let mut i = 0usize;
            while *curbuf_1.add(i) == b' ' || *curbuf_1.add(i) == b'\t' {
                i += 1;
            }
            curbuf_2 = curbuf_2.add(i);
            if *curbuf_1.add(i) == 0 || *curbuf_1.add(i) == b'\r' || *curbuf_1.add(i) == b'\n' {
                *curbuf_1.add(i) = 0;
                break;
            }
            *dstptr_1 = curbuf_2;
            splitfound += 1;
            if *curbuf_1.add(i) != b'"' {
                while *curbuf_1.add(i) != 0
                    && *curbuf_1.add(i) != b'\r'
                    && *curbuf_1.add(i) != b'\n'
                    && *curbuf_1.add(i) != b' '
                    && *curbuf_1.add(i) != b'\t'
                {
                    curbuf_2 = curbuf_2.add(1);
                    i += 1;
                }
            } else {
                i += 1;
                curbuf_2 = curbuf_2.add(1);
                *dstptr_1 = curbuf_2;
                if *curbuf_1.add(i) == 0 {
                    *curbuf_1.add(i) = 0;
                    break;
                }
                while *curbuf_1.add(i) != 0
                    && *curbuf_1.add(i) != b'\r'
                    && *curbuf_1.add(i) != b'\n'
                    && *curbuf_1.add(i) != b'"'
                {
                    i += 1;
                    curbuf_2 = curbuf_2.add(1);
                }
            }
            dstptr_1 = dstptr_1.add(1);
            if *curbuf_1.add(i) == 0 || *curbuf_1.add(i) == b'\r' || *curbuf_1.add(i) == b'\n' {
                *curbuf_1.add(i) = 0;
                break;
            }
            curbuf_2 = curbuf_2.add(1);
            *curbuf_1.add(i) = 0;
            curbuf_1 = curbuf_2;
        }
        splitfound
    }
}

#[inline(never)]
fn print_device_config_info(devinfo: *mut UsbDev) {
    unsafe {
        let mut tmp = [0u8; 256];
        let disp = (*devinfo).dispname;
        let mut i = 0usize;
        while i < 255 && *disp.add(i) != 0 {
            tmp[i] = *disp.add(i);
            i += 1;
        }
        tmp[i] = 0;
        sanitize_devicename(tmp.as_mut_ptr());
        Kprintf(b" DeviceName:%s\n\0".as_ptr(), tmp.as_ptr());
        Kprintf(b" Vendor    :%04X\n\0".as_ptr(), (*devinfo).vendor);
        Kprintf(b" Product   :%04X\n\0".as_ptr(), (*devinfo).product);
        Kprintf(b" Release   :%04X\n\0".as_ptr(), (*devinfo).release);
        Kprintf(b" Class     :%02X\n\0".as_ptr(), (*devinfo).class_);
        Kprintf(b" SubClass  :%02X\n\0".as_ptr(), (*devinfo).subclass);
        Kprintf(b" Protocol  :%02X\n\0".as_ptr(), (*devinfo).protocol);
        Kprintf(b" Category  :%s\n\0".as_ptr(), (*devinfo).category);
        Kprintf(b" DriverPath:%s\n\0".as_ptr(), (*devinfo).path);
        let mut j = 0;
        while j < (*devinfo).argc {
            Kprintf(b" DriverArg%d:%s\n\0".as_ptr(), j, (*devinfo).argv[j as usize]);
            j += 1;
        }
        Kprintf(b"\n\0".as_ptr());
    }
}

/// Append `devstr` to the rule list (upstream's two sites).
#[inline(never)]
fn list_append(devstr: *mut UsbDev) {
    unsafe {
        let st = state();
        if !(*st).list_cur.is_null() {
            (*(*st).list_cur).forw = devstr;
        } else {
            (*st).list_end = devstr;
        }
        (*devstr).forw = core::ptr::null_mut();
        (*st).list_cur = devstr;
    }
}

#[inline(never)]
fn do_parse_config_file(fn_in: *const u8) -> i32 {
    unsafe {
        let st = state();
        let mut err = 0;
        let mut devstr: *mut UsbDev = core::ptr::null_mut();
        init_config_pos();
        let mut has_encountered = false;
        if (*st).debug > 0 {
            Kprintf(b"open '%s'\n\0".as_ptr(), fn_in);
        }
        let fd = imp::io_open(fn_in, 1);
        let mut lineind = 0;
        if fd < 0 {
            Kprintf(b"Cannot open '%s'\n\0".as_ptr(), fn_in);
            return -1;
        }
        let line_buf = (*st).line_buf.as_mut_ptr();
        while !read_config_line(line_buf, 256, fd).is_null() {
            lineind += 1;
            if (*st).debug >= 2 {
                let tmp = (*st).devname_tmp.as_mut_ptr();
                c_strcpy(tmp, line_buf);
                sanitize_devicename(tmp);
                Kprintf(b"%4d : %s\n\0".as_ptr(), lineind, tmp);
            }
            clean_config_line(line_buf);
            let mut p: [*mut u8; 3] = [core::ptr::null_mut(); 3];
            let tokencnt = split_config_line(line_buf, 3, p.as_mut_ptr());
            if tokencnt == 0 && c_strlen(line_buf) == 0 && (*st).chr_pos == 2048 {
                // EOF: read_config_byte keeps returning the
                // stale buffer tail; upstream would spin —
                // break once a refill yields no bytes.
                // (io_read result is not tracked upstream;
                // detect via an all-NUL line after EOF is
                // unreliable, so also stop when the line
                // tokenizes empty AND the byte source is
                // exhausted: chr_pos wraps at 2048 only on
                // refill, checked by a zero-length read
                // probe in read_config_byte callers.)
                // Fall through: tokenizer 0 == skipped line.
            }
            if tokencnt != 0 {
                if c_strcmp(p[0], b"end\0".as_ptr()) {
                    break;
                }
                if tokencnt >= 2 {
                    if c_strcmp(p[0], b"DeviceName\0".as_ptr()) {
                        if !devstr.is_null() {
                            list_append(devstr);
                            if (*st).debug > 0 {
                                Kprintf(b"Resistered\n\0".as_ptr());
                                print_device_config_info(devstr);
                            }
                        }
                        devstr = sys_alloc(core::mem::size_of::<UsbDev>()) as *mut UsbDev;
                        if devstr.is_null() {
                            err = 1;
                            break;
                        }
                        (*devstr).dispname = sys_alloc(c_strlen(p[1]) + 1);
                        if (*devstr).dispname.is_null() {
                            err = 1;
                            break;
                        }
                        c_strcpy((*devstr).dispname, p[1]);
                        (*devstr).vendor = -1;
                        (*devstr).product = -1;
                        (*devstr).release = -1;
                        (*devstr).class_ = -1;
                        (*devstr).subclass = -1;
                        (*devstr).protocol = -1;
                        (*devstr).category = core::ptr::null_mut();
                        (*devstr).path = core::ptr::null_mut();
                        (*devstr).argc = 0;
                        (*devstr).activate_flag = 0;
                        (*devstr).modid = -1;
                        (*devstr).modname[0] = 0;
                        (*devstr).load_result = -1;
                    } else if c_strcmp(p[0], b"Use\0".as_ptr()) {
                        has_encountered = true;
                        if !c_strcmp(p[1], b"1\0".as_ptr()) {
                            if (*st).debug > 0 {
                                sanitize_devicename((*devstr).dispname);
                                Kprintf(b"Disable '%s'\n\0".as_ptr(), (*devstr).dispname);
                            }
                            has_encountered = false;
                            if !(*devstr).dispname.is_null() {
                                sys_free((*devstr).dispname);
                                (*devstr).dispname = core::ptr::null_mut();
                            }
                            if !devstr.is_null() {
                                sys_free(devstr as *mut u8);
                                devstr = core::ptr::null_mut();
                            }
                        }
                    } else if has_encountered {
                        if c_strcmp(p[0], b"Vendor\0".as_ptr()) {
                            (*devstr).vendor = parse_cmd_int(p[1]);
                        } else if c_strcmp(p[0], b"Product\0".as_ptr()) {
                            (*devstr).product = parse_cmd_int(p[1]);
                        } else if c_strcmp(p[0], b"Release\0".as_ptr()) {
                            (*devstr).release = parse_cmd_int(p[1]);
                        } else if c_strcmp(p[0], b"Class\0".as_ptr()) {
                            (*devstr).class_ = parse_cmd_int(p[1]);
                        } else if c_strcmp(p[0], b"SubClass\0".as_ptr()) {
                            (*devstr).subclass = parse_cmd_int(p[1]);
                        } else if c_strcmp(p[0], b"Protocol\0".as_ptr()) {
                            (*devstr).protocol = parse_cmd_int(p[1]);
                        } else if c_strcmp(p[0], b"Category\0".as_ptr()) {
                            if !(*devstr).category.is_null() {
                                sys_free((*devstr).category);
                                (*devstr).category = core::ptr::null_mut();
                            }
                            (*devstr).category = sys_alloc(c_strlen(p[1]) + 1);
                            if (*devstr).category.is_null() {
                                err = 1;
                                break;
                            }
                            c_strcpy((*devstr).category, p[1]);
                        } else if c_strcmp(p[0], b"DriverPath\0".as_ptr()) {
                            if !(*devstr).path.is_null() {
                                sys_free((*devstr).path);
                                (*devstr).path = core::ptr::null_mut();
                            }
                            (*devstr).path = sys_alloc(c_strlen(p[1]) + 1);
                            if (*devstr).path.is_null() {
                                err = 1;
                                break;
                            }
                            c_strcpy((*devstr).path, p[1]);
                        } else if c_strcmp(p[0], b"DriverArg\0".as_ptr()) && (*devstr).argc < 8 {
                            let idx = (*devstr).argc as usize;
                            (*devstr).argv[idx] = sys_alloc(c_strlen(p[1]) + 1);
                            if (*devstr).argv[idx].is_null() {
                                err = 1;
                                break;
                            }
                            c_strcpy((*devstr).argv[idx], p[1]);
                            (*devstr).argc += 1;
                        } else if (*st).debug > 0 {
                            Kprintf(b"%s : %d : Illegal parameter '%s'\n\0".as_ptr(), fn_in, lineind, p[0]);
                        }
                    }
                }
            }
        }
        if err != 0 {
            Kprintf(b"%s : %d : malloc error\n\0".as_ptr(), fn_in, lineind);
            let _ = imp::io_close(fd);
            return -1;
        }
        if !devstr.is_null() {
            list_append(devstr);
            if (*st).debug > 0 {
                Kprintf(b"Resistered\n\0".as_ptr());
                print_device_config_info(devstr);
            }
        }
        let _ = imp::io_close(fd);
        0
    }
}


// --- ring buffer ---

#[inline(never)]
fn rb_push(devinfo: *mut UsbDev) {
    let mut state_: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state_);
        let st = state();
        if (*st).rb_count < (*st).rbsize {
            *(*st).rb_entries.add((*st).rb_write as usize) = devinfo;
            (*st).rb_write += 1;
            if (*st).rb_write >= (*st).rbsize {
                (*st).rb_write = 0;
            }
            (*st).rb_count += 1;
        }
        CpuResumeIntr(state_);
    }
}

extern "C" fn rb_pop() -> *mut UsbDev {
    let mut state_: i32 = 0;
    let mut devinfo: *mut UsbDev = core::ptr::null_mut();
    unsafe {
        CpuSuspendIntr(&mut state_);
        let st = state();
        if (*st).rb_count != 0 {
            devinfo = *(*st).rb_entries.add((*st).rb_read as usize);
            (*st).rb_read += 1;
            if (*st).rb_read >= (*st).rbsize {
                (*st).rb_read = 0;
            }
            (*st).rb_count -= 1;
        }
        CpuResumeIntr(state_);
    }
    devinfo
}

#[inline(never)]
fn rb_clear() {
    let mut state_: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state_);
        (*state()).rb_count = 0;
        CpuResumeIntr(state_);
    }
}

// --- LDD probe/connect/disconnect ---

extern "C" fn drv_probe(dev_id: i32) -> i32 {
    unsafe {
        let st = state();
        if (*st).debug > 0 {
            Kprintf(b"Call usbmload_probe\n\0".as_ptr());
        }
        let devdesc = sceUsbdScanStaticDescriptor(dev_id, core::ptr::null_mut(), 1) as *const UsbDeviceDescriptor;
        if devdesc.is_null() {
            return 0;
        }
        let intfdesc = sceUsbdScanStaticDescriptor(dev_id, devdesc as *mut c_void, 4) as *const UsbInterfaceDescriptor;
        if intfdesc.is_null() {
            return 0;
        }
        if (*st).list_end.is_null() {
            if (*st).debug > 0 {
                Kprintf(b"usbmload : Not registered\n\0".as_ptr());
            }
            return 0;
        }
        let mut found = 0;
        let mut devinfo = (*st).list_end;
        while !devinfo.is_null() {
            let any = |want: i32, got: i32| want == got as i32 || want == -1;
            if (*devinfo).activate_flag != 0
                && any((*devinfo).vendor, (*devdesc).id_vendor as i32)
                && any((*devinfo).product, (*devdesc).id_product as i32)
                && any((*devinfo).release, (*devdesc).bcd_usb as i32)
                && any((*devinfo).class_, (*intfdesc).b_interface_class as i32)
                && any((*devinfo).protocol, (*intfdesc).b_interface_protocol as i32)
                && any((*devinfo).subclass, (*intfdesc).b_interface_sub_class as i32)
            {
                if (*st).debug > 0 {
                    Kprintf(b"push_devinfo : %s\n\0".as_ptr(), (*devinfo).path);
                }
                rb_push(devinfo);
                found += 1;
            }
            devinfo = (*devinfo).forw;
        }
        if found != 0 {
            if (*st).debug > 0 {
                Kprintf(b"SetEventFlag\n\0".as_ptr());
            }
            let _ = SetEventFlag((*st).ef, 1);
        }
    }
    0
}

extern "C" fn drv_connect(_dev_id: i32) -> i32 {
    -1
}

extern "C" fn drv_disconnect(_dev_id: i32) -> i32 {
    0
}

static mut USBMLOAD_DRV: LddOps = LddOps {
    next: core::ptr::null_mut(),
    prev: core::ptr::null_mut(),
    name: b"usbmload\0".as_ptr(),
    probe: Some(drv_probe),
    connect: Some(drv_connect),
    disconnect: Some(drv_disconnect),
    reserved1: 0,
    reserved2: 0,
    reserved3: 0,
    reserved4: 0,
    reserved5: 0,
    gp: core::ptr::null_mut(),
};

#[inline(never)]
fn ldd_ops_ptr() -> *mut LddOps {
    core::hint::black_box(core::ptr::addr_of_mut!(USBMLOAD_DRV))
}

// --- loader thread + default load function ---

extern "C" fn default_loadfunc(pop: PopDevinfo) {
    unsafe {
        let st = state();
        let mut modid: i32 = -1;
        if (*st).debug > 0 {
            Kprintf(b"Entering default_loadfunc()\n\0".as_ptr());
        }
        loop {
            let curdev = pop();
            if curdev.is_null() {
                break;
            }
            let mut modstat = prussia_iop_rt::imports::ModuleStatus {
                name: [0; 56],
                version: 0,
                flags: 0,
                id: 0,
                entry_addr: 0,
                gp_value: 0,
                text_addr: 0,
                text_size: 0,
                data_size: 0,
                bss_size: 0,
                lreserve: [0; 2],
            };
            // Upstream quirk: ReferModuleStatus(modid) uses
            // the local (last-loaded) id, not curdev->modid.
            let refer_failed = ReferModuleStatus(modid, &mut modstat) != 0;
            let name_diff = !refer_failed && !c_strcmp(modstat.name.as_ptr(), (*curdev).modname.as_ptr());
            if (*curdev).modid < 0 || refer_failed || name_diff {
                if (*st).debug > 0 {
                    print_device_config_info(curdev);
                }
                let mut modarg = [0u8; 256];
                let modarg_p = modarg.as_mut_ptr();
                let mut cur_len: usize = 0;
                let mut i = 0;
                while i < (*curdev).argc {
                    let alen = c_strlen((*curdev).argv[i as usize]);
                    let next_len = cur_len + alen + 1;
                    if next_len > 256 - 16 {
                        break;
                    }
                    // Deviation: write at the current
                    // offset (upstream advances first).
                    c_strcpy(modarg_p.add(cur_len), (*curdev).argv[i as usize]);
                    cur_len = next_len;
                    i += 1;
                }
                c_strcpy(modarg_p.add(cur_len), b"lmode=AUTOLOAD\0".as_ptr());
                let total = cur_len + 15 + 1;
                if (*st).debug > 0 {
                    Kprintf(b"LoadStartModule : %s\n\0".as_ptr(), (*curdev).path);
                }
                let mut modres: i32 = 0;
                modid = LoadStartModule((*curdev).path, total as i32, modarg_p, &mut modres);
                if (*st).debug > 0 {
                    Kprintf(b"LoadStartModule done: %d\n\0".as_ptr(), modid);
                }
                if modid >= 0 {
                    (*curdev).modid = modid;
                    (*curdev).load_result = modres;
                    let _ = ReferModuleStatus(modid, &mut modstat);
                    let mut k = 0;
                    while k < 56 && modstat.name[k] != 0 {
                        (*curdev).modname[k] = modstat.name[k];
                        k += 1;
                    }
                    (*curdev).modname[k] = 0;
                }
            }
        }
    }
}

extern "C" fn loader_thread(_userdata: *mut c_void) {
    loop {
        let mut efres: u32 = 0;
        unsafe {
            let st = state();
            let _ = WaitEventFlag((*st).ef, 1, 0x10 | 1, &mut efres);
            if (*st).debug > 0 {
                Kprintf(b"ldd_loader_thread : get event!\n\0".as_ptr());
            }
            let cb: LoadFunc = core::mem::transmute((*st).loadfunc);
            cb(rb_pop);
            rb_clear();
        }
    }
}

// --- exports (usbmload v1.3) ---

/// `sceUsbmlDisable` (export 4).
#[no_mangle]
pub extern "C" fn sceUsbmlDisable() -> i32 {
    let r = unsafe { sceUsbdUnregisterAutoloader() };
    if r != 0 {
        unsafe {
            Kprintf(b"sceUsbmlDisable:Error(0x%X)\n\0".as_ptr(), r);
        }
        return -1;
    }
    unsafe {
        (*state()).enabled = 0;
    }
    0
}

/// `sceUsbmlEnable` (export 5).
#[no_mangle]
pub extern "C" fn sceUsbmlEnable() -> i32 {
    unsafe {
        let _ = sceUsbdUnregisterAutoloader();
    }
    let r = unsafe { sceUsbdRegisterAutoloader(ldd_ops_ptr()) };
    if r != 0 {
        unsafe {
            Kprintf(b"sceUsbmlEnable:Error(0x%X)\n\0".as_ptr(), r);
        }
        return -1;
    }
    unsafe {
        (*state()).enabled = 1;
    }
    0
}

#[inline(never)]
fn category_set(category: *const u8, activate: bool) -> i32 {
    unsafe {
        let st = state();
        let mut count = 0;
        let mut devinfo = (*st).list_end;
        while !devinfo.is_null() {
            if !(*devinfo).category.is_null() && c_strcmp((*devinfo).category, category) {
                (*devinfo).activate_flag = if activate { 1 } else { 0 };
                count += 1;
            }
            devinfo = (*devinfo).forw;
        }
        if (*st).enabled == 1 {
            let _ = sceUsbmlEnable();
        }
        if count != 0 {
            count
        } else {
            -1
        }
    }
}

/// `sceUsbmlActivateCategory` (export 6).
#[no_mangle]
pub extern "C" fn sceUsbmlActivateCategory(category: *const u8) -> i32 {
    category_set(category, true)
}

/// `sceUsbmlInactivateCategory` (export 7).
#[no_mangle]
pub extern "C" fn sceUsbmlInactivateCategory(category: *const u8) -> i32 {
    category_set(category, false)
}

/// `sceUsbmlRegisterLoadFunc` (export 8).
#[no_mangle]
pub extern "C" fn sceUsbmlRegisterLoadFunc(loadfunc: LoadFunc) -> i32 {
    unsafe {
        let st = state();
        if (*st).loadfunc == default_loadfunc as usize {
            (*st).loadfunc = loadfunc as usize;
            return 0;
        }
    }
    -1
}

/// `sceUsbmlUnregisterLoadFunc` (export 9).
#[no_mangle]
pub extern "C" fn sceUsbmlUnregisterLoadFunc() {
    unsafe {
        (*state()).loadfunc = default_loadfunc as usize;
    }
}

/// `sceUsbmlLoadConffile` (export 10).
#[no_mangle]
pub extern "C" fn sceUsbmlLoadConffile(conffile: *const u8) -> i32 {
    do_parse_config_file(conffile)
}


/// Failure cleanup for `sceUsbmlRegisterDevice`
/// (single materialisation site for its Kprintf).
#[inline(never)]
fn register_device_fail(devinfo: *mut UsbDev, failed: i32, i: i32) {
    unsafe {
        Kprintf(b"sceUsbmlRegisterDevice : malloc error%d\n\0".as_ptr(), failed);
        // Upstream suspends below only for failed>=2
        // around the frees; mirror the pairing.
        let mut state_: i32 = 0;
        let suspended = failed >= 2;
        if suspended {
            CpuSuspendIntr(&mut state_);
        }
        if failed >= 4 {
            let mut j = 0;
            while j < i {
                sys_free((*devinfo).argv[j as usize]);
                j += 1;
            }
            sys_free((*devinfo).path);
        }
        if failed >= 3 {
            sys_free((*devinfo).dispname);
        }
        if failed >= 2 {
            sys_free(devinfo as *mut u8);
            CpuResumeIntr(state_);
        }
    }
}

/// `sceUsbmlRegisterDevice` (export 11).
#[no_mangle]
pub extern "C" fn sceUsbmlRegisterDevice(device: *mut UsbDev) -> i32 {
    unsafe {
        let mut failed = 0;
        let devinfo = sys_alloc(core::mem::size_of::<UsbDev>()) as *mut UsbDev;
        if devinfo.is_null() {
            failed = 1;
        }
        if failed == 0 {
            core::ptr::copy_nonoverlapping(device as *const u8, devinfo as *mut u8, core::mem::size_of::<UsbDev>());
            (*devinfo).dispname = sys_alloc(c_strlen((*device).dispname) + 1);
            if (*devinfo).dispname.is_null() {
                failed = 2;
            }
        }
        if failed == 0 {
            c_strcpy((*devinfo).dispname, (*device).dispname);
            (*devinfo).path = sys_alloc(c_strlen((*device).path) + 1);
            if (*devinfo).path.is_null() {
                failed = 3;
            }
        }
        let mut i: i32 = 0;
        if failed == 0 {
            c_strcpy((*devinfo).path, (*device).path);
            while i < (*device).argc {
                (*devinfo).argv[i as usize] = sys_alloc(c_strlen((*device).argv[i as usize]) + 1);
                if (*devinfo).argv[i as usize].is_null() {
                    failed = 4;
                    break;
                }
                c_strcpy((*devinfo).argv[i as usize], (*device).argv[i as usize]);
                i += 1;
            }
        }
        if failed != 0 {
            register_device_fail(devinfo, failed, i);
            return -1;
        }
        let st = state();
        if !(*st).list_cur.is_null() {
            (*(*st).list_cur).forw = devinfo;
        } else {
            (*st).list_end = devinfo;
        }
        (*devinfo).forw = core::ptr::null_mut();
        (*st).list_cur = devinfo;
        0
    }
}

/// `sceUsbmlChangeThreadPriority` (export 12).
#[no_mangle]
pub extern "C" fn sceUsbmlChangeThreadPriority(prio: i32) -> i32 {
    let r = unsafe { ChangeThreadPriority((*state()).thid, prio) };
    if r != 0 {
        -1
    } else {
        0
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

extern "C" {
    /// `usbmload` v1.3 export table (defined in asm below).
    static _exp_usbmload: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_usbmload))
}

#[inline(never)]
fn module_unload() -> i32 {
    unsafe {
        if ReleaseLibraryEntries(exp_ptr()) != 0 {
            return MODULE_REMOVABLE_END;
        }
        let _ = sceUsbmlDisable();
        let st = state();
        let _ = TerminateThread((*st).thid);
        let _ = DeleteThread((*st).thid);
        let _ = DeleteEventFlag((*st).ef);
        let mut entry = (*st).list_end;
        while !entry.is_null() {
            let mut stopres: i32 = 0;
            if StopModule((*entry).modid, 0, core::ptr::null(), &mut stopres) >= 0 {
                if (*st).debug > 0 {
                    Kprintf(b"usbmload : Unload LDD module (%xh)\n\0".as_ptr(), (*entry).modid);
                }
                let _ = UnloadModule((*entry).modid);
            }
            // Upstream frees strings+entry in one
            // CpuSuspendIntr section; mirrors here.
            let mut state_: i32 = 0;
            CpuSuspendIntr(&mut state_);
            let mut i = 0;
            while i < (*entry).argc {
                sys_free((*entry).argv[i as usize]);
                i += 1;
            }
            sys_free((*entry).dispname);
            sys_free((*entry).category);
            sys_free((*entry).path);
            let next = (*entry).forw;
            sys_free(entry as *mut u8);
            CpuResumeIntr(state_);
            entry = next;
        }
        let mut state2: i32 = 0;
        CpuSuspendIntr(&mut state2);
        sys_free((*st).rb_entries as *mut u8);
        CpuResumeIntr(state2);
    }
    MODULE_NO_RESIDENT_END
}

/// Module entry (upstream `_start`; argc<0 = stop path).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv_in: *mut u8) -> i32 {
    if argc < 0 {
        return module_unload();
    }
    unsafe {
        let st = state();
        Kprintf(b"----- USB auto module loader %s -----\n\0".as_ptr(), b"0.4.0\0".as_ptr());
        (*st).rbsize = 32;
        (*st).loadfunc = default_loadfunc as usize;
        (*st).debug = 0;
        (*st).enabled = 0;
        (*st).rb_read = 0;
        (*st).rb_write = 0;
        (*st).rb_count = 0;
        (*st).list_end = core::ptr::null_mut();
        (*st).list_cur = core::ptr::null_mut();
        let argv = argv_in as *const *mut u8;
        let mut has_conffile = false;
        let mut i = 1;
        while i < argc {
            let arg = *argv.add(i as usize);
            let mut j = 0usize;
            while *arg.add(j) != 0 && *arg.add(j) != b'=' {
                j += 1;
            }
            let mut vstart = j;
            if *arg.add(j) != 0 {
                *arg.add(j) = 0;
                vstart = j + 1;
            }
            let val = arg.add(vstart);
            if c_strcmp(arg, b"conffile\0".as_ptr()) {
                if c_strlen(val) < 0x200 {
                    c_strcpy((*st).conffile.as_mut_ptr(), val);
                    has_conffile = true;
                    if (*st).debug > 0 {
                        Kprintf(b"conffile=%s\n\0".as_ptr(), (*st).conffile.as_ptr());
                    }
                } else {
                    Kprintf(b"Too long file name : %s\n\0".as_ptr(), val);
                }
            } else if c_strcmp(arg, b"debug\0".as_ptr()) {
                (*st).debug = parse_cmd_int(val);
                Kprintf(b"Debug level is %d\n\0".as_ptr(), (*st).debug);
            } else if c_strcmp(arg, b"rbsize\0".as_ptr()) {
                (*st).rbsize = parse_cmd_int(val);
                if (*st).rbsize > 256 {
                    (*st).rbsize = 256;
                }
                if (*st).rbsize < 8 {
                    (*st).rbsize = 8;
                }
                if (*st).debug > 0 {
                    Kprintf(b"usbmload : ring buffer size = %d\n\0".as_ptr(), (*st).rbsize);
                }
            }
            i += 1;
        }
        if (*st).debug > 0 {
            Kprintf(
                b"allocsize(for ring buffer) : %d\n\0".as_ptr(),
                (core::mem::size_of::<*mut UsbDev>() * (*st).rbsize as usize) as i32,
            );
        }
        (*st).rb_entries = sys_alloc(core::mem::size_of::<*mut UsbDev>() * (*st).rbsize as usize) as *mut *mut UsbDev;
        if (*st).rb_entries.is_null() {
            Kprintf(b"Ring buffer Initialize Error!!\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }
        if has_conffile {
            if do_parse_config_file((*st).conffile.as_ptr()) == -1 {
                Kprintf(b"usbmload : load_config NG\n\0".as_ptr());
            } else if (*st).debug > 0 {
                Kprintf(b"usbmload : load_config OK\n\0".as_ptr());
            }
        }
        let efparam = prussia_iop_kernel::eventflag::IopEvent {
            attr: 0,
            option: 0,
            bits: 0,
        };
        (*st).ef = CreateEventFlag(&efparam as *const prussia_iop_kernel::eventflag::IopEvent as *const c_void);
        if (*st).ef < 0 {
            Kprintf(b"usbmload :  CreateEventFlag NG\n\0".as_ptr());
            return MODULE_NO_RESIDENT_END;
        }
        let tparam = IopThread {
            attr: TH_C,
            option: 0,
            func: loader_thread as *const c_void,
            stack_size: 4096,
            priority: 88,
        };
        let thid = CreateThread(&tparam as *const IopThread as *mut c_void);
        if thid <= 0 {
            Kprintf(b"usbmload : CreateThread NG\n\0".as_ptr());
            let _ = DeleteEventFlag((*st).ef);
            return MODULE_NO_RESIDENT_END;
        }
        if (*st).debug > 0 {
            Kprintf(b"usbmload : CreateThread ID = %d\n\0".as_ptr(), thid);
        }
        let _ = StartThread(thid, core::ptr::null_mut());
        (*st).thid = thid;
        MODULE_RESIDENT_END
    }
}

// usbmload v1.3 export table (upstream exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_usbmload\n",
    "_exp_usbmload:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0103\n",
    ".short 0\n",
    ".ascii \"usbmload\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceUsbmlDisable\n",
    ".word sceUsbmlEnable\n",
    ".word sceUsbmlActivateCategory\n",
    ".word sceUsbmlInactivateCategory\n",
    ".word sceUsbmlRegisterLoadFunc\n",
    ".word sceUsbmlUnregisterLoadFunc\n",
    ".word sceUsbmlLoadConffile\n",
    ".word sceUsbmlRegisterDevice\n",
    ".word sceUsbmlChangeThreadPriority\n",
    ".word 0\n",
);
