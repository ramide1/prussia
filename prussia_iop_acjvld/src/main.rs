//! `acjvld` IOP module (ps2sdk `iop/arcade/acjvld` port, v1.1): arcade
//! JV loader. Opens a JV image (with `prog`-relative path fallbacks),
//! copies it 16-bit-word by 16-bit-word into the JV window at
//! 0xB2400000 and returns upstream's packed status (`4 * ret + 1` for
//! errors, 1 on success). No export table: upstream defines
//! `acJvLoader` as `_start`.
//!
//! Transliteration of `jvld.c` (AFL 2.0, ps2dev). Arcade hardware does
//! not exist in this environment: evidence is build + PCSX2 load.
//!
//! Deviations: libc string helpers are local byte loops; the static
//! buffers live in one `State` struct behind a `black_box` accessor
//! (srxfixup IRX1).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use prussia_iop_kernel::imports::{io_close, io_lseek, io_open, io_read};
use prussia_iop_rt::irx_id;

irx_id!("acjvld", 1, 1);

/// `jvld_strop_t`.
type JvldStrop = extern "C" fn(name: *mut u8) -> *mut u8;

struct State {
    ops_8: [JvldStrop; 2],
    buf_13: [u8; 8192],
}

static mut STATE: State = State {
    ops_8: [jvld_path, jvld_basename],
    buf_13: [0; 8192],
};

#[inline(never)]
fn st() -> *mut State {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(STATE)) }
}

fn memcpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        unsafe {
            *dst.add(i) = *src.add(i);
        }
        i += 1;
    }
}

fn strcpy(dst: *mut u8, src: *const u8) {
    let mut i = 0;
    loop {
        unsafe {
            let c = *src.add(i);
            *dst.add(i) = c;
            if c == 0 {
                break;
            }
        }
        i += 1;
    }
}

fn strchr(s: *const u8, c: u8) -> *mut u8 {
    let mut p = s;
    loop {
        unsafe {
            if *p == c {
                return p as *mut u8;
            }
            if *p == 0 {
                return core::ptr::null_mut();
            }
        }
        p = unsafe { p.add(1) };
    }
}

fn strrchr(s: *const u8, c: u8) -> *mut u8 {
    let mut last: *mut u8 = core::ptr::null_mut();
    let mut p = s;
    loop {
        unsafe {
            if *p == c {
                last = p as *mut u8;
            }
            if *p == 0 {
                return last;
            }
        }
        p = unsafe { p.add(1) };
    }
}

/// `jvld_path`.
extern "C" fn jvld_path(name: *mut u8) -> *mut u8 {
    let s = strchr(name, b':');
    if s.is_null() {
        return name;
    }
    unsafe { s.add(1) }
}

/// `jvld_basename`.
extern "C" fn jvld_basename(name: *mut u8) -> *mut u8 {
    let s = strchr(name, b':');
    if s.is_null() {
        return name;
    }
    let s3 = unsafe { s.add(1) };
    let s4 = strrchr(s3, b'/');
    if s4.is_null() {
        let s6 = strrchr(s3, b'\\');
        if s6.is_null() {
            return s3;
        }
        unsafe { s6.add(1) }
    } else {
        unsafe { s4.add(1) }
    }
}

/// `int acJvLoader(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        let prog = if argv.is_null() { core::ptr::null_mut() } else { *argv };
        if argc < 2 {
            let ret = -22;
            return 4 * ret + 1;
        }
        let name = *argv.add(1);
        let mut fd: i32;
        if jvld_path(name) == name {
            fd = -6;
        } else {
            fd = io_open(name, 1);
            if fd < 0 && !prog.is_null() {
                let mut index = 0;
                while (index as u32) < 2 {
                    let op = (*st()).ops_8[index];
                    let v9 = op(prog);
                    if v9 != prog {
                        let buf = (*st()).buf_13.as_mut_ptr();
                        let n = v9.offset_from(prog) as usize;
                        memcpy(buf, prog, n);
                        strcpy(buf.add(n), op(name));
                        fd = io_open(buf, 1);
                        if fd >= 0 {
                            break;
                        }
                    }
                    index += 1;
                }
            }
        }
        let mut ret: i32;
        if fd < 0 {
            prussia_iop_rt::imports::printf(b"acjvld:open: error %d\n\0".as_ptr(), fd);
            ret = fd;
        } else {
            core::ptr::write_volatile(0xB241_6000 as *mut u16, 0);
            let mut dst = 0xB240_0000 as *mut u16;
            let mut sent = 0;
            let mut c448: i32 = 0;
            loop {
                c448 = io_read(fd, (*st()).buf_13.as_mut_ptr() as *mut core::ffi::c_void, 0x2000);
                if c448 <= 0 {
                    break;
                }
                let mut ptr = (*st()).buf_13.as_ptr();
                sent += c448;
                let mut ret_v15 = c448 - 1;
                while ret_v15 >= 0 {
                    ret_v15 -= 1;
                    core::ptr::write_volatile(dst, *ptr as u16);
                    dst = dst.add(1);
                    ptr = ptr.add(1);
                }
            }
            if sent != io_lseek(fd, 0, 2) {
                ret = -5;
            } else {
                ret = sent;
                if sent == 0 {
                    ret = -8;
                }
            }
            io_close(fd);
        }
        if ret >= 0 {
            1
        } else {
            4 * ret + 1
        }
    }
}