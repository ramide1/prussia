//! `acfpgald` IOP module (ps2sdk `iop/arcade/acfpgald` port, v1.1):
//! arcade FPGA loader. Opens an FPGA bitstream (with `prog`-relative
//! path fallbacks), waits on the C448 status register, shifts the
//! bitstream into the FPGA configuration registers and reports the
//! result. No export table: upstream defines `acFpgaLoader` as `_start`.
//!
//! Transliteration of `fpgald.c` (AFL 2.0, ps2dev). The path helpers
//! (`strchr` on ':' then the part after it, basename after '/' or '\\')
//! and the bit-shifting loop are preserved instruction by instruction.
//! Arcade hardware does not exist in this environment: evidence is
//! build + PCSX2 load.
//!
//! Deviations: libc `strchr`/`strrchr`/`memcpy`/`strcpy` are local
//! byte helpers; the static buffers live in one `State` struct behind a
//! `black_box` accessor (srxfixup IRX1).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{io_close, io_open, io_read, DelayThread};
use prussia_iop_rt::irx_id;

irx_id!("acfpgald", 1, 1);

/// `acC448Reg` (volatile 16-bit register).
type AcC448Reg = *mut u16;

/// `fpga_strop_t`.
type FpgaStrop = extern "C" fn(name: *mut u8) -> *mut u8;

struct State {
    ops_12: [FpgaStrop; 2],
    buf_17: [u8; 8192],
}

static mut STATE: State = State {
    ops_12: [fpgald_path, fpgald_basename],
    buf_17: [0; 8192],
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

/// `fpgald_wait`.
fn fpgald_wait(c448: AcC448Reg, mut flag: u32, verbose: i32) -> i32 {
    let mut errors = 0;
    let mut fbit: u32 = 32;
    while fbit != 0 {
        if flag == 0 {
            break;
        }
        let mut count: i32 = 0xFFFF;
        if flag & fbit != 0 {
            flag ^= fbit;
            while count >= 0 {
                let sr = unsafe { ((core::ptr::read_volatile(c448.add(0x3800)) & 0xFF00) >> 8) as u32 };
                if sr & fbit != 0 {
                    break;
                }
                count -= 1;
            }
            if count < 0 && verbose != 0 {
                let sr = unsafe { ((core::ptr::read_volatile(c448.add(0x3800)) & 0xFF00) >> 8) as u32 };
                unsafe {
                    prussia_iop_rt::imports::printf(
                        b"acfpgald:wait: TIMEDOUT %02x %02x\n\0".as_ptr(),
                        sr,
                        fbit,
                    );
                }
                errors += 1;
            }
        }
        fbit >>= 1;
    }
    errors
}

/// `fpgald_path`.
extern "C" fn fpgald_path(name: *mut u8) -> *mut u8 {
    let s = strchr(name, b':');
    if s.is_null() {
        return name;
    }
    unsafe { s.add(1) }
}

/// `fpgald_basename`.
extern "C" fn fpgald_basename(name: *mut u8) -> *mut u8 {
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

/// `int acFpgaLoader(int argc, char **argv)` (`_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut *mut u8) -> i32 {
    unsafe {
        let prog = if argv.is_null() { core::ptr::null_mut() } else { *argv };
        if argc < 2 {
            return -22;
        }
        let name = *argv.add(1);
        let mut fd: i32;
        if fpgald_path(name) == name {
            fd = -6;
        } else {
            fd = io_open(name, 1);
            if fd < 0 && !prog.is_null() {
                let mut index = 0;
                while (index as u32) < 2 {
                    let op = (*st()).ops_12[index];
                    let v9 = op(prog);
                    if v9 != prog {
                        let buf = (*st()).buf_17.as_mut_ptr();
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
        let ret: i32;
        if fd < 0 {
            prussia_iop_rt::imports::printf(b"acfpgald:open: error %d\n\0".as_ptr(), fd);
            ret = fd;
        } else {
            core::ptr::write_volatile(0xB241_6008 as *mut u16, 0);
            fpgald_wait(0xB241_5000 as AcC448Reg, 0x30, 0);
            core::ptr::write_volatile(0xB241_600A as *mut u16, 0);
            let mut size = 0;
            let mut errors = fpgald_wait(0xB241_5000 as AcC448Reg, 0x20, 1);
            DelayThread(1000);
            let mut ret_v13: i32 = 0;
            loop {
                ret_v13 = io_read(fd, (*st()).buf_17.as_mut_ptr() as *mut c_void, 0x2000);
                let mut xlen = ret_v13 - 1;
                if ret_v13 <= 0 {
                    break;
                }
                let mut ptr = (*st()).buf_17.as_ptr();
                size += ret_v13;
                while xlen >= 0 {
                    let mut value = *ptr as i32;
                    ptr = ptr.add(1);
                    let mut bytecount = 7;
                    while bytecount >= 0 {
                        let ret_v18 = value & 1;
                        value >>= 1;
                        bytecount -= 1;
                        core::ptr::write_volatile(0xB241_6014 as *mut u16, 0);
                        core::ptr::write_volatile(((2 * ret_v18) as u32 + 0xB241_5000 + 0x1018) as *mut u16, 0);
                        core::ptr::write_volatile(0xB241_6016 as *mut u16, 0);
                    }
                    xlen -= 1;
                }
            }
            core::ptr::write_volatile(0xB241_6014 as *mut u16, 0);
            if ret_v13 < 0 {
                ret = -5;
            } else {
                errors += fpgald_wait(0xB241_5000 as AcC448Reg, 0x10, 1);
                if errors > 0 {
                    ret = -116;
                } else {
                    let mut ret_v19 = 38;
                    while ret_v19 >= 0 {
                        ret_v19 -= 1;
                        core::ptr::write_volatile(0xB241_6016 as *mut u16, 0);
                        core::ptr::write_volatile(0xB241_6014 as *mut u16, 0);
                    }
                    DelayThread(1000);
                    core::ptr::write_volatile(0xB241_6012 as *mut u16, 0);
                    ret = size;
                }
            }
            io_close(fd);
        }
        if ret >= 0 {
            1
        } else {
            ret
        }
    }
}