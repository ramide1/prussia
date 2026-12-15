//! elf-loader sample: builds a minimal hand-assembled MIPS
//! `ET_EXEC` payload in memory (writes "POK\n" to the EE debug
//! port, returns 42), loads it at 0x0080_0000 with
//! `prussia_elfloader` (protected ranges = this program's image and
//! stack), calls the entry, and verifies the return value. Also
//! checks protected-range and bad-magic rejection.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate alloc;
extern crate panic_halt;

#[global_allocator]
static ALLOCATOR: prussia_alloc::EeHeap = prussia_alloc::EeHeap;

use prussia_elfloader::{load_from_memory, ElfLoadError, LoadOptions};

const PAYLOAD_VADDR: u32 = 0x0080_0000;
const CODE_OFF: usize = 0x1000;

// MIPS words: lui $t0,0x1000; addiu $t0,$t0,0xf180 ($t0 = EEOut port);
// 'P','O','K','\n' stores; li $v0,42; jr $ra; nop.
const PAYLOAD_CODE: [u32; 13] = [
    0x3c08_1000, 0x2508_f180, 0x2409_0050, 0xa109_0000, 0x2409_004f, 0xa109_0001, 0x2409_004b,
    0xa109_0002, 0x2409_000a, 0xa109_0003, 0x2402_002a, 0x03e0_0008, 0x0000_0000,
];

fn put_u16(buf: &mut [u8], off: usize, v: u16) {
    buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
}

fn put_u32(buf: &mut [u8], off: usize, v: u32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

fn build_payload(vaddr: u32) -> alloc::vec::Vec<u8> {
    let code_bytes = PAYLOAD_CODE.len() * 4;
    let mut buf = alloc::vec![0u8; CODE_OFF + code_bytes];
    buf[0..4].copy_from_slice(&[0x7f, b'E', b'L', b'F']);
    buf[4] = 1; // ELFCLASS32
    buf[5] = 1; // ELFDATA2LSB
    buf[6] = 1; // EV_CURRENT
    put_u16(&mut buf, 16, 2); // ET_EXEC
    put_u16(&mut buf, 18, 8); // EM_MIPS
    put_u32(&mut buf, 20, 1); // EV_CURRENT
    put_u32(&mut buf, 24, vaddr); // e_entry
    put_u32(&mut buf, 28, 52); // e_phoff
    put_u16(&mut buf, 40, 52); // e_ehsize
    put_u16(&mut buf, 42, 32); // e_phentsize
    put_u16(&mut buf, 44, 1); // e_phnum
    // Program header at 52.
    put_u32(&mut buf, 52, 1); // PT_LOAD
    put_u32(&mut buf, 56, CODE_OFF as u32); // p_offset
    put_u32(&mut buf, 60, vaddr); // p_vaddr
    put_u32(&mut buf, 64, vaddr); // p_paddr
    put_u32(&mut buf, 68, code_bytes as u32); // p_filesz
    put_u32(&mut buf, 72, code_bytes as u32); // p_memsz
    put_u32(&mut buf, 76, 5); // flags R+X
    put_u32(&mut buf, 80, 0x1000); // align
    for (i, w) in PAYLOAD_CODE.iter().enumerate() {
        put_u32(&mut buf, CODE_OFF + i * 4, *w);
    }
    buf
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[elfloader] start");
    let mut ok = true;

    extern "C" {
        static _start: u8;
        static END_OF_BSS: u8;
    }
    let image_start = unsafe { &_start as *const u8 as u32 };
    let image_end = unsafe { &END_OF_BSS as *const u8 as u32 };
    static PROTECTED: [(u32, u32); 2] = [(0x0010_0000, 0x0020_0000), (0x01f0_0000, 0x01f8_0000)];
    let _ = (image_start, image_end);
    let opts = LoadOptions {
        verbose: true,
        protected: &PROTECTED,
    };

    let payload = build_payload(PAYLOAD_VADDR);
    match load_from_memory(&payload, &opts) {
        Ok(loaded) => {
            let _ = writeln!(out, "[elfloader] loaded entry={:#x}", loaded.entry);
            ok &= loaded.entry == PAYLOAD_VADDR;
            let rc = unsafe { prussia_elfloader::call_entry(&loaded) };
            let _ = writeln!(out, "[elfloader] payload returned {}", rc);
            ok &= rc == 42;
        }
        Err(e) => {
            let _ = writeln!(out, "[elfloader] load failed: {:?}", e);
            ok = false;
        }
    }

    // Negative: segment overlapping the protected image range.
    let bad = build_payload(0x0010_0000);
    match load_from_memory(&bad, &opts) {
        Err(ElfLoadError::OverlappingProtected) => {
            let _ = writeln!(out, "[elfloader] overlap rejected ok");
        }
        other => {
            let _ = writeln!(out, "[elfloader] overlap NOT rejected: {:?}", other);
            ok = false;
        }
    }

    // Negative: bad magic.
    match load_from_memory(&[0u8; 64], &opts) {
        Err(ElfLoadError::BadMagic) => {}
        other => {
            let _ = writeln!(out, "[elfloader] bad-magic NOT rejected: {:?}", other);
            ok = false;
        }
    }

    let _ = writeln!(out, "[elfloader] {}", if ok { "OK" } else { "FAIL" });
    prussia_kernel::exit(if ok { 0 } else { 1 });
}
