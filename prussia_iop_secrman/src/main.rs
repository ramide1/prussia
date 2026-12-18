//! `secrman_special` IOP security core (ps2sdk
//! `iop/security/secrman` port, Academic Free License
//! 2.0 upstream): KELF card/disk boot decryption and
//! download encryption. Card operations go through the
//! command/dev-id handlers registered by mcman
//! (sio2 packets built in CardAuth); Mechacon operations
//! go through cdvdman `sceCdApplySCmd` (MechaAuth SCMD
//! 0x80–0x98). Exports `secrman` v1.4 ordinals 4–19
//! (no SecrAuthDongle: arcade variant, excluded by
//! V3.20 platform-extras). On entry it registers the
//! export table, resets the handlers and registers the
//! KELF boot callbacks with modload
//! (`SetSecrmanCallbacks`), exactly upstream. The
//! loadfile KELF-loading helpers (upstream
//! `secrman_load_kelf_*`) are transliterated over the
//! modload callback structs via raw offsets.
//!
//! `_printf` debug logging (upstream `DEBUG`-gated) is
//! compiled out; real `printf` sites in the loadfile
//! path print via `Kprintf`. Safety deviation:
//! `SendMcCommand` returns 0 instead of calling a null
//! handler (upstream jumps through null in reset/error
//! paths that skip the handler check).
//!
//! Build (from this directory): `cargo build --release`,
//! then `srxfixup --irx1 --rb --allow-zero-text -e _start
//! -o secrman.irx target/iop/release/prussia_iop_secrman`.
//! Load order at runtime: cdvdman (SCMD) and mcman
//! (registers the card handlers) before card ops.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_lseek, io_read, Kprintf, RegisterLibraryEntries,
};
use prussia_iop_rt::imports::{
    sceCdApplySCmd, SetSecrmanCallbacks, IrxExportTable, McCommandHandler, McDevIdHandler,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

#[cfg(feature = "arcade")]
irx_id!("secrman_for_arcade", 1, 4);
#[cfg(not(feature = "arcade"))]
irx_id!("secrman_special", 1, 4);

/// `CARD_AUTH_KEY_CHANGE_CMDNUM`: the arcade SECRMAN uses command 3.
const CARD_AUTH_KEY_CHANGE_CMDNUM: i32 = if cfg!(feature = "arcade") { 3 } else { 1 };

// ---- shared layouts (libsecr-common.h) ----

/// `SecrBitBlockData_t`, 16 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct BitBlockData {
    size: u32,
    flags: u32,
    checksum: [u8; 8],
}

/// `SecrBitTableHeader_t`, 8 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct BitTableHeader {
    headersize: u32,
    block_count: u8,
    pad: [u8; 3],
}

/// `SecrBitTable_t`: header + 63 blocks (1016 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct BitTable {
    header: BitTableHeader,
    blocks: [BitBlockData; 63],
}

impl BitTable {
    const fn new() -> Self {
        Self {
            header: BitTableHeader {
                headersize: 0,
                block_count: 0,
                pad: [0; 3],
            },
            blocks: [BitBlockData {
                size: 0,
                flags: 0,
                checksum: [0; 8],
            }; 63],
        }
    }
}

/// `SecrKELFHeader_t` field offsets (32 bytes total).
const KELF_HEADER_SIZE: usize = 32;
const OFF_KELF_HEADER_SIZE: usize = 20; // u16
const OFF_FLAGS: usize = 24; // u16
const OFF_BIT_COUNT: usize = 26; // u16

#[inline(never)]
fn rd16(buf: *const u8, off: usize) -> u16 {
    unsafe { core::ptr::read_unaligned(buf.add(off) as *const u16) }
}

#[inline(never)]
fn get_header_length(buffer: *const c_void) -> u16 {
    rd16(buffer as *const u8, OFF_KELF_HEADER_SIZE)
}

#[inline(never)]
fn get_bittable_offset(buffer: *const c_void) -> u32 {
    let buf = buffer as *const u8;
    let mut offset = KELF_HEADER_SIZE as u32;
    let bit_count = rd16(buf, OFF_BIT_COUNT) as u32;
    if bit_count > 0 {
        offset += bit_count * 16;
    }
    let flags = rd16(buf, OFF_FLAGS);
    if flags & 1 != 0 {
        offset += unsafe { *buf.add(offset as usize) } as u32 + 1;
    }
    if flags & 0xF000 == 0 {
        offset += 8;
    }
    offset + 0x20
}

/// Shared Kbit/Kc offset computation (keyman.c).
#[inline(never)]
fn key_offset(buffer: *const c_void) -> usize {
    let buf = buffer as *const u8;
    let mut offset: usize = 0x20;
    let bit_count = rd16(buf, OFF_BIT_COUNT) as usize;
    if bit_count > 0 {
        offset += bit_count * 0x10;
    }
    let flags = rd16(buf, OFF_FLAGS);
    if flags & 1 != 0 {
        offset += unsafe { *buf.add(offset) } as usize + 1;
    }
    if flags & 0xF000 == 0 {
        offset += 8;
    }
    offset
}

#[inline(never)]
fn get_kbit(buffer: *const c_void, kbit: *mut u8) {
    unsafe {
        core::ptr::copy_nonoverlapping(
            (buffer as *const u8).add(key_offset(buffer)),
            kbit,
            16,
        );
    }
}

#[inline(never)]
fn get_kc(buffer: *const c_void, kc: *mut u8) {
    unsafe {
        core::ptr::copy_nonoverlapping(
            (buffer as *const u8).add(key_offset(buffer) + 0x10),
            kc,
            16,
        );
    }
}

#[inline(never)]
fn store_kbit(buffer: *mut c_void, kbit: *const u8) {
    unsafe {
        core::ptr::copy_nonoverlapping(
            kbit,
            (buffer as *mut u8).add(key_offset(buffer)),
            16,
        );
    }
}

#[inline(never)]
fn store_kc(buffer: *mut c_void, kc: *const u8) {
    unsafe {
        core::ptr::copy_nonoverlapping(
            kc,
            (buffer as *mut u8).add(key_offset(buffer) + 0x10),
            16,
        );
    }
}

#[inline(never)]
fn store_icvps2(buffer: *mut c_void, icvps2: *const u8) {
    unsafe {
        let base = (buffer as *mut u8).add(get_header_length(buffer) as usize - 8);
        core::ptr::copy_nonoverlapping(icvps2, base, 8);
    }
}

#[inline(never)]
fn uses_icvps2(buffer: *const c_void) -> i32 {
    ((rd16(buffer as *const u8, OFF_FLAGS) >> 1) & 1) as i32
}

// ---- sio2 packet (CardAuth) ----

/// `struct _sio2_dma_arg`, 12 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sio2DmaArg {
    addr: *mut c_void,
    size: i32,
    count: i32,
}

impl Sio2DmaArg {
    const fn new() -> Self {
        Self {
            addr: core::ptr::null_mut(),
            size: 0,
            count: 0,
        }
    }
}

/// `sio2_transfer_data_t` (148 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct TransferData {
    stat6c: u32,
    port_ctrl1: [u32; 4],
    port_ctrl2: [u32; 4],
    stat70: u32,
    regdata: [u32; 16],
    stat74: u32,
    in_size: u32,
    out_size: u32,
    in_buf: *mut u8,
    out_buf: *mut u8,
    in_dma: Sio2DmaArg,
    out_dma: Sio2DmaArg,
}

impl TransferData {
    const fn new() -> Self {
        Self {
            stat6c: 0,
            port_ctrl1: [0; 4],
            port_ctrl2: [0; 4],
            stat70: 0,
            regdata: [0; 16],
            stat74: 0,
            in_size: 0,
            out_size: 0,
            in_buf: core::ptr::null_mut(),
            out_buf: core::ptr::null_mut(),
            in_dma: Sio2DmaArg::new(),
            out_dma: Sio2DmaArg::new(),
        }
    }
}

struct Inner {
    mc_cmd_handler: Option<McCommandHandler>,
    mc_devid_handler: Option<McDevIdHandler>,
    lf_elf_load_proc: usize,
    lf_check_valid: usize,
    lf_get_program_header: usize,
    lf_alloc_from_heap: usize,
    lf_dealloc_from_heap: usize,
}

static mut DATA: Inner = Inner {
    mc_cmd_handler: None,
    mc_devid_handler: None,
    lf_elf_load_proc: 0,
    lf_check_valid: 0,
    lf_get_program_header: 0,
    lf_alloc_from_heap: 0,
    lf_dealloc_from_heap: 0,
};

#[inline(never)]
fn data() -> *mut Inner {
    core::hint::black_box(core::ptr::addr_of_mut!(DATA))
}

#[inline(never)]
fn reset_mc_handlers() {
    unsafe {
        let d = data();
        (*d).mc_cmd_handler = None;
        (*d).mc_devid_handler = None;
    }
}

#[inline(never)]
fn get_cmd_handler() -> Option<McCommandHandler> {
    unsafe { (*data()).mc_cmd_handler }
}

#[inline(never)]
fn device_id_to_cnum(port: i32, slot: i32) -> i32 {
    unsafe {
        match (*data()).mc_devid_handler {
            Some(h) => h(port, slot),
            None => -1,
        }
    }
}

#[inline(never)]
fn send_mc_command(port: i32, slot: i32, packet: *mut TransferData) -> i32 {
    // Safety deviation: upstream calls through a possibly
    // null handler on reset/error paths.
    match get_cmd_handler() {
        Some(h) => h(port, slot, packet as *mut c_void),
        None => 0,
    }
}

#[inline(never)]
fn buffer_checksum(buffer: *const u8, length: u32) -> u8 {
    let mut sum: u32 = 0;
    let mut i = 0u32;
    while i < length {
        sum ^= unsafe { *buffer.add(i as usize) } as u32;
        i += 1;
    }
    sum as u8
}

#[inline(never)]
fn sio2_ok(packet: *const TransferData) -> bool {
    unsafe {
        let stat = (*packet).stat6c;
        ((stat >> 13) & 1) == 0 && ((stat >> 14) & 3) == 0
    }
}

#[inline(never)]
fn build_packet(
    port: i32,
    wrbuf: *mut u8,
    rdbuf: *mut u8,
    in_size: u32,
    reg0: u32,
) -> TransferData {
    let mut pkt = TransferData::new();
    pkt.in_buf = wrbuf;
    pkt.out_buf = rdbuf;
    pkt.port_ctrl1[(port as usize) & 3] = 0xFF06_0505;
    pkt.port_ctrl2[(port as usize) & 3] = 0x0003_FFFF;
    pkt.regdata[0] = (port as u32 & 3) | reg0;
    pkt.regdata[1] = 0;
    pkt.out_size = in_size;
    pkt.in_size = in_size;
    pkt
}

#[inline(never)]
fn card_auth_write(port: i32, slot: i32, buffer: *const u8, arg3: i32, command: i32) -> i32 {
    let mut wrbuf = [0u8; 14];
    let mut rdbuf = [0u8; 14];
    let mut pkt = build_packet(port, wrbuf.as_mut_ptr(), rdbuf.as_mut_ptr(), 14, 0x0038_0E40);
    wrbuf[0] = 0x81;
    wrbuf[1] = arg3 as u8;
    wrbuf[2] = command as u8;
    let mut i = 0usize;
    while i < 8 {
        wrbuf[3 + i] = unsafe { *buffer.add(7 - i) };
        i += 1;
    }
    wrbuf[11] = buffer_checksum(buffer, 8);
    if send_mc_command(port, slot, &mut pkt) == 0 {
        return 0;
    }
    if !sio2_ok(&pkt) {
        return 0;
    }
    if rdbuf[12] != 0x2B {
        return 0;
    }
    if rdbuf[13] == 0x66 {
        return 0;
    }
    1
}

#[inline(never)]
fn card_auth_read(port: i32, slot: i32, buffer: *mut u8, arg3: i32, command: i32) -> i32 {
    let mut wrbuf = [0u8; 14];
    let mut rdbuf = [0u8; 14];
    let mut pkt = build_packet(port, wrbuf.as_mut_ptr(), rdbuf.as_mut_ptr(), 14, 0x0038_0E40);
    wrbuf[0] = 0x81;
    wrbuf[1] = arg3 as u8;
    wrbuf[2] = command as u8;
    if send_mc_command(port, slot, &mut pkt) == 0 {
        return 0;
    }
    if !sio2_ok(&pkt) {
        return 0;
    }
    if rdbuf[3] != 0x2B {
        return 0;
    }
    if rdbuf[13] == 0x66 {
        return 0;
    }
    if buffer_checksum(unsafe { rdbuf.as_ptr().add(4) }, 8) != rdbuf[12] {
        return 0;
    }
    let mut i = 0usize;
    while i < 8 {
        unsafe { *buffer.add(7 - i) = rdbuf[4 + i] };
        i += 1;
    }
    1
}

#[inline(never)]
fn card_auth_cmd(
    port: i32,
    slot: i32,
    byte1: u8,
    byte2: Option<u8>,
    byte2_is_cmd: bool,
    command: i32,
) -> i32 {
    // Shared shape of card_auth_60 / key_change / card_auth2 / card_auth:
    // 5-byte packets, regdata 0x140540, in[1]=byte1, optional in[2].
    let mut wrbuf = [0u8; 5];
    let mut rdbuf = [0u8; 5];
    let mut pkt = build_packet(port, wrbuf.as_mut_ptr(), rdbuf.as_mut_ptr(), 5, 0x0014_0540);
    wrbuf[0] = 0x81;
    wrbuf[1] = byte1;
    if byte2_is_cmd {
        wrbuf[2] = command as u8;
    } else if let Some(b) = byte2 {
        wrbuf[2] = b;
    }
    if send_mc_command(port, slot, &mut pkt) == 0 {
        return 0;
    }
    if !sio2_ok(&pkt) {
        return 0;
    }
    if rdbuf[3] != 0x2B {
        return 0;
    }
    if rdbuf[4] == 0x66 {
        return 0;
    }
    1
}

#[inline(never)]
fn card_auth_60(port: i32, slot: i32) -> i32 {
    card_auth_cmd(port, slot, 0xF3, None, false, 0)
}

#[inline(never)]
fn card_auth_key_change(port: i32, slot: i32, command: i32) -> i32 {
    card_auth_cmd(port, slot, 0xF7, None, true, command)
}

#[inline(never)]
fn card_cmd(port: i32, slot: i32, arg3: i32, command: i32) -> i32 {
    card_auth_cmd(port, slot, arg3 as u8, None, true, command)
}

// card_auth2 is byte-identical to card_auth upstream.

// ---- Mechacon (MechaAuth) ----

#[inline(never)]
fn send_mecha_command(command: i32, input: *const c_void, length: u16, output: *mut c_void) -> i32 {
    unsafe { sceCdApplySCmd(command as u8, input, length, output) }
}

#[inline(never)]
fn mecha_simple(command: i32, param0: i32) -> i32 {
    let mut ret = [0u8; 16];
    let mut parameter = [0u8; 16];
    parameter[0] = param0 as u8;
    if send_mecha_command(command, parameter.as_ptr() as *const c_void, 1, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn mechacon_auth_80(cnum: i32) -> i32 {
    mecha_simple(0x80, cnum)
}

#[inline(never)]
fn mechacon_auth_81(cnum: i32) -> i32 {
    mecha_simple(0x81, cnum)
}

#[inline(never)]
fn mecha_two_buf(command: i32, buffer: *const u8, buffer2: *const u8) -> i32 {
    let mut ret = [0u8; 16];
    let mut parameters = [0u8; 16];
    let mut i = 0usize;
    while i < 8 {
        parameters[i] = unsafe { *buffer.add(i) };
        parameters[8 + i] = unsafe { *buffer2.add(i) };
        i += 1;
    }
    if send_mecha_command(command, parameters.as_ptr() as *const c_void, 16, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn mecha_one_buf(command: i32, buffer: *const u8) -> i32 {
    let mut ret = [0u8; 16];
    let mut parameters = [0u8; 16];
    unsafe { core::ptr::copy_nonoverlapping(buffer, parameters.as_mut_ptr(), 8) };
    if send_mecha_command(command, parameters.as_ptr() as *const c_void, 8, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn mechacon_auth_82(buffer: *const u8, buffer2: *const u8) -> i32 {
    mecha_two_buf(0x82, buffer, buffer2)
}

#[inline(never)]
fn mechacon_auth_83(buffer: *const u8) -> i32 {
    mecha_one_buf(0x83, buffer)
}

#[inline(never)]
fn mechacon_auth_84(buffer: *mut u8, buffer2: *mut u8) -> i32 {
    let mut ret = [0u8; 16];
    if send_mecha_command(0x84, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(ret.as_ptr().add(1), buffer, 8);
        core::ptr::copy_nonoverlapping(ret.as_ptr().add(9), buffer2, 4);
    }
    1
}

#[inline(never)]
fn mechacon_auth_85(buffer: *mut u8, buffer2: *mut u8) -> i32 {
    let mut ret = [0u8; 16];
    if send_mecha_command(0x85, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(ret.as_ptr().add(1), buffer, 4);
        core::ptr::copy_nonoverlapping(ret.as_ptr().add(5), buffer2, 8);
    }
    1
}

#[inline(never)]
fn mechacon_auth_86(buffer: *const u8, buffer2: *const u8) -> i32 {
    mecha_two_buf(0x86, buffer, buffer2)
}

#[inline(never)]
fn mechacon_auth_87(buffer: *const u8) -> i32 {
    mecha_one_buf(0x87, buffer)
}

#[inline(never)]
fn mechacon_auth_88() -> i32 {
    let mut ret = [0u8; 16];
    if send_mecha_command(0x88, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn write_hd_start(mode: u8, cnum: i32, arg2: i32, header_length: u16) -> i32 {
    let mut ret = [0u8; 16];
    let mut parameters = [0u8; 16];
    parameters[0] = mode;
    parameters[1] = header_length as u8;
    parameters[2] = (header_length >> 8) as u8;
    parameters[3] = cnum as u8;
    parameters[4] = arg2 as u8;
    if send_mecha_command(0x90, parameters.as_ptr() as *const c_void, 5, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn write_data(buffer: *const u8, length: u16) -> i32 {
    if length > 16 {
        return 0;
    }
    let mut ret = [0u8; 16];
    let mut input = [0u8; 16];
    unsafe { core::ptr::copy_nonoverlapping(buffer, input.as_mut_ptr(), length as usize) };
    if send_mecha_command(0x8D, input.as_ptr() as *const c_void, length, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn pol_cal_cmplt() -> i32 {
    let mut ret = [0u8; 16];
    loop {
        if send_mecha_command(0x8F, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
            return 0;
        }
        if ret[0] != 1 {
            break;
        }
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn mecha_set_size(command: i32, size: u16) -> i32 {
    let mut params = [0u8; 16];
    let mut ret = [0u8; 16];
    params[0] = size as u8;
    params[1] = (size >> 8) as u8;
    if send_mecha_command(command, params.as_ptr() as *const c_void, 2, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn get_bit_length(bit_length: *mut u16) -> i32 {
    let mut ret = [0u8; 16];
    if send_mecha_command(0x91, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    unsafe { *bit_length = ret[1] as u16 + ((ret[2] as u16) << 8) };
    1
}

#[inline(never)]
fn mecha_get_data(data: *mut u8, length: u16) -> i32 {
    if length > 16 {
        return 0;
    }
    let mut ret = [0u8; 16];
    if send_mecha_command(0x8E, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    // NOTE: ret[0] check omitted upstream.
    unsafe { core::ptr::copy_nonoverlapping(ret.as_ptr(), data, length as usize) };
    1
}

#[inline(never)]
fn mecha_pre_encrypt(command: i32, out: *mut u8) -> i32 {
    let mut ret = [0u8; 16];
    if send_mecha_command(command, core::ptr::null(), 0, ret.as_mut_ptr() as *mut c_void) == 0 {
        return 0;
    }
    if ret[0] != 0 {
        return 0;
    }
    unsafe { core::ptr::copy_nonoverlapping(ret.as_ptr().add(1), out, 8) };
    1
}

// ---- core operations ----

#[inline(never)]
fn card_decrypt(port: i32, slot: i32, buffer: *mut u8) -> i32 {
    if get_cmd_handler().is_none() {
        return 0;
    }
    if card_cmd(port, slot, 0xF1, 0x40) == 0 {
        return 0;
    }
    if card_auth_write(port, slot, buffer, 0xF1, 0x41) == 0 {
        return 0;
    }
    if card_cmd(port, slot, 0xF1, 0x42) == 0 {
        return 0;
    }
    if card_auth_read(port, slot, buffer, 0xF1, 0x43) == 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn card_encrypt(port: i32, slot: i32, buffer: *mut u8) -> i32 {
    if get_cmd_handler().is_none() {
        return 0;
    }
    if card_cmd(port, slot, 0xF2, 0x50) == 0 {
        return 0;
    }
    if card_auth_write(port, slot, buffer, 0xF2, 0x51) == 0 {
        return 0;
    }
    if card_cmd(port, slot, 0xF2, 0x52) == 0 {
        return 0;
    }
    if card_auth_read(port, slot, buffer, 0xF2, 0x53) == 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn secr_set_header(mode: i32, cnum: i32, arg2: i32, buffer: *mut c_void) -> i32 {
    let mut header_length = get_header_length(buffer);
    if write_hd_start(mode as u8, cnum, arg2, header_length) == 0 {
        return 0;
    }
    let mut cur = buffer as *mut u8;
    while header_length > 0 {
        let chunk = if header_length >= 0x10 { 0x10 } else { header_length };
        if write_data(cur, chunk) == 0 {
            return 0;
        }
        cur = unsafe { cur.add(chunk as usize) };
        header_length -= chunk;
    }
    if pol_cal_cmplt() == 0 {
        return 0;
    }
    1
}

#[inline(never)]
fn read_bit(bit_table: *mut BitTable) -> i32 {
    let mut bit_length: u16 = 0;
    if get_bit_length(&mut bit_length) == 0 {
        return 0;
    }
    let mut data_to_copy = bit_length;
    let mut cur = bit_table as *mut u8;
    while data_to_copy != 0 {
        let chunk = if data_to_copy >= 0x10 { 0x10 } else { data_to_copy };
        if mecha_get_data(cur, chunk) == 0 {
            return 0;
        }
        cur = unsafe { cur.add(chunk as usize) };
        data_to_copy -= chunk;
    }
    bit_length as i32
}

#[inline(never)]
fn decrypt_block_chunks(dest: *mut u8, size_in: u32) -> i32 {
    // func_00000bfc
    if mecha_set_size(0x93, size_in as u16) == 0 {
        return 0;
    }
    let mut size = size_in;
    let mut cur = dest;
    while size > 0 {
        if size >= 16 {
            if mecha_get_data(cur, 0x10) == 0 {
                return 0;
            }
            size -= 0x10;
            cur = unsafe { cur.add(0x10) };
        } else {
            if mecha_get_data(cur, size as u16) == 0 {
                return 0;
            }
            size = 0;
        }
    }
    1
}

#[inline(never)]
fn upload_block(block: *const u8, size_in: u32) -> i32 {
    // func_00000b5c
    if mecha_set_size(0x92, size_in as u16) == 0 {
        return 0;
    }
    let mut size = size_in;
    let mut cur = block;
    while size > 0 {
        if write_data(cur, 0x10) == 0 {
            return 0;
        }
        cur = unsafe { cur.add(0x10) };
        size = size.wrapping_sub(0x10);
    }
    if pol_cal_cmplt() == 0 {
        return 0;
    }
    1
}

// ---- exports ----

/// `SecrSetMcCommandHandler` (secrman ordinal 4).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrSetMcCommandHandler(handler: Option<McCommandHandler>) {
    unsafe { (*data()).mc_cmd_handler = handler };
}

/// `SecrSetMcDevIDHandler` (secrman ordinal 5).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrSetMcDevIDHandler(handler: Option<McDevIdHandler>) {
    unsafe { (*data()).mc_devid_handler = handler };
}

/// `SecrAuthCard` (secrman ordinal 6).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrAuthCard(port: i32, slot: i32, cnum: i32) -> i32 {
    unsafe {
        if get_cmd_handler().is_none() {
            return 0;
        }
        let mut mecha_challenge1 = [0u8; 8];
        let mut mecha_challenge2 = [0u8; 8];
        let mut mecha_challenge3 = [0u8; 8];
        let mut card_iv = [0u8; 8];
        let mut card_material = [0u8; 8];
        let mut card_nonce = [0u8; 8];
        let mut card_response1 = [0u8; 8];
        let mut card_response2 = [0u8; 8];
        let mut card_response3 = [0u8; 8];
        let _ = &mut mecha_challenge1;
        if card_auth_60(port, slot) == 0 {
            return 0;
        }
        if mechacon_auth_80(cnum) == 0 {
            return 0;
        }
        if card_auth_key_change(port, slot, CARD_AUTH_KEY_CHANGE_CMDNUM) == 0 {
            card_auth_60(port, slot);
            return 0;
        }
        if card_cmd(port, slot, 0xF0, 0x00) == 0 {
            card_auth_60(port, slot);
            return 0;
        }
        if mechacon_auth_81(cnum) == 0 {
            card_auth_60(port, slot);
            return 0;
        }
        // Phase B: any failure -> Error2_end cleanup.
        #[inline(never)]
        fn phase_b(
            port: i32,
            slot: i32,
            c1: *mut u8,
            c2: *mut u8,
            c3: *mut u8,
            iv: *mut u8,
            mat: *mut u8,
            nonce: *mut u8,
            r1: *mut u8,
            r2: *mut u8,
            r3: *mut u8,
        ) -> bool {
            macro_rules! step {
                ($e:expr) => {
                    if $e == 0 {
                        return false;
                    }
                };
            }
            step!(card_auth_read(port, slot, iv, 0xF0, 0x01));
            step!(card_auth_read(port, slot, mat, 0xF0, 0x02));
            step!(mechacon_auth_82(iv, mat));
            step!(card_cmd(port, slot, 0xF0, 0x03));
            step!(card_auth_read(port, slot, nonce, 0xF0, 0x04));
            step!(mechacon_auth_83(nonce));
            step!(card_cmd(port, slot, 0xF0, 0x05));
            step!(pol_cal_cmplt());
            step!(mechacon_auth_84(c1, c2));
            step!(mechacon_auth_85(unsafe { c2.add(4) }, c3));
            step!(card_auth_write(port, slot, c3, 0xF0, 0x06));
            step!(card_auth_write(port, slot, c2, 0xF0, 0x07));
            step!(card_cmd(port, slot, 0xF0, 0x08));
            step!(card_cmd(port, slot, 0xF0, 0x09));
            step!(card_cmd(port, slot, 0xF0, 0x0A));
            step!(card_auth_write(port, slot, c1, 0xF0, 0x0B));
            step!(card_cmd(port, slot, 0xF0, 0x0C));
            step!(card_cmd(port, slot, 0xF0, 0x0D));
            step!(card_cmd(port, slot, 0xF0, 0x0E));
            step!(card_auth_read(port, slot, r1, 0xF0, 0x0F));
            step!(card_cmd(port, slot, 0xF0, 0x10));
            step!(card_auth_read(port, slot, r2, 0xF0, 0x11));
            step!(mechacon_auth_86(r1, r2));
            step!(card_cmd(port, slot, 0xF0, 0x12));
            step!(card_auth_read(port, slot, r3, 0xF0, 0x13));
            step!(mechacon_auth_87(r3));
            step!(pol_cal_cmplt());
            step!(card_cmd(port, slot, 0xF0, 0x14));
            step!(mechacon_auth_88());
            true
        }
        let ok = phase_b(
            port,
            slot,
            mecha_challenge1.as_mut_ptr(),
            mecha_challenge2.as_mut_ptr(),
            mecha_challenge3.as_mut_ptr(),
            card_iv.as_mut_ptr(),
            card_material.as_mut_ptr(),
            card_nonce.as_mut_ptr(),
            card_response1.as_mut_ptr(),
            card_response2.as_mut_ptr(),
            card_response3.as_mut_ptr(),
        );
        core::hint::black_box(&mecha_challenge1);
        if ok {
            1
        } else {
            card_auth_60(port, slot);
            mechacon_auth_80(cnum);
            0
        }
    }
}

/// `SecrAuthDongle` (secrman arcade ordinal 20): COH-H10020
/// security-dongle authentication (Namco System 246/256).
#[cfg(feature = "arcade")]
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrAuthDongle(port: i32, slot: i32, cnum: i32) -> i32 {
    unsafe {
        if get_cmd_handler().is_none() {
            return 0;
        }
        let mut mecha_challenge1 = [0u8; 8];
        let mut mecha_challenge2 = [0u8; 8];
        let mut mecha_challenge3 = [0u8; 8];
        let mut card_iv = [0u8; 8];
        let mut card_material = [0u8; 8];
        let mut card_nonce = [0u8; 8];
        let mut card_response1 = [0u8; 8];
        let mut card_response2 = [0u8; 8];
        let mut card_response3 = [0u8; 8];
        if card_auth_60(port, slot) == 0 {
            return 0;
        }
        if mechacon_auth_80(cnum) == 0 {
            return 0;
        }
        if card_cmd(port, slot, 0xF0, 0x00) == 0 {
            card_auth_60(port, slot);
            return 0;
        }
        if mechacon_auth_81(cnum | 0x40) == 0 {
            card_auth_60(port, slot);
            return 0;
        }
        #[inline(never)]
        fn phase_b(
            port: i32,
            slot: i32,
            c1: *mut u8,
            c2: *mut u8,
            c3: *mut u8,
            iv: *mut u8,
            mat: *mut u8,
            nonce: *mut u8,
            r1: *mut u8,
            r2: *mut u8,
            r3: *mut u8,
        ) -> bool {
            macro_rules! step {
                ($e:expr) => {
                    if $e == 0 {
                        return false;
                    }
                };
            }
            step!(card_auth_read(port, slot, iv, 0xF0, 0x01));
            step!(card_auth_read(port, slot, mat, 0xF0, 0x02));
            step!(mechacon_auth_82(iv, mat));
            step!(card_cmd(port, slot, 0xF0, 0x03));
            step!(card_auth_read(port, slot, nonce, 0xF0, 0x04));
            step!(mechacon_auth_83(nonce));
            step!(card_cmd(port, slot, 0xF0, 0x05));
            step!(pol_cal_cmplt());
            step!(mechacon_auth_84(c1, c2));
            step!(mechacon_auth_85(unsafe { c2.add(4) }, c3));
            step!(card_auth_write(port, slot, c3, 0xF0, 0x06));
            step!(card_auth_write(port, slot, c2, 0xF0, 0x07));
            step!(card_cmd(port, slot, 0xF0, 0x08));
            step!(card_cmd(port, slot, 0xF0, 0x09));
            step!(card_cmd(port, slot, 0xF0, 0x0A));
            step!(card_auth_write(port, slot, c1, 0xF0, 0x0B));
            step!(card_cmd(port, slot, 0xF0, 0x0C));
            step!(card_cmd(port, slot, 0xF0, 0x0D));
            step!(card_cmd(port, slot, 0xF0, 0x0E));
            step!(card_auth_read(port, slot, r1, 0xF0, 0x0F));
            step!(card_cmd(port, slot, 0xF0, 0x10));
            step!(card_auth_read(port, slot, r2, 0xF0, 0x11));
            step!(mechacon_auth_86(r1, r2));
            step!(card_cmd(port, slot, 0xF0, 0x12));
            step!(card_auth_read(port, slot, r3, 0xF0, 0x13));
            step!(mechacon_auth_87(r3));
            step!(pol_cal_cmplt());
            step!(card_cmd(port, slot, 0xF0, 0x14));
            step!(mechacon_auth_88());
            true
        }
        let ok = phase_b(
            port,
            slot,
            mecha_challenge1.as_mut_ptr(),
            mecha_challenge2.as_mut_ptr(),
            mecha_challenge3.as_mut_ptr(),
            card_iv.as_mut_ptr(),
            card_material.as_mut_ptr(),
            card_nonce.as_mut_ptr(),
            card_response1.as_mut_ptr(),
            card_response2.as_mut_ptr(),
            card_response3.as_mut_ptr(),
        );
        core::hint::black_box(&mecha_challenge1);
        if ok {
            1
        } else {
            card_auth_60(port, slot);
            mechacon_auth_80(cnum);
            0
        }
    }
}

/// `SecrResetAuthCard` (secrman ordinal 7).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrResetAuthCard(port: i32, slot: i32, cnum: i32) {
    card_auth_60(port, slot);
    mechacon_auth_80(cnum);
}

/// `SecrCardBootHeader` (secrman ordinal 8).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrCardBootHeader(
    port: i32,
    slot: i32,
    buffer: *mut c_void,
    bit_table: *mut BitTable,
    psize: *mut i32,
) -> i32 {
    unsafe {
        if get_cmd_handler().is_none() {
            return 0;
        }
        let mut kbit = [0u8; 16];
        let mut kc = [0u8; 16];
        get_kbit(buffer, kbit.as_mut_ptr());
        get_kc(buffer, kc.as_mut_ptr());
        if card_decrypt(port, slot, kbit.as_mut_ptr()) == 0 {
            return 0;
        }
        if card_decrypt(port, slot, kbit.as_mut_ptr().add(8)) == 0 {
            return 0;
        }
        if card_decrypt(port, slot, kc.as_mut_ptr()) == 0 {
            return 0;
        }
        if card_decrypt(port, slot, kc.as_mut_ptr().add(8)) == 0 {
            return 0;
        }
        store_kc(buffer, kc.as_ptr());
        store_kbit(buffer, kbit.as_ptr());
        let cnum = device_id_to_cnum(port, slot);
        if cnum < 0 {
            return 0;
        }
        if secr_set_header(1, cnum, 0, buffer) == 0 {
            return 0;
        }
        let bit_table_size = read_bit(bit_table);
        if bit_table_size == 0 {
            return 0;
        }
        if !psize.is_null() {
            *psize = bit_table_size;
        }
        1
    }
}

/// `SecrCardBootBlock` (secrman ordinal 9).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrCardBootBlock(src: *const c_void, dest: *mut c_void, size: u32) -> i32 {
    if upload_block(src as *const u8, size) == 0 {
        return 0;
    }
    if decrypt_block_chunks(dest as *mut u8, size) == 0 {
        return 0;
    }
    1
}

/// `SecrCardBootFile` (secrman ordinal 10).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrCardBootFile(port: i32, slot: i32, buffer: *mut c_void) -> *mut c_void {
    unsafe {
        let bit_table_data =
            (buffer as *mut u8).add(get_bittable_offset(buffer) as usize) as *mut BitTable;
        if SecrCardBootHeader(port, slot, buffer, bit_table_data, core::ptr::null_mut()) == 0 {
            return core::ptr::null_mut();
        }
        let mut offset = (*bit_table_data).header.headersize;
        let mut i = 0u32;
        while i < (*bit_table_data).header.block_count as u32 {
            let blk = (*bit_table_data).blocks.as_ptr().add(i as usize);
            if (*blk).flags & 3 != 0 {
                let p = (buffer as *mut u8).add(offset as usize);
                if SecrCardBootBlock(p as *const c_void, p as *mut c_void, (*blk).size) == 0 {
                    return core::ptr::null_mut();
                }
            }
            offset += (*blk).size;
            i += 1;
        }
        (buffer as *mut u8).add(get_header_length(buffer) as usize) as *mut c_void
    }
}

/// `SecrDiskBootHeader` (secrman ordinal 11).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDiskBootHeader(
    buffer: *mut c_void,
    bit_table: *mut BitTable,
    psize: *mut i32,
) -> i32 {
    unsafe {
        if secr_set_header(0, 0, 0, buffer) == 0 {
            return 0;
        }
        let bit_table_size = read_bit(bit_table);
        if bit_table_size == 0 {
            return 0;
        }
        if !psize.is_null() {
            *psize = bit_table_size;
        }
        1
    }
}

/// `SecrDiskBootBlock` (secrman ordinal 12).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDiskBootBlock(src: *const c_void, dest: *mut c_void, size: u32) -> i32 {
    SecrCardBootBlock(src, dest, size)
}

/// `SecrDiskBootFile` (secrman ordinal 13).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDiskBootFile(buffer: *mut c_void) -> *mut c_void {
    unsafe {
        let bit_table_data =
            (buffer as *mut u8).add(get_bittable_offset(buffer) as usize) as *mut BitTable;
        if SecrDiskBootHeader(buffer, bit_table_data, core::ptr::null_mut()) == 0 {
            return core::ptr::null_mut();
        }
        let mut offset = (*bit_table_data).header.headersize;
        let mut i = 0u32;
        while i < (*bit_table_data).header.block_count as u32 {
            let blk = (*bit_table_data).blocks.as_ptr().add(i as usize);
            if (*blk).flags & 3 != 0 {
                let p = (buffer as *mut u8).add(offset as usize);
                if SecrDiskBootBlock(p as *const c_void, p as *mut c_void, (*blk).size) == 0 {
                    return core::ptr::null_mut();
                }
            }
            offset += (*blk).size;
            i += 1;
        }
        (buffer as *mut u8).add(get_header_length(buffer) as usize) as *mut c_void
    }
}

/// `SecrDownloadHeader` (secrman ordinal 14).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDownloadHeader(
    port: i32,
    slot: i32,
    buffer: *mut c_void,
    bit_table: *mut BitTable,
    psize: *mut i32,
) -> i32 {
    unsafe {
        if get_cmd_handler().is_none() {
            return 0;
        }
        let cnum = device_id_to_cnum(port, slot);
        if cnum < 0 {
            return 0;
        }
        if secr_set_header(2, cnum, 0, buffer) == 0 {
            return 0;
        }
        let size = read_bit(bit_table);
        if size == 0 {
            return 0;
        }
        if !psize.is_null() {
            *psize = size;
        }
        1
    }
}

/// `SecrDownloadBlock` (secrman ordinal 15).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDownloadBlock(block: *const c_void, size: u32) -> i32 {
    if upload_block(block as *const u8, size) != 1 {
        return 0;
    }
    1
}

#[inline(never)]
fn sce_pre_encrypt_kbit(kbit: *mut u8) -> i32 {
    if mecha_pre_encrypt(0x94, kbit) == 0 {
        return 0;
    }
    if mecha_pre_encrypt(0x95, unsafe { kbit.add(8) }) != 1 {
        return 0;
    }
    1
}

#[inline(never)]
fn sce_pre_encrypt_kc(kc: *mut u8) -> i32 {
    if mecha_pre_encrypt(0x96, kc) == 0 {
        return 0;
    }
    if mecha_pre_encrypt(0x97, unsafe { kc.add(8) }) != 1 {
        return 0;
    }
    1
}

/// `SecrDownloadGetKbit` (secrman ordinal 17).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDownloadGetKbit(port: i32, slot: i32, kbit: *mut c_void) -> i32 {
    let kbit = kbit as *mut u8;
    if sce_pre_encrypt_kbit(kbit) == 0 {
        return 0;
    }
    if card_encrypt(port, slot, kbit) == 0 {
        return 0;
    }
    if card_encrypt(port, slot, unsafe { kbit.add(8) }) == 0 {
        return 0;
    }
    1
}

/// `SecrDownloadGetKc` (secrman ordinal 18).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDownloadGetKc(port: i32, slot: i32, kc: *mut c_void) -> i32 {
    let kc = kc as *mut u8;
    if sce_pre_encrypt_kc(kc) == 0 {
        return 0;
    }
    if card_encrypt(port, slot, kc) == 0 {
        return 0;
    }
    if card_encrypt(port, slot, unsafe { kc.add(8) }) == 0 {
        return 0;
    }
    1
}

/// `SecrDownloadGetICVPS2` (secrman ordinal 19).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDownloadGetICVPS2(icvps2: *mut c_void) -> i32 {
    if mecha_pre_encrypt(0x98, icvps2 as *mut u8) == 0 {
        return 0;
    }
    1
}

/// `SecrDownloadFile` (secrman ordinal 16).
#[no_mangle]
#[inline(never)]
pub extern "C" fn SecrDownloadFile(port: i32, slot: i32, buffer: *mut c_void) -> *mut c_void {
    unsafe {
        let mut bit_table_data = BitTable::new();
        if SecrDownloadHeader(
            port,
            slot,
            buffer,
            &mut bit_table_data,
            core::ptr::null_mut(),
        ) == 0
        {
            return core::ptr::null_mut();
        }
        let mut offset = bit_table_data.header.headersize;
        let mut i = 0u32;
        while i < bit_table_data.header.block_count as u32 {
            let blk = bit_table_data.blocks.as_ptr().add(i as usize);
            if (*blk).flags & 2 != 0 {
                let p = (buffer as *mut u8).add(offset as usize);
                if SecrDownloadBlock(p as *const c_void, (*blk).size) == 0 {
                    return core::ptr::null_mut();
                }
            }
            offset += (*blk).size;
            i += 1;
        }
        let mut kbit = [0u8; 16];
        let mut kcontent = [0u8; 16];
        if SecrDownloadGetKbit(port, slot, kbit.as_mut_ptr() as *mut c_void) == 0 {
            return core::ptr::null_mut();
        }
        if SecrDownloadGetKc(port, slot, kcontent.as_mut_ptr() as *mut c_void) == 0 {
            return core::ptr::null_mut();
        }
        store_kbit(buffer, kbit.as_ptr());
        store_kc(buffer, kcontent.as_ptr());
        if uses_icvps2(buffer) == 1 {
            let mut icvps2 = [0u8; 8];
            if SecrDownloadGetICVPS2(icvps2.as_mut_ptr() as *mut c_void) == 0 {
                return core::ptr::null_mut();
            }
            store_icvps2(buffer, icvps2.as_ptr());
        }
        buffer
    }
}

// ---- loadfile KELF loading (modload callbacks) ----

/// `struct ModloadBitTableDescriptor`, 16 bytes.
#[repr(C)]
struct ModloadBitTableDescriptor {
    header: BitTableHeader,
    blocks: *const BitBlockData,
    padding: u32,
}

type ElfLoadProc = extern "C" fn(*mut c_void, *mut c_void, *mut c_void, *mut c_void) -> i32;
type CheckValidElf = extern "C" fn(*mut c_void, *mut c_void) -> i32;
type GetProgramHeader = extern "C" fn(*mut c_void, *mut c_void) -> i32;
type AllocFromHeap = extern "C" fn(u32) -> *mut c_void;
type DeallocFromHeap = extern "C" fn(*mut c_void);
type ReadChunkCb = extern "C" fn(i32, *mut c_void, *mut c_void) -> i32;
type DecryptBlockFn = extern "C" fn(*const c_void, *mut c_void, u32) -> i32;

/// `SetLoadfileCallbacks_struct_t`, 28 bytes of fn pointers.
#[repr(C)]
struct SetLoadfileCallbacks {
    elf_load_proc: *mut c_void,
    check_valid_ee_elf: *mut c_void,
    elf_get_program_header: *mut c_void,
    elf_load_alloc_buffer_from_heap: *mut c_void,
    elf_load_dealloc_buffer_from_heap: *mut c_void,
    load_kelf_from_card: *mut c_void,
    load_kelf_from_disk: *mut c_void,
}

#[inline(never)]
fn lf_alloc(size: u32) -> *mut c_void {
    unsafe {
        let f: AllocFromHeap = core::mem::transmute((*data()).lf_alloc_from_heap);
        f(size)
    }
}

#[inline(never)]
fn lf_dealloc(p: *mut c_void) {
    unsafe {
        let f: DeallocFromHeap = core::mem::transmute((*data()).lf_dealloc_from_heap);
        f(p)
    }
}

#[inline(never)]
fn lf_check_valid(alloc: *mut c_void, flhs: *mut c_void) -> i32 {
    unsafe {
        let f: CheckValidElf = core::mem::transmute((*data()).lf_check_valid);
        f(alloc, flhs)
    }
}

#[inline(never)]
fn lf_get_program_header(alloc: *mut c_void, flhs: *mut c_void) -> i32 {
    unsafe {
        let f: GetProgramHeader = core::mem::transmute((*data()).lf_get_program_header);
        f(alloc, flhs)
    }
}

#[inline(never)]
fn lf_elf_load_proc(
    alloc: *mut c_void,
    flhs: *mut c_void,
    userdata: *mut c_void,
    read_cb: *mut c_void,
) -> i32 {
    unsafe {
        let f: ElfLoadProc = core::mem::transmute((*data()).lf_elf_load_proc);
        f(alloc, flhs, userdata, read_cb)
    }
}

// allocate_handler_struct field accessors (offsets per modload.h).
#[inline(never)]
fn alloc_read_length(alloc: *mut c_void) -> i32 {
    unsafe { *(alloc as *const i32) }
}
#[inline(never)]
fn alloc_read_offset(alloc: *mut c_void) -> i32 {
    unsafe { *(alloc as *const i32).add(1) }
}
#[inline(never)]
fn alloc_set_read_offset(alloc: *mut c_void, v: i32) {
    unsafe { *((alloc as *mut i32).add(1)) = v };
}
#[inline(never)]
fn alloc_ring_index(alloc: *mut c_void) -> i32 {
    unsafe { *(alloc as *const i32).add(10) }
}
#[inline(never)]
fn ring_entry(alloc: *mut c_void, idx: i32) -> *mut u8 {
    unsafe { (alloc as *mut u8).add(8 + (idx as usize) * 16) }
}
#[inline(never)]
fn ring_buffer_base(entry: *mut u8) -> *mut u8 {
    unsafe { *(entry as *const *mut u8) }
}
#[inline(never)]
fn ring_set_offset(entry: *mut u8, v: i32) {
    unsafe { *((entry as *mut i32).add(1)) = v };
}

#[inline(never)]
fn loadfile_setup_descriptor(
    desc: *mut ModloadBitTableDescriptor,
    fd: i32,
    port: i32,
    slot: i32,
    device: i32,
) -> i32 {
    unsafe {
        if io_lseek(fd, 0, 0) != 0 {
            return -204;
        }
        let mut header = [0u8; KELF_HEADER_SIZE];
        if io_read(fd, header.as_mut_ptr() as *mut c_void, KELF_HEADER_SIZE as u32)
            != KELF_HEADER_SIZE as i32
        {
            return -204;
        }
        let header_length = get_header_length(header.as_ptr() as *const c_void);
        let header_buffer = lf_alloc(header_length as u32);
        if header_buffer.is_null() {
            return -400;
        }
        if io_lseek(fd, 0, 0) != 0 {
            lf_dealloc(header_buffer);
            return -201;
        }
        if io_read(fd, header_buffer, header_length as u32) != header_length as i32 {
            lf_dealloc(header_buffer);
            return -204;
        }
        let bit_table_data =
            (header_buffer as *mut u8).add(get_bittable_offset(header_buffer) as usize)
                as *mut BitTable;
        let header_result = if device == 0 {
            SecrCardBootHeader(port, slot, header_buffer, bit_table_data, core::ptr::null_mut())
        } else if device == 1 {
            SecrDiskBootHeader(header_buffer, bit_table_data, core::ptr::null_mut())
        } else {
            // Upstream leaks HeaderBuffer on this path.
            return -1;
        };
        if header_result != 1 {
            lf_dealloc(header_buffer);
            return -201;
        }
        (*desc).header = (*bit_table_data).header;
        (*desc).blocks = (*bit_table_data).blocks.as_ptr();
        0
    }
}

#[inline(never)]
fn loadfile_read_callback_common(
    fd: i32,
    alloc: *mut c_void,
    desc: *const ModloadBitTableDescriptor,
    decrypt_fn: DecryptBlockFn,
) -> i32 {
    unsafe {
        let entry = ring_entry(alloc, alloc_ring_index(alloc));
        ring_set_offset(entry, alloc_read_offset(alloc));
        let buffer_base = ring_buffer_base(entry);
        let mut payload_length: u32 = 0;
        let mut i: u32 = 0;
        let block_count = (*desc).header.block_count as u32;
        while i < block_count {
            let bsz = (*(*desc).blocks.add(i as usize)).size;
            if (alloc_read_offset(alloc) as u32) < payload_length + bsz {
                break;
            }
            payload_length += bsz;
            i += 1;
        }
        // Safety deviation: upstream reads blocks[i] past
        // the end when the offset is beyond the payload.
        let cur_flags = if i < block_count {
            (*(*desc).blocks.add(i as usize)).flags
        } else {
            0
        };
        let excess0 = payload_length.wrapping_sub(alloc_read_offset(alloc) as u32);
        if excess0 != 0 && (cur_flags & 3) != 0 {
            return -201;
        }
        let mut excess_block_num = i;
        let mut block_ptr = buffer_base.add(excess0 as usize);
        let mut excess = excess0;
        while i < block_count {
            let bsz = (*(*desc).blocks.add(i as usize)).size;
            if bsz + excess >= alloc_read_length(alloc) as u32 {
                if (*(*desc).blocks.add(i as usize)).flags & 3 == 0 {
                    excess = alloc_read_length(alloc) as u32;
                }
                break;
            }
            excess += bsz;
            i += 1;
        }
        if io_read(fd, buffer_base as *mut c_void, excess) as u32 != excess {
            return -204;
        }
        alloc_set_read_offset(alloc, alloc_read_offset(alloc) + excess as i32);
        while excess_block_num < i {
            let blk = (*desc).blocks.add(excess_block_num as usize);
            if (*blk).flags & 3 != 0 {
                if decrypt_fn(
                    block_ptr as *const c_void,
                    block_ptr as *mut c_void,
                    (*blk).size,
                ) != 1
                {
                    return -201;
                }
            }
            block_ptr = block_ptr.add((*blk).size as usize);
            excess_block_num += 1;
        }
        0
    }
}

extern "C" fn loadfile_read_callback_card(
    fd: i32,
    alloc: *mut c_void,
    userdata: *mut c_void,
) -> i32 {
    let f: DecryptBlockFn = SecrCardBootBlock;
    loadfile_read_callback_common(fd, alloc, userdata as *const ModloadBitTableDescriptor, f)
}

extern "C" fn loadfile_read_callback_disk(
    fd: i32,
    alloc: *mut c_void,
    userdata: *mut c_void,
) -> i32 {
    let f: DecryptBlockFn = SecrDiskBootBlock;
    loadfile_read_callback_common(fd, alloc, userdata as *const ModloadBitTableDescriptor, f)
}

#[inline(never)]
fn load_kelf_common(
    alloc: *mut c_void,
    flhs: *mut c_void,
    port: i32,
    slot: i32,
    result_out: *mut i32,
    result_module_out: *mut i32,
    device: i32,
    decrypt: ReadChunkCb,
) -> i32 {
    unsafe {
        let mut desc = ModloadBitTableDescriptor {
            header: BitTableHeader {
                headersize: 0,
                block_count: 0,
                pad: [0; 3],
            },
            blocks: core::ptr::null(),
            padding: 0,
        };
        let fd = *(flhs as *const i32);
        if loadfile_setup_descriptor(&mut desc, fd, port, slot, device) != 0 {
            return -201;
        }
        let headersize = desc.header.headersize as i32;
        if io_lseek(fd, headersize, 0) as u32 != headersize as u32 {
            return -204;
        }
        if decrypt(fd, alloc, &mut desc as *mut ModloadBitTableDescriptor as *mut c_void) != 0 {
            return -204;
        }
        if lf_check_valid(alloc, flhs) != 0 {
            Kprintf(b"don't get elf header\n\0".as_ptr());
            return -201;
        }
        if lf_get_program_header(alloc, flhs) != 0 {
            Kprintf(b"don't get program header\n\0".as_ptr());
            return -201;
        }
        if lf_elf_load_proc(
            alloc,
            flhs,
            &mut desc as *mut ModloadBitTableDescriptor as *mut c_void,
            decrypt as *const c_void as *mut c_void,
        ) != 0
        {
            Kprintf(b"load elf error\n\0".as_ptr());
            return -201;
        }
        // elf_header.e_entry at flhs+16+24.
        *result_out = core::ptr::read_unaligned((flhs as *const u8).add(40) as *const i32);
        *result_module_out = 0;
        0
    }
}

extern "C" fn load_kelf_from_card(
    alloc: *mut c_void,
    flhs: *mut c_void,
    port: i32,
    slot: i32,
    result_out: *mut i32,
    result_module_out: *mut i32,
) -> i32 {
    load_kelf_common(
        alloc,
        flhs,
        port,
        slot,
        result_out,
        result_module_out,
        0,
        loadfile_read_callback_card,
    )
}

extern "C" fn load_kelf_from_disk(
    alloc: *mut c_void,
    flhs: *mut c_void,
    result_out: *mut i32,
    result_module_out: *mut i32,
) -> i32 {
    load_kelf_common(
        alloc,
        flhs,
        0,
        0,
        result_out,
        result_module_out,
        1,
        loadfile_read_callback_disk,
    )
}

extern "C" fn secr_get_loadfile_callbacks(callbackinfo: *mut SetLoadfileCallbacks) {
    unsafe {
        let d = data();
        let info = &mut *callbackinfo;
        (*d).lf_elf_load_proc = info.elf_load_proc as usize;
        (*d).lf_check_valid = info.check_valid_ee_elf as usize;
        (*d).lf_get_program_header = info.elf_get_program_header as usize;
        (*d).lf_alloc_from_heap = info.elf_load_alloc_buffer_from_heap as usize;
        (*d).lf_dealloc_from_heap = info.elf_load_dealloc_buffer_from_heap as usize;
        info.load_kelf_from_card = load_kelf_from_card as *const c_void as *mut c_void;
        info.load_kelf_from_disk = load_kelf_from_disk as *const c_void as *mut c_void;
    }
}

#[inline(never)]
fn register_callback_handlers() {
    unsafe {
        SetSecrmanCallbacks(
            SecrCardBootFile as *const c_void as *mut c_void,
            SecrDiskBootFile as *const c_void as *mut c_void,
            secr_get_loadfile_callbacks as *const c_void as *mut c_void,
        );
    }
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `Secrman` unload entry (export ordinal 2, upstream `_exit`).
#[no_mangle]
pub extern "C" fn _exit(_argc: i32, _argv: *mut u8) -> i32 {
    MODULE_NO_RESIDENT_END
}

extern "C" {
    /// `secrman` v1.4 export table (defined in asm below).
    static _exp_secrman: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_secrman))
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(exp_ptr()) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    reset_mc_handlers();
    register_callback_handlers();
    MODULE_RESIDENT_END
}

// secrman v1.4 export table (upstream exports.tab). The arcade
// flavor appends SecrAuthDongle at ordinal 20.
#[cfg(feature = "arcade")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_secrman\n",
    "_exp_secrman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0104\n",
    ".short 0\n",
    ".ascii \"secrman\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _exit\n",
    ".word _retonly\n",
    ".word SecrSetMcCommandHandler\n",
    ".word SecrSetMcDevIDHandler\n",
    ".word SecrAuthCard\n",
    ".word SecrResetAuthCard\n",
    ".word SecrCardBootHeader\n",
    ".word SecrCardBootBlock\n",
    ".word SecrCardBootFile\n",
    ".word SecrDiskBootHeader\n",
    ".word SecrDiskBootBlock\n",
    ".word SecrDiskBootFile\n",
    ".word SecrDownloadHeader\n",
    ".word SecrDownloadBlock\n",
    ".word SecrDownloadFile\n",
    ".word SecrDownloadGetKbit\n",
    ".word SecrDownloadGetKc\n",
    ".word SecrDownloadGetICVPS2\n",
    ".word SecrAuthDongle\n",
    ".word 0\n",
);
#[cfg(not(feature = "arcade"))]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_secrman\n",
    "_exp_secrman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0104\n",
    ".short 0\n",
    ".ascii \"secrman\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _exit\n",
    ".word _retonly\n",
    ".word SecrSetMcCommandHandler\n",
    ".word SecrSetMcDevIDHandler\n",
    ".word SecrAuthCard\n",
    ".word SecrResetAuthCard\n",
    ".word SecrCardBootHeader\n",
    ".word SecrCardBootBlock\n",
    ".word SecrCardBootFile\n",
    ".word SecrDiskBootHeader\n",
    ".word SecrDiskBootBlock\n",
    ".word SecrDiskBootFile\n",
    ".word SecrDownloadHeader\n",
    ".word SecrDownloadBlock\n",
    ".word SecrDownloadFile\n",
    ".word SecrDownloadGetKbit\n",
    ".word SecrDownloadGetKc\n",
    ".word SecrDownloadGetICVPS2\n",
    ".word 0\n",
);
