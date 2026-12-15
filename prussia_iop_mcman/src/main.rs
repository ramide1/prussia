//! `mcman` IOP module (ps2sdk XMCMAN port, library layer step 1):
//! registers the `mcman` v2.3 export table (54 entries, exactly as
//! `exports.tab`) that mcserv links against, and implements every
//! `Mc*` entry point with the upstream no-card outcomes:
//! detect/probe fails with `sceMcResFailDetect` (-12), invalid-fd
//! operations with `sceMcResDeniedPermit` (-5), `McGetMcType` 0
//! (`sceMcTypeNoCard`), `McGetFormat`/`McGetFreeClusters` 0,
//! `McRetOnly` 0. `McDataChecksum` is the real ECC algorithm
//! (pure computation, ported with its xor table).
//!
//! The sio2 card protocol layer (`mcsio2.c`) is ported: packet
//! builder, transfers over the rsio2man imports, PS2/PS1/PDA
//! probes behind `McDetectCard`, `McGetCardSpec`, and the raw
//! page primitives (`McReadPage`/`McWritePage`/`McEraseBlock2`,
//! PS1/PDA page read/write). Not yet ported: the secrman-auth
//! probe behind `McDetectCard2`, the PS1/PS2 filesystem layers
//! (open/read/write/seek/dir/format on a present card), ECC
//! correction on read, and the `mc0:`/`mc1:` IOMAN devices
//! (`mcdev.c`).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o mcman.irx
//! target/iop/release/prussia_iop_mcman`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::RegisterLibraryEntries;
use prussia_iop_rt::imports::{
    sio2_mc_transfer_init, sio2_mtap_change_slot, sio2_transfer, sio2_transfer_reset,
    IrxExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("mcman", 2, 11);

/// `sceMcResSucceed`.
const RES_SUCCEED: i32 = 0;
/// `sceMcResDeniedPermit`.
const RES_DENIED_PERMIT: i32 = -5;
/// `sceMcResFailDetect`.
const RES_FAIL_DETECT: i32 = -12;
/// `sceMcTypeNoCard`.
const TYPE_NONE: u8 = 0;
/// `sceMcTypePS1`.
const TYPE_PS1: u8 = 1;
/// `sceMcTypePS2`.
const TYPE_PS2: u8 = 2;
/// `sceMcTypePDA`.
const TYPE_PDA: u8 = 3;
/// `sceMcResDeniedPS1Permit`.
const RES_DENIED_PS1_PERMIT: i32 = -51;
/// `sceMcResNoFormat`.
const RES_NO_FORMAT: i32 = -2;
/// Card flags: ECC in use (`CF_USE_ECC`).
const CF_USE_ECC: u8 = 0x01;

static mut PS1_CARD_FLAG: bool = true;

fn ps1_card_flag() -> bool {
    let p = core::hint::black_box(core::ptr::addr_of!(PS1_CARD_FLAG));
    unsafe { *p }
}

fn set_ps1_card_flag(v: bool) {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(PS1_CARD_FLAG));
    unsafe { *p = v };
}

/// Card detection (`mcman_detectcard`, XMCMAN): probe PS2, then
/// PS1/PDA, recording the outcome in the devinfo slot. Bounds
/// are checked here (upstream indexes devinfos unchecked).
fn detectcard(port: i32, slot: i32) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    let cardtype = devinfo(port, slot).cardtype;
    let mut r: i32;
    if cardtype == TYPE_NONE || cardtype == TYPE_PS2 {
        r = probe_ps2_card2(port, slot);
        if r < -9 {
            r = probe_ps1_card2(port, slot);
            if r >= -9 {
                if probe_pda_card(port, slot) != RES_SUCCEED {
                    devinfo(port, slot).cardtype = TYPE_PS1;
                    return if ps1_card_flag() { r } else { RES_DENIED_PS1_PERMIT };
                } else {
                    devinfo(port, slot).cardtype = TYPE_PDA;
                    return r;
                }
            }
        } else {
            devinfo(port, slot).cardtype = TYPE_PS2;
            return r;
        }
    } else {
        r = probe_ps1_card2(port, slot);
        if r != 0 {
            if r < -9 || r >= 0 {
                r = probe_ps2_card2(port, slot);
                if r >= -9 {
                    devinfo(port, slot).cardtype = TYPE_PS2;
                    return r;
                }
            } else if probe_pda_card(port, slot) != RES_SUCCEED {
                devinfo(port, slot).cardtype = TYPE_PS1;
                return if ps1_card_flag() { r } else { RES_DENIED_PS1_PERMIT };
            } else {
                devinfo(port, slot).cardtype = TYPE_PDA;
                return r;
            }
        } else if ps1_card_flag() {
            return RES_SUCCEED;
        } else if cardtype == TYPE_PS1 {
            return RES_DENIED_PS1_PERMIT;
        } else {
            return RES_SUCCEED;
        }
    }
    let d = devinfo(port, slot);
    d.cardtype = TYPE_NONE;
    d.cardform = 0;
    // mcman_invhandles/mcman_clearcache: no fd handles or cache
    // layer yet (filesystem step), nothing to invalidate.
    r
}

fn detect() -> i32 {
    RES_FAIL_DETECT
}

/// Detect gate for filesystem-layer operations not yet ported:
/// run the real probe; a present card reaches the (pending)
/// filesystem layer and fails DENIED_PERMIT for now.
fn detect_gated(port: i32, slot: i32) -> i32 {
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    RES_DENIED_PERMIT
}

/// `McDetectCard` (export 5): real sio2 probes (mcsio2 layer).
#[no_mangle]
pub extern "C" fn McDetectCard(port: i32, slot: i32) -> i32 {
    detectcard(port, slot)
}

/// `McDetectCard2` (export 21, XMCMAN only): its probe path runs
/// the secrman-authenticated `mcman_probePS2Card`, not yet
/// ported; reported as detect failure (documented).
#[no_mangle]
pub extern "C" fn McDetectCard2(_port: i32, _slot: i32) -> i32 {
    detect()
}

/// `McOpen` (export 6): detect-gated upstream; the filesystem
/// open layer is not ported yet, so a present card still fails
/// here (DENIED_PERMIT) until the ps2mc/ps1mc step.
#[no_mangle]
pub extern "C" fn McOpen(port: i32, slot: i32, _filename: *const u8, _flags: i32) -> i32 {
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    RES_DENIED_PERMIT
}

/// `McClose` (export 7): no fd is ever valid in this layer yet.
#[no_mangle]
pub extern "C" fn McClose(_fd: i32) -> i32 {
    RES_DENIED_PERMIT
}

/// `McRead` (export 8).
#[no_mangle]
pub extern "C" fn McRead(_fd: i32, _buf: *mut c_void, _length: i32) -> i32 {
    RES_DENIED_PERMIT
}

/// `McWrite` (export 9).
#[no_mangle]
pub extern "C" fn McWrite(_fd: i32, _buf: *mut c_void, _length: i32) -> i32 {
    RES_DENIED_PERMIT
}

/// `McSeek` (export 10).
#[no_mangle]
pub extern "C" fn McSeek(_fd: i32, _offset: i32, _origin: i32) -> i32 {
    RES_DENIED_PERMIT
}

/// `McFormat` (export 11): detect-gated.
#[no_mangle]
pub extern "C" fn McFormat(port: i32, slot: i32) -> i32 {
    detect_gated(port, slot)
}

/// `McGetDir` (export 12): detect-gated.
#[no_mangle]
pub extern "C" fn McGetDir(
    port: i32,
    slot: i32,
    _dirname: *const u8,
    _flags: i32,
    _maxent: i32,
    _info: *mut c_void,
) -> i32 {
    detect_gated(port, slot)
}

/// `McDelete` (export 13): detect-gated.
#[no_mangle]
pub extern "C" fn McDelete(
    port: i32,
    slot: i32,
    _filename: *const u8,
    _flags: i32,
) -> i32 {
    detect_gated(port, slot)
}

/// `McFlush` (export 14): invalid fd yields DENIED_PERMIT upstream.
#[no_mangle]
pub extern "C" fn McFlush(_fd: i32) -> i32 {
    RES_DENIED_PERMIT
}

/// `McChDir` (export 15): detect-gated.
#[no_mangle]
pub extern "C" fn McChDir(
    port: i32,
    slot: i32,
    _newdir: *const u8,
    _currentdir: *mut u8,
) -> i32 {
    detect_gated(port, slot)
}

/// `McSetFileInfo` (export 16): detect-gated.
#[no_mangle]
pub extern "C" fn McSetFileInfo(
    port: i32,
    slot: i32,
    _filename: *const u8,
    _info: *mut c_void,
    _flags: i32,
) -> i32 {
    detect_gated(port, slot)
}

/// `McEraseBlock2` (export 17, XMCMAN spelling): real erase (mcsio2).
#[no_mangle]
pub extern "C" fn McEraseBlock2(
    port: i32,
    slot: i32,
    block: i32,
    pagebuf: *mut *mut c_void,
    eccbuf: *mut c_void,
) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    mc_erase_block(port, slot, block, pagebuf, eccbuf)
}

/// `McReadPage` (export 18): real page read (mcsio2). The ECC
/// correction wrapper in main.c (`mcman_correctdata`) is part of
/// the filesystem step; the raw page arrives uncorrected here.
#[no_mangle]
pub extern "C" fn McReadPage(
    port: i32,
    slot: i32,
    page: i32,
    buf: *mut c_void,
) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    let mut ecc = [0u8; 32];
    mc_read_page(port, slot, page, buf as *mut u8, ecc.as_mut_ptr())
}

/// `McWritePage` (export 19): real page write (mcsio2).
#[no_mangle]
pub extern "C" fn McWritePage(
    port: i32,
    slot: i32,
    page: i32,
    pagebuf: *mut c_void,
    eccbuf: *mut c_void,
) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    mc_write_page(port, slot, page, pagebuf as *const u8, eccbuf as *const u8)
}

/// XOR table for the ECC checksum (`mcman_xortable`, main.c).
static XOR_TABLE: [u8; 256] = [
    0x00, 0x87, 0x96, 0x11, 0xA5, 0x22, 0x33, 0xB4, 0xB4, 0x33, 0x22, 0xA5, 0x11, 0x96, 0x87, 0x00,
    0xC3, 0x44, 0x55, 0xD2, 0x66, 0xE1, 0xF0, 0x77, 0x77, 0xF0, 0xE1, 0x66, 0xD2, 0x55, 0x44, 0xC3,
    0xD2, 0x55, 0x44, 0xC3, 0x77, 0xF0, 0xE1, 0x66, 0x66, 0xE1, 0xF0, 0x77, 0xC3, 0x44, 0x55, 0xD2,
    0x11, 0x96, 0x87, 0x00, 0xB4, 0x33, 0x22, 0xA5, 0xA5, 0x22, 0x33, 0xB4, 0x00, 0x87, 0x96, 0x11,
    0xE1, 0x66, 0x77, 0xF0, 0x44, 0xC3, 0xD2, 0x55, 0x55, 0xD2, 0xC3, 0x44, 0xF0, 0x77, 0x66, 0xE1,
    0x22, 0xA5, 0xB4, 0x33, 0x87, 0x00, 0x11, 0x96, 0x96, 0x11, 0x00, 0x87, 0x33, 0xB4, 0xA5, 0x22,
    0x33, 0xB4, 0xA5, 0x22, 0x96, 0x11, 0x00, 0x87, 0x87, 0x00, 0x11, 0x96, 0x22, 0xA5, 0xB4, 0x33,
    0xF0, 0x77, 0x66, 0xE1, 0x55, 0xD2, 0xC3, 0x44, 0x44, 0xC3, 0xD2, 0x55, 0xE1, 0x66, 0x77, 0xF0,
    0xF0, 0x77, 0x66, 0xE1, 0x55, 0xD2, 0xC3, 0x44, 0x44, 0xC3, 0xD2, 0x55, 0xE1, 0x66, 0x77, 0xF0,
    0x33, 0xB4, 0xA5, 0x22, 0x96, 0x11, 0x00, 0x87, 0x87, 0x00, 0x11, 0x96, 0x22, 0xA5, 0xB4, 0x33,
    0x22, 0xA5, 0xB4, 0x33, 0x87, 0x00, 0x11, 0x96, 0x96, 0x11, 0x00, 0x87, 0x33, 0xB4, 0xA5, 0x22,
    0xE1, 0x66, 0x77, 0xF0, 0x44, 0xC3, 0xD2, 0x55, 0x55, 0xD2, 0xC3, 0x44, 0xF0, 0x77, 0x66, 0xE1,
    0x11, 0x96, 0x87, 0x00, 0xB4, 0x33, 0x22, 0xA5, 0xA5, 0x22, 0x33, 0xB4, 0x00, 0x87, 0x96, 0x11,
    0xD2, 0x55, 0x44, 0xC3, 0x77, 0xF0, 0xE1, 0x66, 0x66, 0xE1, 0xF0, 0x77, 0xC3, 0x44, 0x55, 0xD2,
    0xC3, 0x44, 0x55, 0xD2, 0x66, 0xE1, 0xF0, 0x77, 0x77, 0xF0, 0xE1, 0x66, 0xD2, 0x55, 0x44, 0xC3,
    0x00, 0x87, 0x96, 0x11, 0xA5, 0x22, 0x33, 0xB4, 0xB4, 0x33, 0x22, 0xA5, 0x11, 0x96, 0x87, 0x00,
];

/// `McDataChecksum` (export 20): page ECC over 128 bytes.
#[no_mangle]
pub extern "C" fn McDataChecksum(buf: *const u8, ecc: *mut u8) {
    // Copy the table to the stack first: indexing the static
    // directly makes LLVM CSE one HI16 across many LO16s, which
    // srxfixup --irx1 rejects.
    let table = unsafe { *core::hint::black_box(core::ptr::addr_of!(XOR_TABLE)) };
    let mut a2: i32 = 0;
    let mut a3: i32 = 0;
    let mut t0: i32 = 0;
    for i in 0..0x80i32 {
        let v = table[unsafe { *buf.add(i as usize) } as usize] as i32;
        a2 ^= v;
        if v & 0x80 != 0 {
            a3 ^= !i;
            t0 ^= i;
        }
    }
    unsafe {
        *ecc = (!a2 & 0x77) as u8;
        *ecc.add(1) = (!a3 & 0x7F) as u8;
        *ecc.add(2) = (!t0 & 0x7F) as u8;
    }
}

/// `McGetFormat` (export 22): devinfo cardform.
#[no_mangle]
pub extern "C" fn McGetFormat(port: i32, slot: i32) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return 0;
    }
    devinfo(port, slot).cardform
}

/// `McGetEntSpace` (export 23): detect-gated.
#[no_mangle]
pub extern "C" fn McGetEntSpace(
    port: i32,
    slot: i32,
    _dirname: *const u8,
) -> i32 {
    detect_gated(port, slot)
}

/// `McReplaceBadBlock` (export 24): no-op without a card.
#[no_mangle]
pub extern "C" fn McReplaceBadBlock() -> i32 {
    RES_SUCCEED
}

/// `McCloseAll` (export 25): no handles are ever open.
#[no_mangle]
pub extern "C" fn McCloseAll() -> i32 {
    RES_SUCCEED
}

/// `McReadPS1PDACard` (export 29): real PS1/PDA page read (mcsio2).
#[no_mangle]
pub extern "C" fn McReadPS1PDACard(
    port: i32,
    slot: i32,
    page: i32,
    buf: *mut c_void,
) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    mc_read_ps1_pda_card(port, slot, page, buf as *mut u8)
}

/// `McWritePS1PDACard` (export 30): real PS1/PDA page write (mcsio2).
#[no_mangle]
pub extern "C" fn McWritePS1PDACard(
    port: i32,
    slot: i32,
    page: i32,
    buf: *mut c_void,
) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    mc_write_ps1_pda_card(port, slot, page, buf as *const u8)
}

/// `McUnformat` (export 36): detect-gated.
#[no_mangle]
pub extern "C" fn McUnformat(port: i32, slot: i32) -> i32 {
    detect_gated(port, slot)
}

/// `McRetOnly` (export 37): always succeeds upstream.
#[no_mangle]
pub extern "C" fn McRetOnly(_fd: i32) -> i32 {
    RES_SUCCEED
}

/// `McGetFreeClusters` (export 38): upstream scans the FAT when
/// cardform > 0 (filesystem layer, not yet ported); 0 otherwise
/// and for now always.
#[no_mangle]
pub extern "C" fn McGetFreeClusters(_port: i32, _slot: i32) -> i32 {
    0
}

/// `McGetMcType` (export 39): devinfo cardtype.
#[no_mangle]
pub extern "C" fn McGetMcType(port: i32, slot: i32) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return TYPE_NONE as i32;
    }
    devinfo(port, slot).cardtype as i32
}

/// `McSetPS1CardFlag` (export 40).
#[no_mangle]
pub extern "C" fn McSetPS1CardFlag(flag: i32) {
    set_ps1_card_flag(flag != 0);
    let _ = ps1_card_flag();
}

/// `McGetModuleInfo` (export 42): returns `&_irx_id` upstream
/// (the identity block declared by `irx_id!` above).
#[no_mangle]
pub extern "C" fn McGetModuleInfo() -> *const prussia_iop_rt::IrxId {
    core::ptr::addr_of!(_irx_id)
}

/// `McGetCardSpec` (export 43): real sio2 spec probe (mcsio2).
#[no_mangle]
pub extern "C" fn McGetCardSpec(
    port: i32,
    slot: i32,
    pagesize: *mut i16,
    blocksize: *mut u16,
    cardsize: *mut i32,
    flags: *mut u8,
) -> i32 {
    if !(0..4).contains(&port) || !(0..4).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    mc_get_card_spec(port, slot, pagesize, blocksize, cardsize, flags)
}

/// `McGetFATentry` (export 44): no card.
#[no_mangle]
pub extern "C" fn McGetFATentry(
    _port: i32,
    _slot: i32,
    _fat_index: i32,
    _fat_entry: *mut i32,
) -> i32 {
    detect()
}

/// `McCheckBlock` (export 45): no card.
#[no_mangle]
pub extern "C" fn McCheckBlock(_port: i32, _slot: i32, _block: i32) -> i32 {
    detect()
}

/// `McSetFATentry` (export 46): no card.
#[no_mangle]
pub extern "C" fn McSetFATentry(
    _port: i32,
    _slot: i32,
    _fat_index: i32,
    _fat_entry: i32,
) -> i32 {
    detect()
}

/// `McReadDirEntry` (export 47): no card.
#[no_mangle]
pub extern "C" fn McReadDirEntry(
    _port: i32,
    _slot: i32,
    _cluster: i32,
    _fsindex: i32,
    _pfse: *mut *mut c_void,
) -> i32 {
    detect()
}

/// `Mc1stCacheEntSetWrFlagOff` (export 48): cache no-op.
#[no_mangle]
pub extern "C" fn Mc1stCacheEntSetWrFlagOff() {}

/// `McCreateDirentry` (export 49): no card.
#[no_mangle]
pub extern "C" fn McCreateDirentry(
    _port: i32,
    _slot: i32,
    _parent_cluster: i32,
    _num_entries: i32,
    _cluster: i32,
    _ctime: *const c_void,
) -> i32 {
    detect()
}

/// `McReadCluster` (export 50): no card.
#[no_mangle]
pub extern "C" fn McReadCluster(
    _port: i32,
    _slot: i32,
    _cluster: i32,
    _pmce: *mut *mut c_void,
) -> i32 {
    detect()
}

/// `McFlushCache` (export 51): no card.
#[no_mangle]
pub extern "C" fn McFlushCache(_port: i32, _slot: i32) -> i32 {
    detect()
}

/// `McSetDirEntryState` (export 52): no card.
#[no_mangle]
pub extern "C" fn McSetDirEntryState(
    _port: i32,
    _slot: i32,
    _cluster: i32,
    _fsindex: i32,
    _flags: i32,
) -> i32 {
    detect()
}

/// Empty export slot (`_dummy` in exports.tab).
#[no_mangle]
pub extern "C" fn _dummy() {}

extern "C" {
    /// `mcman` v2.3 export table (asm below).
    static _exp_mcman: IrxExportTable;
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    if unsafe { RegisterLibraryEntries(core::ptr::addr_of!(_exp_mcman)) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    init_ps2_com();
    init_ps1_pda_com();
    // Upstream also initialises the cache and the mc0:/mc1:
    // devices here; those land with the filesystem step.
    MODULE_RESIDENT_END
}

// ============================================================
// mcsio2 layer (port of mcsio2.c): sio2 packet builder, card
// protocol transfers, probes, page primitives.
// ============================================================

/// One sliced-DMA argument (`struct _sio2_dma_arg`, 12 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct Sio2DmaArg {
    addr: *mut u8,
    size: i32,
    count: i32,
}

/// `sio2_transfer_data_t` (sio2man.h), 148 bytes.
#[repr(C)]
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
    const fn zeroed() -> Self {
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
            in_dma: Sio2DmaArg {
                addr: core::ptr::null_mut(),
                size: 0,
                count: 0,
            },
            out_dma: Sio2DmaArg {
                addr: core::ptr::null_mut(),
                size: 0,
                count: 0,
            },
        }
    }
}

const _: () = assert!(core::mem::size_of::<TransferData>() == 148);

/// `MCDevInfo` (mcman-internal.h), 384 bytes.
#[repr(C)]
#[derive(Clone, Copy)]
struct DevInfo {
    magic: [u8; 28],
    version: [u8; 12],
    pagesize: i16,
    pages_per_cluster: u16,
    blocksize: u16,
    unused: u16,
    clusters_per_card: u32,
    alloc_offset: u32,
    alloc_end: u32,
    rootdir_cluster: u32,
    backup_block1: u32,
    backup_block2: u32,
    unused2: [u8; 8],
    ifc_list: [u32; 32],
    bad_block_list: [i32; 32],
    cardtype: u8,
    cardflags: u8,
    unused3: u16,
    cluster_size: u32,
    fat_entries_per_cluster: u32,
    clusters_per_block: u32,
    cardform: i32,
    rootdir_cluster2: u32,
    unknown1: u32,
    unknown2: u32,
    max_allocatable_clusters: u32,
    unknown3: u32,
    unknown4: u32,
    unknown5: i32,
}

const _: () = assert!(core::mem::size_of::<DevInfo>() == 384);

impl DevInfo {
    const fn zeroed() -> Self {
        Self {
            magic: [0; 28],
            version: [0; 12],
            pagesize: 0,
            pages_per_cluster: 0,
            blocksize: 0,
            unused: 0,
            clusters_per_card: 0,
            alloc_offset: 0,
            alloc_end: 0,
            rootdir_cluster: 0,
            backup_block1: 0,
            backup_block2: 0,
            unused2: [0; 8],
            ifc_list: [0; 32],
            bad_block_list: [0; 32],
            cardtype: 0,
            cardflags: 0,
            unused3: 0,
            cluster_size: 0,
            fat_entries_per_cluster: 0,
            clusters_per_block: 0,
            cardform: 0,
            rootdir_cluster2: 0,
            unknown1: 0,
            unknown2: 0,
            max_allocatable_clusters: 0,
            unknown3: 0,
            unknown4: 0,
            unknown5: 0,
        }
    }
}

static mut DEVINFOS: [DevInfo; 16] = [DevInfo::zeroed(); 16];
static mut PACKET: TransferData = TransferData::zeroed();
static mut PACKET_PS1: TransferData = TransferData::zeroed();
static mut WDMA_BUFS: [u8; 0x0b * 0x90] = [0; 0x0b * 0x90];
static mut RDMA_BUFS: [u8; 0x0b * 0x90] = [0; 0x0b * 0x90];
static mut INBUFS_PS1: [u8; 0x90] = [0; 0x90];
static mut OUTBUFS_PS1: [u8; 0x90] = [0; 0x90];
static mut TIMERTHICK: u32 = 0;

#[inline(never)]
fn devinfo(port: i32, slot: i32) -> &'static mut DevInfo {
    let base = core::hint::black_box(core::ptr::addr_of_mut!(DEVINFOS))
        as *mut DevInfo;
    let idx = (port as usize) * 4 + slot as usize;
    unsafe { &mut *base.add(idx) }
}

#[inline(never)]
fn packet_mut() -> *mut TransferData {
    core::hint::black_box(core::ptr::addr_of_mut!(PACKET))
}

#[inline(never)]
fn packet_ps1_mut() -> *mut TransferData {
    core::hint::black_box(core::ptr::addr_of_mut!(PACKET_PS1))
}

#[inline(never)]
fn out_dma_buf() -> *mut u8 {
    let pkt = packet_mut();
    unsafe { (*pkt).out_dma.addr }
}

/// `mcman_wmemset`: fill `size` bytes (word-granular) with `value`.
fn wmemset(buf: *mut u8, size: usize, value: i32) {
    let mut p = buf as *mut i32;
    let mut n = (size >> 2) as i32 - 1;
    if n > -1 {
        loop {
            unsafe {
                *p = value;
                p = p.add(1);
            }
            n -= 1;
            if n <= -1 {
                break;
            }
        }
    }
}

/// `mcman_calcEDC`: XOR checksum over `size` bytes, low byte.
fn calc_edc(buf: *const u8, size: i32) -> i32 {
    let mut checksum: u32 = 0;
    if size > 0 {
        for i in 0..size as usize {
            checksum ^= unsafe { *buf.add(i) } as u32;
        }
    }
    (checksum & 0xff) as i32
}

/// `mcman_sparesize`: spare (ECC) bytes per page.
fn spare_size(port: i32, slot: i32) -> i32 {
    ((devinfo(port, slot).pagesize as i32 + 0x1f) >> 5)
}

/// Command table (`mcman_cmdtable`, mcsio2.c): (command, length)
/// pairs indexed by sio2packet_add command number.
const CMD_TABLE: [u8; 36] = [
    0x11, 0x04, 0x12, 0x04, 0x21, 0x09, 0x22, 0x09, 0x23, 0x09, 0x24, 0x86, 0x25, 0x04, 0x26, 0x0d,
    0x27, 0x05, 0x28, 0x05, 0x42, 0x86, 0x43, 0x86, 0x81, 0x04, 0x82, 0x04, 0x42, 0x06, 0x43, 0x06,
    0xbf, 0x05, 0xf3, 0x05,
];

#[inline(never)]
fn packet_child(pkt: *mut TransferData, port: i32, slot: i32, cmd: i32, buf: *const u8, pos: usize) {
    let p = unsafe { (*pkt).in_dma.addr.add(pos) };
    let wr = |off: usize, v: u8| unsafe { *p.add(off) = v };
    match cmd - 1 {
        // wdma_00: clear arg byte
        0 => wr(2, 0x00),
        // wdma_u32: copy u32 arg + EDC
        1 | 2 | 3 => {
            wr(2, unsafe { *buf });
            wr(3, unsafe { *buf.add(1) });
            wr(4, unsafe { *buf.add(2) });
            wr(5, unsafe { *buf.add(3) });
            wr(6, calc_edc(unsafe { p.add(2) }, 4) as u8);
        }
        // wdma_u8
        4 | 15 => wr(2, unsafe { *buf }),
        // wdma_5a: termination code
        7 => wr(2, 0x5a),
        // pagedata_in (cmd 0x0a, write data)
        9 => {
            wr(2, 128);
            for i in 0..128 {
                wr(3 + i, unsafe { *buf.add(i) });
            }
            wr(3 + 128, calc_edc(buf, 128) as u8);
        }
        // pagedata_out (cmd 0x0b, read data)
        10 => wr(2, 128),
        // ecc_in (cmd 0x0e, write spare)
        13 => {
            let spare = spare_size(port, slot);
            wr(2, spare as u8);
            for i in 0..spare as usize {
                wr(3 + i, unsafe { *buf.add(i) });
            }
            wr(3 + spare as usize, calc_edc(buf, spare) as u8);
            ecc_regdata_fixup(pkt, cmd, spare);
        }
        // ecc_out (cmd 0x0f, read spare)
        14 => {
            let spare = spare_size(port, slot);
            wr(2, spare as u8);
            ecc_regdata_fixup(pkt, cmd, spare);
        }
        _ => {}
    }
}

#[inline(never)]
fn ecc_regdata_fixup(pkt: *mut TransferData, cmd: i32, spare: i32) {
    let idx = unsafe { (*pkt).in_dma.count as usize - 1 };
    let len = (spare + CMD_TABLE[(cmd as usize) * 2 + 1] as i32) as u32;
    unsafe {
        let mut regdata = len << 18;
        regdata |= (*pkt).regdata[idx] & !0x07fc0000u32;
        regdata &= !0x0001ff00u32;
        regdata |= len << 8;
        (*pkt).regdata[idx] = regdata;
    }
}

/// `sio2packet_add`: append one card command to the PS2 packet.
/// Special commands: 0xffffffff resets the count, 0xfffffffe
/// finalizes (out count = in count, zero terminator regdata).
#[inline(never)]
fn sio2packet_add(port: i32, slot: i32, cmd: i32, buf: *const u8) {
    // Local copy: repeated static-table indexing otherwise CSEs
    // one HI16 across several LO16s (srxfixup --irx1 rejects).
    let cmdtab = CMD_TABLE;
    let pkt = packet_mut();
    if cmd as u32 == 0xffff_ffff {
        unsafe { (*pkt).in_dma.count = 0 };
        return;
    }
    let count = unsafe { (*pkt).in_dma.count };
    if count < 0xb {
        if cmd as u32 == 0xffff_fffe {
            unsafe {
                (*pkt).regdata[count as usize] = 0;
                (*pkt).out_dma.count = count;
            }
            return;
        }
        let mut regdata = ((((port & 1) + 2) & 3) as u32) | 0x70;
        regdata |= (cmdtab[(cmd as usize) * 2 + 1] as u32) << 18;
        regdata |= (cmdtab[(cmd as usize) * 2 + 1] as u32) << 8;
        unsafe { (*pkt).regdata[count as usize] = regdata };
        let pos = (((count + (count << 3)) << 4) as usize) as usize;
        unsafe { (*pkt).in_dma.count = count + 1 };
        let base = unsafe { (*pkt).in_dma.addr.add(pos) };
        unsafe {
            *base = 0x81;
            *base.add(1) = cmdtab[(cmd as usize) * 2];
        }
        if (1..=16).contains(&cmd) {
            packet_child(pkt, port, slot, cmd, buf, pos);
        }
    }
}

/// `mcsio2_transfer` (XMCMAN variant): select slot, run, reset.
fn mcsio2_transfer(port: i32, slot: i32, td: *mut TransferData) -> i32 {
    let mut port_ctrl = [-1i32; 8];
    port_ctrl[((port & 1) + 2) as usize] = slot;
    unsafe {
        sio2_mc_transfer_init();
        sio2_mtap_change_slot(port_ctrl.as_mut_ptr());
        let r = sio2_transfer(td as *mut c_void);
        sio2_transfer_reset();
        r
    }
}

const RES_CHANGED_CARD: i32 = -1;
const RES_FAIL_REPLACE: i32 = -8;

/// `mcman_cardchanged` (probe command 0).
fn card_changed(port: i32, slot: i32) -> i32 {
    sio2packet_add(port, slot, -1, core::ptr::null());
    sio2packet_add(port, slot, 0x00, core::ptr::null());
    sio2packet_add(port, slot, -2, core::ptr::null());
    let p = out_dma_buf();
    let mut retries = 0;
    loop {
        mcsio2_transfer(port, slot, packet_mut());
        let stat6c = unsafe { (*packet_mut()).stat6c };
        if (stat6c & 0xf000) == 0x1000 && unsafe { *p.add(3) } != 0x66 {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return RES_CHANGED_CARD;
    }
    RES_SUCCEED
}

/// `mcman_resetauth` (command 0x11); the secrman auth call that
/// follows in `mcman_probePS2Card` is not ported (see McDetectCard2).
#[allow(dead_code)]
fn reset_auth(port: i32, slot: i32) -> i32 {
    sio2packet_add(port, slot, -1, core::ptr::null());
    sio2packet_add(port, slot, 0x11, core::ptr::null());
    sio2packet_add(port, slot, -2, core::ptr::null());
    let mut retries = 0;
    loop {
        mcsio2_transfer(port, slot, packet_mut());
        let stat6c = unsafe { (*packet_mut()).stat6c };
        if (stat6c & 0xf000) == 0x1000 {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return RES_CHANGED_CARD;
    }
    RES_SUCCEED
}

fn stat_ok() -> bool {
    (unsafe { (*packet_mut()).stat6c }) & 0xf000 == 0x1000
}

/// `mcman_probePS2Card2`: terminator-get probe; consults the
/// cached format flag.
fn probe_ps2_card2(port: i32, slot: i32) -> i32 {
    let p = out_dma_buf();
    let mut retries = 0;
    loop {
        sio2packet_add(port, slot, -1, core::ptr::null());
        sio2packet_add(port, slot, 0x09, core::ptr::null());
        sio2packet_add(port, slot, -2, core::ptr::null());
        mcsio2_transfer(port, slot, packet_mut());
        if stat_ok() && unsafe { *p.add(4) } != 0x66 {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return RES_FAIL_DETECT;
    }
    if unsafe { *p.add(3) } == 0x5a {
        let r = McGetFormat(port, slot);
        if r > 0 {
            return RES_SUCCEED;
        } else if r < 0 {
            return RES_NO_FORMAT;
        }
    }
    -13 // sceMcResFailDetect2
}

/// PS1/PDA inter-transfer throttle. Upstream derives the wait
/// from a hard-timer elapsed measurement; here the configured
/// thickness is slept directly (DelayThread microseconds).
#[inline(never)]
fn ps1_throttle() {
    let thick = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(TIMERTHICK)) };
    if thick > 0 {
        let _ = prussia_iop_kernel::thread::delay(thick);
    }
}

#[inline(never)]
fn set_thick(v: u32) {
    unsafe { core::ptr::write_volatile(core::ptr::addr_of_mut!(TIMERTHICK), v) };
}

/// `mcman_probePS1Card2`: PS1 presence probe (cmd 0x81 0x52).
fn probe_ps1_card2(port: i32, slot: i32) -> i32 {
    let pkt = packet_ps1_mut();
    unsafe {
        (*pkt).regdata[0] = (((port & 1) + 2) as u32) | 0x000c_0340;
        (*pkt).in_size = 3;
        (*pkt).out_size = 3;
        (*pkt).regdata[1] = 0;
    }
    let inb = core::hint::black_box(core::ptr::addr_of_mut!(INBUFS_PS1)) as *mut u8;
    let outb = core::hint::black_box(core::ptr::addr_of!(OUTBUFS_PS1)) as *const u8;
    unsafe {
        *inb = 0x81;
        *inb.add(1) = 0x52;
    }
    let mut retries = 0;
    loop {
        ps1_throttle();
        mcsio2_transfer(port, slot, pkt);
        set_thick(0);
        if (unsafe { (*pkt).stat6c } & 0xf000) == 0x1000 && unsafe { *outb.add(2) } == 0x5a {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return -12;
    }
    if unsafe { *outb.add(1) } == 0 {
        let cardform = devinfo(port, slot).cardform;
        if cardform > 0 {
            return RES_SUCCEED;
        } else if cardform < 0 {
            return RES_NO_FORMAT;
        }
    } else if unsafe { *outb.add(1) } != 8 {
        return -14;
    }
    -13 // sceMcResFailDetect2
}

/// `mcman_probePDACard`: PDA probe (cmd 0x81 0x58).
fn probe_pda_card(port: i32, slot: i32) -> i32 {
    let pkt = packet_ps1_mut();
    unsafe {
        (*pkt).regdata[0] = ((port & 3) as u32) | 0x0014_0540;
        (*pkt).in_size = 5;
        (*pkt).out_size = 5;
        (*pkt).regdata[1] = 0;
    }
    let inb = core::hint::black_box(core::ptr::addr_of_mut!(INBUFS_PS1)) as *mut u8;
    unsafe {
        *inb = 0x81;
        *inb.add(1) = 0x58;
    }
    let mut retries = 0;
    loop {
        mcsio2_transfer(port, slot, pkt);
        if (unsafe { (*pkt).stat6c } & 0xf000) == 0x1000 {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return -11;
    }
    RES_SUCCEED
}

/// `McGetCardSpec` (mcsio2): spec probe (command 0x07 + EDC).
fn mc_get_card_spec(
    port: i32,
    slot: i32,
    pagesize: *mut i16,
    blocksize: *mut u16,
    cardsize: *mut i32,
    flags: *mut u8,
) -> i32 {
    sio2packet_add(port, slot, -1, core::ptr::null());
    sio2packet_add(port, slot, 0x07, core::ptr::null());
    sio2packet_add(port, slot, -2, core::ptr::null());
    let p = out_dma_buf();
    let mut retries = 0;
    loop {
        mcsio2_transfer(port, slot, packet_mut());
        if stat_ok() && unsafe { *p.add(12) } == 0x5a {
            let r = calc_edc(unsafe { p.add(3) }, 8);
            if r == unsafe { *p.add(11) as i32 } {
                break;
            }
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return RES_CHANGED_CARD;
    }
    unsafe {
        *pagesize = ((*p.add(4) as i16) << 8) + *p.add(3) as i16;
        *blocksize = ((*p.add(6) as u16) << 8) + *p.add(5) as u16;
        *cardsize = ((*p.add(8) as i32) << 8)
            + *p.add(7) as i32
            + ((*p.add(9) as i32) << 16)
            + ((*p.add(10) as i32) << 24);
        *flags = *p.add(2);
    }
    RES_SUCCEED
}

/// `mcman_readpage` (internal): read one PS2 page + spare.
fn mc_read_page(
    port: i32,
    slot: i32,
    page: i32,
    buf: *mut u8,
    eccbuf: *mut u8,
) -> i32 {
    let pagesize = devinfo(port, slot).pagesize as i32;
    let count = (pagesize + 127) >> 7;
    let p = out_dma_buf();
    let mut retries = 0;
    loop {
        if retries > 0 {
            card_changed(port, slot);
        }
        sio2packet_add(port, slot, -1, core::ptr::null());
        sio2packet_add(port, slot, 0x04, &page as *const i32 as *const u8);
        let mut index = 0;
        while index < count {
            sio2packet_add(port, slot, 0x0b, core::ptr::null());
            index += 1;
        }
        if devinfo(port, slot).cardflags & CF_USE_ECC != 0 {
            sio2packet_add(port, slot, 0x0f, core::ptr::null());
        }
        sio2packet_add(port, slot, 0x0c, core::ptr::null());
        sio2packet_add(port, slot, -2, core::ptr::null());
        mcsio2_transfer(port, slot, packet_mut());
        if !stat_ok()
            || unsafe { *p.add(8) } != 0x5a
            || unsafe { *p.add(0x94 + 0x2cf) } != 0x5a
        {
            retries += 1;
            if retries >= 5 {
                break;
            }
            continue;
        }
        let mut edc_ok = true;
        let mut index = 0;
        while index < count {
            let base = 0x94 + (((index + (index << 3)) << 4) as usize);
            let r = calc_edc(unsafe { p.add(base) }, 128);
            if r != unsafe { *p.add(base + 128) as i32 } {
                edc_ok = false;
                break;
            }
            index += 1;
        }
        if !edc_ok {
            retries += 1;
            if retries >= 5 {
                break;
            }
            continue;
        }
        let mut index = 0;
        while index < count {
            let base = 0x94 + (((index + (index << 3)) << 4) as usize);
            for i in 0..128 {
                unsafe { *buf.add(((index << 7) + i) as usize) = *p.add(base + i as usize) };
            }
            index += 1;
        }
        let ecc_src = 0x94 + (((count + (count << 3)) << 4) as usize);
        let spare = spare_size(port, slot) as usize;
        unsafe {
            core::ptr::copy_nonoverlapping(p.add(ecc_src), eccbuf, spare);
        }
        break;
    }
    if retries < 5 {
        RES_SUCCEED
    } else {
        RES_CHANGED_CARD
    }
}

/// `McWritePage` (mcsio2): write one PS2 page + spare.
fn mc_write_page(
    port: i32,
    slot: i32,
    page: i32,
    pagebuf: *const u8,
    eccbuf: *const u8,
) -> i32 {
    let pagesize = devinfo(port, slot).pagesize as i32;
    let count = (pagesize + 127) >> 7;
    let p = out_dma_buf();
    let mut retries = 0;
    loop {
        if retries > 0 {
            card_changed(port, slot);
        }
        sio2packet_add(port, slot, -1, core::ptr::null());
        sio2packet_add(port, slot, 0x03, &page as *const i32 as *const u8);
        let mut index = 0;
        while index < count {
            sio2packet_add(
                port,
                slot,
                0x0a,
                unsafe { pagebuf.add((index << 7) as usize) },
            );
            index += 1;
        }
        if devinfo(port, slot).cardflags & CF_USE_ECC != 0 {
            sio2packet_add(port, slot, 0x0e, eccbuf);
        }
        sio2packet_add(port, slot, -2, core::ptr::null());
        mcsio2_transfer(port, slot, packet_mut());
        if !stat_ok() || unsafe { *p.add(8) } != 0x5a {
            retries += 1;
            if retries >= 5 {
                break;
            }
            continue;
        }
        let mut index = 0;
        while index < count {
            if unsafe { *p.add(0x94 + 128 + 1 + (((index + (index << 3)) << 4) as usize)) } != 0x5a
            {
                break;
            }
            index += 1;
        }
        if index < count {
            retries += 1;
            if retries >= 5 {
                break;
            }
            continue;
        }
        if devinfo(port, slot).cardflags & CF_USE_ECC != 0 {
            index += 1;
            if unsafe {
                *p.add(5 + (((index + (index << 3)) << 4) as usize) + spare_size(port, slot) as usize)
            } != 0x5a
            {
                retries += 1;
                if retries >= 5 {
                    break;
                }
                continue;
            }
        }
        sio2packet_add(port, slot, -1, core::ptr::null());
        sio2packet_add(port, slot, 0x0c, core::ptr::null());
        sio2packet_add(port, slot, -2, core::ptr::null());
        mcsio2_transfer(port, slot, packet_mut());
        if !stat_ok() || unsafe { *p.add(3) } != 0x5a {
            retries += 1;
            if retries >= 5 {
                break;
            }
            continue;
        }
        return RES_SUCCEED;
    }
    if unsafe { *p.add(3) } == 0x66 {
        return RES_FAIL_REPLACE;
    }
    RES_NO_FORMAT
}

/// `mcman_eraseblock` (internal): erase one PS2 block.
fn mc_erase_block(
    port: i32,
    slot: i32,
    block: i32,
    pagebuf: *mut *mut c_void,
    eccbuf: *mut c_void,
) -> i32 {
    let (blocksize, pagesize) = {
        let d = devinfo(port, slot);
        (d.blocksize as i32, d.pagesize as i32)
    };
    let page = block * blocksize;
    let p = out_dma_buf();
    sio2packet_add(port, slot, -1, core::ptr::null());
    sio2packet_add(port, slot, 0x02, &page as *const i32 as *const u8);
    sio2packet_add(port, slot, 0x0d, core::ptr::null());
    sio2packet_add(port, slot, -2, core::ptr::null());
    let mut retries = 0;
    loop {
        mcsio2_transfer(port, slot, packet_mut());
        if stat_ok() && unsafe { *p.add(8) } == 0x5a && unsafe { *p.add(0x93) } == unsafe { *p.add(8) }
        {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return RES_CHANGED_CARD;
    }
    if !pagebuf.is_null() && !eccbuf.is_null() {
        wmemset(eccbuf as *mut u8, 32, 0);
        let mut pg = 0;
        let mut cur = pagebuf;
        while pg < blocksize {
            let mut ecc_offset = pg * pagesize;
            if ecc_offset < 0 {
                ecc_offset += 0x1f;
            }
            ecc_offset >>= 5;
            let mut p_ecc = unsafe { (eccbuf as *mut u8).add(ecc_offset as usize) };
            let mut size = 0;
            while size < pagesize {
                let head = unsafe { *cur };
                if !head.is_null() {
                    McDataChecksum(unsafe { (head as *const u8).add(size as usize) }, p_ecc);
                }
                size += 128;
                p_ecc = unsafe { p_ecc.add(3) };
            }
            cur = unsafe { cur.add(1) };
            pg += 1;
        }
    }
    sio2packet_add(port, slot, -1, core::ptr::null());
    sio2packet_add(port, slot, 0x01, core::ptr::null());
    sio2packet_add(port, slot, -2, core::ptr::null());
    let mut retries = 0;
    loop {
        mcsio2_transfer(port, slot, packet_mut());
        if stat_ok() && unsafe { *p.add(3) } == 0x5a {
            return RES_SUCCEED;
        }
        retries += 1;
        if retries >= 100 {
            break;
        }
    }
    if unsafe { *p.add(3) } == 0x66 {
        RES_FAIL_REPLACE
    } else {
        RES_NO_FORMAT
    }
}

/// `McWritePS1PDACard` (mcsio2): PS1/PDA page write (cmd 0x81 0x57).
fn mc_write_ps1_pda_card(port: i32, slot: i32, page: i32, buf: *const u8) -> i32 {
    let pkt = packet_ps1_mut();
    let mut page = page;
    unsafe {
        (*pkt).regdata[0] = ((((port & 1) + 2) & 3) as u32) | 0x0228_8a40;
        (*pkt).in_size = 138;
        (*pkt).out_size = 138;
        (*pkt).regdata[1] = 0;
    }
    let bad_blocks = devinfo(port, slot).bad_block_list;
    for i in 0..20 {
        if bad_blocks[i] == page {
            page += 36;
        }
    }
    let inb = core::hint::black_box(core::ptr::addr_of_mut!(INBUFS_PS1)) as *mut u8;
    let outb = core::hint::black_box(core::ptr::addr_of!(OUTBUFS_PS1)) as *const u8;
    unsafe {
        *inb = 0x81;
        *inb.add(1) = 0x57;
        *inb.add(4) = (page >> 8) as u8;
        *inb.add(5) = page as u8;
        core::ptr::copy_nonoverlapping(buf, inb.add(6), 128);
        *inb.add(134) = calc_edc(inb.add(4), 130) as u8;
    }
    let mut retries = 0;
    loop {
        ps1_throttle();
        mcsio2_transfer(port, slot, pkt);
        set_thick(20000);
        if (unsafe { (*pkt).stat6c } & 0xf000) == 0x1000
            && unsafe { *outb.add(2) } == 0x5a
            && unsafe { *outb.add(3) } == 0x5d
            && unsafe { *outb.add(137) } == 0x47
        {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    const RES_NO_ENTRY: i32 = -4;
    const RES_FULL_DEVICE: i32 = -3;
    if retries >= 5 {
        return RES_NO_ENTRY;
    }
    let b1 = unsafe { *outb.add(1) };
    if b1 != 0 && b1 != 8 {
        return RES_FULL_DEVICE;
    }
    RES_SUCCEED
}

/// `McReadPS1PDACard` (mcsio2): PS1/PDA page read (cmd 0x81 0x52).
fn mc_read_ps1_pda_card(port: i32, slot: i32, page: i32, buf: *mut u8) -> i32 {
    let pkt = packet_ps1_mut();
    let mut page = page;
    unsafe {
        (*pkt).regdata[0] = ((((port & 1) + 2) & 3) as u32) | 0x0230_8c40;
        (*pkt).in_size = 140;
        (*pkt).out_size = 140;
        (*pkt).regdata[1] = 0;
    }
    let bad_blocks = devinfo(port, slot).bad_block_list;
    for i in 0..20 {
        if bad_blocks[i] == page {
            page += 36;
        }
    }
    let inb = core::hint::black_box(core::ptr::addr_of_mut!(INBUFS_PS1)) as *mut u8;
    let outb = core::hint::black_box(core::ptr::addr_of!(OUTBUFS_PS1)) as *const u8;
    unsafe {
        *inb = 0x81;
        *inb.add(1) = 0x52;
        *inb.add(4) = (page >> 8) as u8;
        *inb.add(5) = page as u8;
    }
    let mut retries = 0;
    loop {
        ps1_throttle();
        mcsio2_transfer(port, slot, pkt);
        set_thick(10000);
        if (unsafe { (*pkt).stat6c } & 0xf000) == 0x1000
            && unsafe { *outb.add(2) } == 0x5a
            && unsafe { *outb.add(3) } == 0x5d
            && unsafe { *outb.add(4) } == 0x00
            && unsafe { *outb.add(6) } == 0x5c
            && unsafe { *outb.add(7) } == 0x5d
            && unsafe { *outb.add(139) } == 0x47
            && unsafe { *outb.add(138) }
                == calc_edc(unsafe { outb.add(8) }, 130) as u8
        {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    const RES_NO_ENTRY: i32 = -4;
    if retries >= 5 {
        return RES_NO_ENTRY;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(outb.add(10), buf, 128);
    }
    let b1 = unsafe { *outb.add(1) };
    if b1 != 0 && b1 != 8 {
        return RES_DENIED_PERMIT;
    }
    RES_SUCCEED
}

/// `mcman_initPS2com`: set up the PS2 packet template. (The
/// secrman handler registration is deferred with the auth layer.)
fn init_ps2_com() {
    let pkt = packet_mut();
    wmemset(pkt as *mut u8, core::mem::size_of::<TransferData>(), 0);
    unsafe {
        (*pkt).port_ctrl1[2] = 0xff02_0405;
        (*pkt).port_ctrl1[3] = 0xff02_0405;
        (*pkt).port_ctrl2[2] = 0x0005_ffff & !0x0300_0000;
        (*pkt).port_ctrl2[3] = 0x0005_ffff & !0x0300_0000;
        (*pkt).in_dma.addr =
            core::hint::black_box(core::ptr::addr_of_mut!(WDMA_BUFS)) as *mut u8;
        (*pkt).in_dma.size = 0x24;
        (*pkt).out_dma.addr =
            core::hint::black_box(core::ptr::addr_of_mut!(RDMA_BUFS)) as *mut u8;
        (*pkt).out_dma.size = 0x24;
    }
}

/// `mcman_initPS1PDAcom`: set up the PS1/PDA packet template.
fn init_ps1_pda_com() {
    let pkt = packet_ps1_mut();
    wmemset(pkt as *mut u8, core::mem::size_of::<TransferData>(), 0);
    unsafe {
        for i in 0..4 {
            (*pkt).port_ctrl1[i] = 0xffc0_0505;
            (*pkt).port_ctrl2[i] = 0x0002_01f4 & !0x0300_0000;
        }
        (*pkt).in_buf = core::hint::black_box(core::ptr::addr_of_mut!(INBUFS_PS1)) as *mut u8;
        (*pkt).out_buf = core::hint::black_box(core::ptr::addr_of_mut!(OUTBUFS_PS1)) as *mut u8;
    }
}

// Export table (`mcman` v2.3, XMCMAN build), generated from
// ps2sdk's exports.tab: header (magic 0x41c00000, next=0, version
// 2.3, mode=0, name "mcman") then one .word per entry,
// terminated by a zero word.
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_mcman\n",
    "_exp_mcman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0203\n",
    ".short 0\n",
    ".ascii \"mcman\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _start\n",
    ".word McDetectCard\n",
    ".word McOpen\n",
    ".word McClose\n",
    ".word McRead\n",
    ".word McWrite\n",
    ".word McSeek\n",
    ".word McFormat\n",
    ".word McGetDir\n",
    ".word McDelete\n",
    ".word McFlush\n",
    ".word McChDir\n",
    ".word McSetFileInfo\n",
    ".word McEraseBlock2\n",
    ".word McReadPage\n",
    ".word McWritePage\n",
    ".word McDataChecksum\n",
    ".word McDetectCard2\n",
    ".word McGetFormat\n",
    ".word McGetEntSpace\n",
    ".word McReplaceBadBlock\n",
    ".word McCloseAll\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word McReadPS1PDACard\n",
    ".word McWritePS1PDACard\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word McUnformat\n",
    ".word McRetOnly\n",
    ".word McGetFreeClusters\n",
    ".word McGetMcType\n",
    ".word McSetPS1CardFlag\n",
    ".word _dummy\n",
    ".word McGetModuleInfo\n",
    ".word McGetCardSpec\n",
    ".word McGetFATentry\n",
    ".word McCheckBlock\n",
    ".word McSetFATentry\n",
    ".word McReadDirEntry\n",
    ".word Mc1stCacheEntSetWrFlagOff\n",
    ".word McCreateDirentry\n",
    ".word McReadCluster\n",
    ".word McFlushCache\n",
    ".word McSetDirEntryState\n",
    ".word _dummy\n",
    ".word 0\n",
);
