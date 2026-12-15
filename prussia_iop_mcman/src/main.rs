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
//! Not yet ported (next steps): the sio2 card protocol
//! (`mcsio2.c` probes/transfers behind detect),
//! the PS1/PS2 filesystem layers, and the `mc0:`/`mc1:` IOMAN
//! devices (`mcdev.c`). Until the probe layer lands, every port
//! reads as "no card inserted", matching upstream with an empty
//! slot.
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
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("mcman", 2, 11);

/// `sceMcResSucceed`.
const RES_SUCCEED: i32 = 0;
/// `sceMcResDeniedPermit`.
const RES_DENIED_PERMIT: i32 = -5;
/// `sceMcResFailDetect`.
const RES_FAIL_DETECT: i32 = -12;
/// `sceMcTypeNoCard`.
const TYPE_NONE: i32 = 0;

static mut PS1_CARD_FLAG: bool = true;

fn ps1_card_flag() -> bool {
    let p = core::hint::black_box(core::ptr::addr_of!(PS1_CARD_FLAG));
    unsafe { *p }
}

fn set_ps1_card_flag(v: bool) {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(PS1_CARD_FLAG));
    unsafe { *p = v };
}

/// Card probe stub (`mcman_probePS2Card2`/`PS1Card2`/`PDACard`
/// behind `McDetectCard`): no sio2 backend yet, so detection
/// always fails as with an empty slot.
fn detect() -> i32 {
    RES_FAIL_DETECT
}

/// `McDetectCard` (export 5).
#[no_mangle]
pub extern "C" fn McDetectCard(_port: i32, _slot: i32) -> i32 {
    detect()
}

/// `McDetectCard2` (export 21, XMCMAN only).
#[no_mangle]
pub extern "C" fn McDetectCard2(_port: i32, _slot: i32) -> i32 {
    detect()
}

/// `McOpen` (export 6): detect-gated in upstream.
#[no_mangle]
pub extern "C" fn McOpen(_port: i32, _slot: i32, _filename: *const u8, _flags: i32) -> i32 {
    detect()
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
pub extern "C" fn McFormat(_port: i32, _slot: i32) -> i32 {
    detect()
}

/// `McGetDir` (export 12): detect-gated.
#[no_mangle]
pub extern "C" fn McGetDir(
    _port: i32,
    _slot: i32,
    _dirname: *const u8,
    _flags: i32,
    _maxent: i32,
    _info: *mut c_void,
) -> i32 {
    detect()
}

/// `McDelete` (export 13): detect-gated.
#[no_mangle]
pub extern "C" fn McDelete(
    _port: i32,
    _slot: i32,
    _filename: *const u8,
    _flags: i32,
) -> i32 {
    detect()
}

/// `McFlush` (export 14): invalid fd yields DENIED_PERMIT upstream.
#[no_mangle]
pub extern "C" fn McFlush(_fd: i32) -> i32 {
    RES_DENIED_PERMIT
}

/// `McChDir` (export 15): detect-gated.
#[no_mangle]
pub extern "C" fn McChDir(
    _port: i32,
    _slot: i32,
    _newdir: *const u8,
    _currentdir: *mut u8,
) -> i32 {
    detect()
}

/// `McSetFileInfo` (export 16): detect-gated.
#[no_mangle]
pub extern "C" fn McSetFileInfo(
    _port: i32,
    _slot: i32,
    _filename: *const u8,
    _info: *mut c_void,
    _flags: i32,
) -> i32 {
    detect()
}

/// `McEraseBlock2` (export 17, XMCMAN spelling).
#[no_mangle]
pub extern "C" fn McEraseBlock2(
    _port: i32,
    _slot: i32,
    _block: i32,
    _pagebuf: *mut *mut c_void,
    _eccbuf: *mut c_void,
) -> i32 {
    detect()
}

/// `McReadPage` (export 18).
#[no_mangle]
pub extern "C" fn McReadPage(
    _port: i32,
    _slot: i32,
    _page: i32,
    _buf: *mut c_void,
) -> i32 {
    detect()
}

/// `McWritePage` (export 19).
#[no_mangle]
pub extern "C" fn McWritePage(
    _port: i32,
    _slot: i32,
    _page: i32,
    _pagebuf: *mut c_void,
    _eccbuf: *mut c_void,
) -> i32 {
    detect()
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
    let mut a2: i32 = 0;
    let mut a3: i32 = 0;
    let mut t0: i32 = 0;
    for i in 0..0x80i32 {
        let v = XOR_TABLE[unsafe { *buf.add(i as usize) } as usize] as i32;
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

/// `McGetFormat` (export 22): cardform is 0 with no card.
#[no_mangle]
pub extern "C" fn McGetFormat(_port: i32, _slot: i32) -> i32 {
    0
}

/// `McGetEntSpace` (export 23): detect-gated.
#[no_mangle]
pub extern "C" fn McGetEntSpace(
    _port: i32,
    _slot: i32,
    _dirname: *const u8,
) -> i32 {
    detect()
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

/// `McReadPS1PDACard` (export 29): detect-gated.
#[no_mangle]
pub extern "C" fn McReadPS1PDACard(
    _port: i32,
    _slot: i32,
    _page: i32,
    _buf: *mut c_void,
) -> i32 {
    detect()
}

/// `McWritePS1PDACard` (export 30): detect-gated.
#[no_mangle]
pub extern "C" fn McWritePS1PDACard(
    _port: i32,
    _slot: i32,
    _page: i32,
    _buf: *mut c_void,
) -> i32 {
    detect()
}

/// `McUnformat` (export 36): detect-gated.
#[no_mangle]
pub extern "C" fn McUnformat(_port: i32, _slot: i32) -> i32 {
    detect()
}

/// `McRetOnly` (export 37): always succeeds upstream.
#[no_mangle]
pub extern "C" fn McRetOnly(_fd: i32) -> i32 {
    RES_SUCCEED
}

/// `McGetFreeClusters` (export 38): 0 with no card upstream.
#[no_mangle]
pub extern "C" fn McGetFreeClusters(_port: i32, _slot: i32) -> i32 {
    0
}

/// `McGetMcType` (export 39): cardtype is NoCard (0).
#[no_mangle]
pub extern "C" fn McGetMcType(_port: i32, _slot: i32) -> i32 {
    TYPE_NONE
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

/// `McGetCardSpec` (export 43): sio2 probe behind it; no card.
#[no_mangle]
pub extern "C" fn McGetCardSpec(
    _port: i32,
    _slot: i32,
    _pagesize: *mut i16,
    _blocksize: *mut u16,
    _cardsize: *mut i32,
    _flags: *mut u8,
) -> i32 {
    detect()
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
    // Upstream also initialises the PS2/PS1 sio2 layers, the cache
    // and the mc0:/mc1: devices here; those land with the probe
    // and filesystem steps (see module docs).
    MODULE_RESIDENT_END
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
