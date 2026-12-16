//! `mcman` IOP module (ps2sdk XMCMAN port): registers the
//! `mcman` v2.3 export table (54 entries, exactly as
//! `exports.tab`) that mcserv links against.
//!
//! Layers, bottom up:
//! - mcsio2: sio2 packet builder + card protocol transfers +
//!   PS2/PS1/PDA probes and raw page primitives.
//! - Cluster cache (main.c): MRU cluster cache with
//!   whole-block programming through the backup blocks,
//!   fatcache shortcuts, FAT-chain walks.
//! - Filesystem (ps2mc_fio.c / ps1mc_fio.c): superblock
//!   handling (`mcman_setdevinfos`), format, open/read/write/
//!   seek, directory listing, chdir, delete, setinfo, unformat.
//! - Dispatch (main.c): every `Mc*` export gates on detection
//!   and routes by card type (PS2 vs PS1/PDA).
//!
//! `McDetectCard2` runs the authenticated probes
//! (`mcman_probePS2Card`/`mcman_probePS1Card`): secrman auth
//! via the registered command/dev-id handlers, then the
//! superblock/PS1-directory read that populates the cached
//! per-slot format state the `McDetectCard` fast probes check.
//!
//! PS1 inter-transfer throttling deviates from upstream: the
//! hard-timer measurement is replaced by a fixed `DelayThread`
//! of the configured thickness (see `ps1_throttle`).
//!
//! The `mc0:`/`mc1:` devices are registered as the `mc` IOMAN
//! driver (`mcdev.c` port), with the modload kelf-path callback.
//!
//! The `dongleman` cargo feature builds the upstream
//! `BUILDING_DONGLEMAN` flavor (module name `dongleman`,
//! `mcman_getcnum` always `0xF` for secrman dongle auth);
//! it is the only delta in the shared upstream sources
//! (see `tasks/mc-extras-audit-v312.md`).
//!
//! The `vmcman` cargo feature builds the upstream
//! `BUILDING_VMCMAN` flavor (module name `vmcman`, no export
//! table registration): page primitives route to the iomanX
//! file backing (`mciomanx_backing.c` port below), the `vmc`
//! device registers as iomanX FSEXT (mount/umount bind the
//! backing image, rename via `McSetFileInfo`), secrman/SIO2
//! init and card auth are skipped, detection is PS2-only via
//! the backing superblock. One documented deviation: upstream
//! never sets `cardinfo.mounted`, so its backing validate
//! always fails after mount (ps2sdk vmcman cannot mount);
//! here a successful mount sets it (OPL-fork behaviour).
//! The `xfromman` cargo feature builds the upstream
//! `BUILDING_XFROMMAN` flavor (module name `xfromman`, xfromman
//! v2.3 export table with the non-XMCMAN entry layout): page
//! ops route to the DEV9 flash via the extflash (`fls`) driver
//! port, the device registers as plain ioman `xfrom`, card
//! detection is PS2-only through the flash superblock read.
//! Runtime needs real X-Flash hardware (absent on slim
//! SCPH-70012); load-level equivalence is the evidence here.
//!
//! //! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o mcman.irx
//! target/iop/release/prussia_iop_mcman`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, RegisterLibraryEntries, ReleaseLibraryEntries,
};
use prussia_iop_rt::imports::{
    sio2_mc_transfer_init, sio2_mtap_change_slot, sio2_transfer, sio2_transfer_reset,
    SecrAuthCard, SecrSetMcCommandHandler, SecrSetMcDevIdHandler, IrxExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END, MODULE_RESIDENT_END};

#[cfg(feature = "xfromman")]
irx_id!("xfromman", 2, 11);
#[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
irx_id!("vmcman", 2, 11);
#[cfg(all(feature = "dongleman", not(feature = "vmcman"), not(feature = "xfromman")))]
irx_id!("dongleman", 2, 11);
#[cfg(all(not(feature = "dongleman"), not(feature = "vmcman"), not(feature = "xfromman")))]
irx_id!("mcman", 2, 11);

/// `dev9_flash_info` (mcsio2.c XFROMMAN): cached flash geometry
/// from the extflash driver.
#[cfg(feature = "xfromman")]
static mut FLASH_INFO: prussia_iop_rt::imports::FlashInfo =
    prussia_iop_rt::imports::FlashInfo {
        id: 0,
        mbits: 0,
        page_bytes: 0,
        block_pages: 0,
        blocks: 0,
    };

/// Slot-count bound for port/slot validation (`MCMAN_MAXSLOT`):
/// 4 on XMCMAN/dongleman, 10 on VMCMAN.
const SLOT_LIMIT: i32 = if cfg!(feature = "vmcman") { 10 } else { 4 };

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

#[inline(never)]
fn ps1_card_flag() -> bool {
    let p = core::hint::black_box(core::ptr::addr_of!(PS1_CARD_FLAG));
    unsafe { *p }
}

#[inline(never)]
fn set_ps1_card_flag(v: bool) {
    let p = core::hint::black_box(core::ptr::addr_of_mut!(PS1_CARD_FLAG));
    unsafe { *p = v };
}

/// Nonzero divisor guard: upstream C divides unchecked (MIPS
/// div-by-zero yields 0); substituting 1 for 0 keeps the
/// hardware behaviour and lets LLVM prove the divisor nonzero
/// (no panic branch, whose call arg materialisation srxfixup
/// --irx1 rejects). Divisors here are sizes/counts, never
/// legitimately negative at the guarded sites.
#[inline(always)]
fn nz32(v: i32) -> i32 {
    if v == 0 { 1 } else { v }
}

/// Unsigned variant of `nz32`.
#[inline(always)]
fn nz_u32(v: u32) -> u32 {
    if v == 0 { 1 } else { v }
}

#[inline(never)]
fn badblock_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(BADBLOCK))
}

#[inline(never)]
fn badblock_port_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(BADBLOCK_PORT))
}

#[inline(never)]
fn badblock_slot_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(BADBLOCK_SLOT))
}

#[inline(never)]
fn replacement_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(REPLACEMENT_CLUSTER)) as *mut i32
}

#[inline(never)]
fn wr_port_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(WR_PORT))
}

#[inline(never)]
fn wr_slot_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(WR_SLOT))
}

#[inline(never)]
fn wr_block_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(WR_BLOCK))
}

#[inline(never)]
fn wr_flag3_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(WR_FLAG3))
}

#[inline(never)]
fn curdir_cluster_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(CURDIR_CLUSTER))
}

#[inline(never)]
fn curdir_maxent_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(CURDIR_MAXENT))
}

#[inline(never)]
fn curdir_length_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(CURDIR_LENGTH))
}

#[inline(never)]
fn curdir_name_ptr() -> *mut *const u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(CURDIR_NAME))
}

#[inline(never)]
fn ps1_cur_cluster_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(PS1_CUR_CLUSTER))
}

/// Card detection (`mcman_detectcard`, XMCMAN): probe PS2, then
/// PS1/PDA, recording the outcome in the devinfo slot. Bounds
/// are checked here (upstream indexes devinfos unchecked).
fn detectcard(port: i32, slot: i32) -> i32 {
    if !(0..4).contains(&port) || !(0..SLOT_LIMIT).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    // VMCMAN/XFROMMAN upstream: PS2-only probe (no PS1/PDA/auth paths).
    #[cfg(any(feature = "vmcman", feature = "xfromman"))]
    {
        let r = probe_ps2_card2(port, slot);
        if r >= -9 {
            devinfo(port, slot).cardtype = TYPE_PS2;
            return r;
        }
        let d = devinfo(port, slot);
        d.cardtype = TYPE_NONE;
        d.cardform = 0;
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
        return r;
    }
    #[allow(unreachable_code)]
    {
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
    inv_handles(port, slot);
    let _ = clear_cache(port, slot);
    r
    }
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

/// `McEraseBlock` (export 17, non-XMCMAN spelling used by the
/// mcman1300 and xfromman tables): same implementation as
/// `McEraseBlock2`.
#[cfg(any(feature = "mcman1300", feature = "xfromman"))]
#[no_mangle]
pub extern "C" fn McEraseBlock(
    port: i32,
    slot: i32,
    block: i32,
    pagebuf: *mut *mut c_void,
    eccbuf: *mut c_void,
) -> i32 {
    McEraseBlock2(port, slot, block, pagebuf, eccbuf)
}

/// `McReadPage` (export 18): real page read (mcsio2). The ECC
/// correction wrapper in main.c (`mcman_correctdata`) is part of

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
    if !(0..4).contains(&port) || !(0..SLOT_LIMIT).contains(&slot) {
        return 0;
    }
    devinfo(port, slot).cardform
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


/// `McRetOnly` (export 37): always succeeds upstream.
#[no_mangle]
pub extern "C" fn McRetOnly(_fd: i32) -> i32 {
    RES_SUCCEED
}

/// `McGetFreeClusters` (export 38): upstream scans the FAT when
/// cardform > 0 (filesystem layer, not yet ported); 0 otherwise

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
    if !(0..4).contains(&port) || !(0..SLOT_LIMIT).contains(&slot) {
        return RES_FAIL_DETECT;
    }
    mc_get_card_spec(port, slot, pagesize, blocksize, cardsize, flags)
}










/// Empty export slot (`_dummy` in exports.tab).
#[no_mangle]
pub extern "C" fn _dummy() {}

extern "C" {
    /// `mcman` v2.3 export table (asm below).
    static _exp_mcman: IrxExportTable;
}

#[inline(never)]
fn exp_mcman_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_mcman))
}

#[no_mangle]
pub extern "C" fn iop_main(argc: i32, _argv: *mut u8) -> i32 {
    if argc < 0 {
        // Unload request (ps2sdk convention). Upstream VMCMAN
        // has `export_tbl = NULL`, so the release is skipped and
        // `release_res` stays 0.
        let mut state = 0i32;
        #[cfg(not(feature = "vmcman"))]
        let release_res = {
            unsafe { CpuSuspendIntr(&mut state) };
            let r = unsafe { ReleaseLibraryEntries(exp_mcman_ptr()) };
            unsafe { CpuResumeIntr(state) };
            r
        };
        #[cfg(feature = "vmcman")]
        let release_res = 0i32;
        if release_res == 0 || release_res == -213 {
            deinit_dev();
            let _ = McCloseAll();
            deinit_ps2_com();
            deinit_ps1_pda_com();
            return MODULE_NO_RESIDENT_END;
        }
        return MODULE_REMOVABLE_END;
    }
    // Upstream VMCMAN registers no export table (`export_tbl`
    // is NULL); the table remains in the IRX but unregistered.
    #[cfg(not(feature = "vmcman"))]
    if unsafe { RegisterLibraryEntries(exp_mcman_ptr()) } != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    init_ps2_com();
    init_ps1_pda_com();
    init_cache();
    // Registers the "mc" device (mc0:/mc1:) + modload callback.
    // (Upstream also allocates the PS1-throttling hard timer;
    // replaced by fixed DelayThread waits in ps1_throttle.)
    let _ = init_dev();
    MODULE_RESIDENT_END
}

// ============================================================
// VMCMAN backing layer (port of mciomanx_backing.c): page ops
// over an iomanX backing file ("virtual memory card" image).
// Compiled only for the `vmcman` flavor; the page primitives
// below route here under that feature.
// ============================================================

/// `vmc_cardinfo_t` (mciomanx_backing.c).
#[cfg(feature = "vmcman")]
#[derive(Clone, Copy)]
struct VmcCardInfo {
    mounted: i32,
    has_ecc: i32,
    fd: i32,
    pagesize: i16,
    blocksize: u16,
    cardsize: i32,
    flags: u8,
}

#[cfg(feature = "vmcman")]
impl VmcCardInfo {
    const fn zeroed() -> Self {
        Self {
            mounted: 0,
            has_ecc: 0,
            fd: 0,
            pagesize: 0,
            blocksize: 0,
            cardsize: 0,
            flags: 0,
        }
    }
}

/// `mcman_vmc_cardinfo[MCMAN_MAXSLOT]` (VMCMAN max slots = 10).
#[cfg(feature = "vmcman")]
static mut VMC_CARDINFO: [VmcCardInfo; 10] = [VmcCardInfo::zeroed(); 10];

/// `ENXIO` (errno.h).
#[cfg(feature = "vmcman")]
const BACKING_ENXIO: i32 = 6;
/// `EOVERFLOW` (errno.h).
#[cfg(feature = "vmcman")]
const BACKING_EOVERFLOW: i32 = 139;
/// (`SUPERBLOCK_MAGIC` itself is defined with the filesystem
/// layer below, shared with `set_dev_infos`.)

#[cfg(feature = "vmcman")]
#[inline(never)]
fn vmc_cardinfo(slot: i32) -> *mut VmcCardInfo {
    let base = core::hint::black_box(core::ptr::addr_of_mut!(VMC_CARDINFO)) as *mut VmcCardInfo;
    unsafe { base.add(slot as usize) }
}

/// `mcman_iomanx_backing_clear_slot`.
#[cfg(feature = "vmcman")]
fn backing_clear_slot(slot: i32) {
    let cardinfo = vmc_cardinfo(slot);
    unsafe {
        if (*cardinfo).fd >= 0 {
            prussia_iop_rt::imports::iomanX_close((*cardinfo).fd);
        }
        *cardinfo = VmcCardInfo::zeroed();
        (*cardinfo).fd = -1;
    }
    // Just to clear any cached information (port hardcoded to 0
    // upstream, kept faithful).
    let _ = probe_ps2_card_auth(0, slot);
}

/// `mcman_iomanx_backing_validate`. Deviation: upstream checks
/// `slot > MCMAN_MAXSLOT` (admitting slot == 10 out of bounds);
/// bounded here to `< 10`.
#[cfg(feature = "vmcman")]
fn backing_validate(slot: i32, check_mounted: bool) -> i32 {
    if slot < 0 || slot >= SLOT_LIMIT {
        return -BACKING_EOVERFLOW;
    }
    if check_mounted && unsafe { (*vmc_cardinfo(slot)).mounted } == 0 {
        return -BACKING_ENXIO;
    }
    0
}

/// `mcman_iomanx_backing_mount`: open the backing image, verify
/// its superblock/geometry, probe the card. Deviation: sets
/// `mounted = 1` on success (upstream never sets it, so its
/// validate always fails — ps2sdk vmcman cannot mount as
/// shipped; OPL's fork sets it the same way).
#[cfg(feature = "vmcman")]
fn backing_mount(port: i32, slot: i32, filename: *const u8) -> i32 {
    use prussia_iop_kernel::ioman::{EIO as KEIO, EINVAL as KEINVAL, FIO_O_RDWR};
    let mut r = backing_validate(slot, false);
    if r < 0 {
        backing_clear_slot(slot);
        return r;
    }
    r = -KEINVAL;
    let cardinfo = vmc_cardinfo(slot);
    let fd = unsafe { prussia_iop_rt::imports::iomanX_open(filename, FIO_O_RDWR, 0) };
    if fd < 0 {
        r = fd;
        backing_clear_slot(slot);
        return r;
    }
    unsafe { (*cardinfo).fd = fd };
    let cardsize = unsafe { prussia_iop_rt::imports::iomanX_lseek(fd, 0, 2) }; // SEEK_END
    unsafe {
        (*cardinfo).cardsize = cardsize;
        prussia_iop_rt::imports::iomanX_lseek(fd, 0, 0); // SEEK_SET
    }
    // Check superblock for correct parameters.
    {
        static mut SUPERBLOCK: DevInfo = DevInfo::zeroed();
        let sb = unsafe { &mut *core::ptr::addr_of_mut!(SUPERBLOCK) };
        let read_result = unsafe {
            prussia_iop_rt::imports::iomanX_read(
                fd,
                sb as *mut DevInfo as *mut c_void,
                core::mem::size_of::<DevInfo>() as i32,
            )
        };
        if read_result != core::mem::size_of::<DevInfo>() as i32 {
            if read_result >= 0 {
                r = -KEINVAL;
            } else {
                r = read_result;
            }
            backing_clear_slot(slot);
            return r;
        }
        if &sb.magic != SUPERBLOCK_MAGIC {
            backing_clear_slot(slot);
            return r;
        }
        if sb.cardtype != TYPE_PS2 {
            backing_clear_slot(slot);
            return r;
        }
        let total_pages = sb.pages_per_cluster as i32 * sb.blocksize as i32;
        if cardsize == (sb.pagesize as i32 + 0x10) * total_pages {
            unsafe { (*cardinfo).has_ecc = 1 };
        } else if cardsize == sb.pagesize as i32 * total_pages {
            unsafe { (*cardinfo).has_ecc = 0 };
        } else {
            backing_clear_slot(slot);
            return r;
        }
        if sb.pagesize != 512 && sb.pagesize != 528 {
            backing_clear_slot(slot);
            return r;
        }
        unsafe {
            (*cardinfo).pagesize = sb.pagesize;
            (*cardinfo).blocksize = sb.blocksize;
            (*cardinfo).flags = sb.cardflags;
        }
    }
    let _ = probe_ps2_card_auth(port, slot);
    let format = devinfo(port, slot).cardform;
    if format > 0 {
        unsafe { (*cardinfo).mounted = 1 };
        return 0;
    }
    if format < 0 {
        r = -KEIO;
    }
    backing_clear_slot(slot);
    r
}

/// `mcman_iomanx_backing_umount`.
#[cfg(feature = "vmcman")]
fn backing_umount(port: i32, slot: i32) -> i32 {
    let _ = port;
    let r = backing_validate(slot, true);
    if r < 0 {
        return r;
    }
    backing_clear_slot(slot);
    r
}

/// `mcman_iomanx_backing_getcardspec`: 0 on success, 1 on
/// validation failure (upstream return convention).
#[cfg(feature = "vmcman")]
fn backing_getcardspec(
    port: i32,
    slot: i32,
    pagesize: *mut i16,
    blocksize: *mut u16,
    cardsize: *mut i32,
    flags: *mut u8,
) -> i32 {
    let _ = port;
    if backing_validate(slot, true) < 0 {
        return 1;
    }
    let cardinfo = vmc_cardinfo(slot);
    unsafe {
        if !pagesize.is_null() {
            *pagesize = (*cardinfo).pagesize;
        }
        if !blocksize.is_null() {
            *blocksize = (*cardinfo).blocksize;
        }
        if !cardsize.is_null() {
            *cardsize = (*cardinfo).cardsize;
        }
        if !flags.is_null() {
            *flags = (*cardinfo).flags;
        }
    }
    0
}

/// `mcman_iomanx_backing_erase`: overwrite one effective page
/// with the card's erased pattern. 0 ok / 1 fail (upstream).
#[cfg(feature = "vmcman")]
fn backing_erase(port: i32, slot: i32, page: i32) -> i32 {
    let _ = port;
    if backing_validate(slot, true) < 0 {
        return 1;
    }
    let cardinfo = vmc_cardinfo(slot);
    unsafe {
        let fill: u8 = if (*cardinfo).flags & CF_ERASE_ZEROES != 0 {
            0x00
        } else {
            0xFF
        };
        let mut buf = [fill; 528];
        let effective_page_size = (*cardinfo).pagesize as i32
            + if (*cardinfo).has_ecc != 0 { 0x10 } else { 0 };
        prussia_iop_rt::imports::iomanX_lseek(
            (*cardinfo).fd,
            page * effective_page_size,
            0, // SEEK_SET
        );
        prussia_iop_rt::imports::iomanX_write(
            (*cardinfo).fd,
            buf.as_mut_ptr() as *mut c_void,
            effective_page_size,
        );
        let _ = &mut buf;
    }
    0
}

/// `mcman_iomanx_backing_write`: write page (512 B) + spare
/// ECC (16 B when the image carries ECC); NULL buffers skip
/// their segment by seeking. 0 ok / 1 fail (upstream).
#[cfg(feature = "vmcman")]
fn backing_write(
    port: i32,
    slot: i32,
    page: i32,
    pagebuf: *const u8,
    eccbuf: *const u8,
) -> i32 {
    let _ = port;
    if backing_validate(slot, true) < 0 {
        return 1;
    }
    let cardinfo = vmc_cardinfo(slot);
    unsafe {
        let effective_page_size = (*cardinfo).pagesize as i32
            + if (*cardinfo).has_ecc != 0 { 0x10 } else { 0 };
        prussia_iop_rt::imports::iomanX_lseek(
            (*cardinfo).fd,
            page * effective_page_size,
            0, // SEEK_SET
        );
        if !pagebuf.is_null() {
            prussia_iop_rt::imports::iomanX_write(
                (*cardinfo).fd,
                pagebuf as *const c_void,
                512,
            );
        } else {
            prussia_iop_rt::imports::iomanX_lseek((*cardinfo).fd, 512, 1); // SEEK_CUR
        }
        if (*cardinfo).has_ecc != 0 {
            if !eccbuf.is_null() {
                prussia_iop_rt::imports::iomanX_write(
                    (*cardinfo).fd,
                    eccbuf as *const c_void,
                    16,
                );
            } else {
                prussia_iop_rt::imports::iomanX_lseek((*cardinfo).fd, 16, 1);
            }
        }
    }
    0
}

/// `mcman_iomanx_backing_read`: read page (512 B) + spare ECC
/// (16 B from the image, or generated via `McDataChecksum`
/// when the image carries no ECC). 0 ok / 1 fail (upstream).
#[cfg(feature = "vmcman")]
fn backing_read(
    port: i32,
    slot: i32,
    page: i32,
    pagebuf: *mut u8,
    eccbuf: *mut u8,
) -> i32 {
    let _ = port;
    if backing_validate(slot, true) < 0 {
        return 1;
    }
    let cardinfo = vmc_cardinfo(slot);
    unsafe {
        let pagesize = (*cardinfo).pagesize as i32;
        let effective_page_size =
            pagesize + if (*cardinfo).has_ecc != 0 { 0x10 } else { 0 };
        prussia_iop_rt::imports::iomanX_lseek(
            (*cardinfo).fd,
            page * effective_page_size,
            0, // SEEK_SET
        );
        if !pagebuf.is_null() {
            prussia_iop_rt::imports::iomanX_read(
                (*cardinfo).fd,
                pagebuf as *mut c_void,
                512,
            );
        } else {
            prussia_iop_rt::imports::iomanX_lseek((*cardinfo).fd, 512, 1); // SEEK_CUR
        }
        if (*cardinfo).has_ecc != 0 {
            if !eccbuf.is_null() {
                prussia_iop_rt::imports::iomanX_read(
                    (*cardinfo).fd,
                    eccbuf as *mut c_void,
                    16,
                );
            } else {
                prussia_iop_rt::imports::iomanX_lseek((*cardinfo).fd, 16, 1);
            }
        } else if !pagebuf.is_null() && !eccbuf.is_null() {
            // Make our own ECC (upstream generation loop).
            let fill: u8 = if (*cardinfo).flags & CF_ERASE_ZEROES != 0 {
                0x00
            } else {
                0xFF
            };
            let mut p_ecc = eccbuf;
            let mut p_page = pagebuf;
            for i in 0..16 {
                *p_ecc.add(i) = fill;
            }
            let mut i = 0i32;
            loop {
                let ecc_count = if pagesize < 0 {
                    (pagesize + 0x7f) >> 7
                } else {
                    pagesize >> 7
                };
                if i >= ecc_count {
                    break;
                }
                McDataChecksum(p_page, p_ecc);
                p_ecc = p_ecc.add(3);
                p_page = p_page.add(128);
                i += 1;
            }
        }
    }
    0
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
    // XFROMMAN upstream: no SIO2 command; always reports
    // unchanged (`sceMcResSucceed` fallthrough).
    #[cfg(feature = "xfromman")]
    {
        let _ = (port, slot);
        return RES_SUCCEED;
    }
    // VMCMAN upstream: no SIO2 command; always reports changed.
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    {
        let _ = (port, slot);
        return RES_CHANGED_CARD;
    }
    #[allow(unreachable_code)]
    {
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
/// cached format flag. VMCMAN upstream branch: consult the
/// cached format, probe if unknown, re-check.
fn probe_ps2_card2(port: i32, slot: i32) -> i32 {
    #[cfg(any(feature = "vmcman", feature = "xfromman"))]
    {
        if McGetFormat(port, slot) == 0 {
            let _ = probe_ps2_card_auth(port, slot);
        }
        let format = McGetFormat(port, slot);
        if format > 0 {
            return RES_SUCCEED;
        }
        if format < 0 {
            return RES_NO_FORMAT;
        }
        return RES_FAIL_DETECT2;
    }
    #[allow(unreachable_code)]
    {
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
/// VMCMAN: served from the backing card info.
fn mc_get_card_spec(
    port: i32,
    slot: i32,
    pagesize: *mut i16,
    blocksize: *mut u16,
    cardsize: *mut i32,
    flags: *mut u8,
) -> i32 {
    // XFROMMAN upstream: geometry from the flash driver
    // (512-byte pages hardcoded, flags 0x22|CF_BAD_BLOCK,
    // CF_USE_ECC when the device page is larger).
    #[cfg(feature = "xfromman")]
    {
        let info = core::ptr::addr_of_mut!(FLASH_INFO);
        unsafe { prussia_iop_rt::imports::flash_get_info(info) };
        let (page_bytes, block_pages, blocks) =
            unsafe { ((*info).page_bytes, (*info).block_pages, (*info).blocks) };
        unsafe {
            if !pagesize.is_null() {
                *pagesize = 512;
            }
            if !blocksize.is_null() {
                *blocksize = block_pages as u16;
            }
            if !cardsize.is_null() {
                *cardsize = (blocks * block_pages) as i32;
            }
            if !flags.is_null() {
                let mut fl = 0x22u8 | CF_BAD_BLOCK;
                if page_bytes != 512 {
                    fl |= CF_USE_ECC;
                }
                *flags = fl;
            }
        }
        return RES_SUCCEED;
    }
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    {
        return if backing_getcardspec(port, slot, pagesize, blocksize, cardsize, flags) != 0 {
            RES_FAIL_DETECT2
        } else {
            RES_SUCCEED
        };
    }
    #[allow(unreachable_code)]
    {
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
}

/// `mcman_readpage` (internal): read one PS2 page + spare.
/// VMCMAN: single backing read (upstream `McReadPS2Card`
/// VMCMAN branch).
fn mc_read_page(
    port: i32,
    slot: i32,
    page: i32,
    buf: *mut u8,
    eccbuf: *mut u8,
) -> i32 {
    // XFROMMAN upstream: one flash page read into a 528-byte
    // stack buffer, split into data (512) + spare (16).
    #[cfg(feature = "xfromman")]
    {
        let mut page_buf = [0u8; 528];
        let r = unsafe {
            prussia_iop_rt::imports::flash_page_read(
                core::ptr::addr_of!(FLASH_INFO),
                page as u32,
                1,
                page_buf.as_mut_ptr() as *mut c_void,
            )
        };
        if r == 0 {
            unsafe {
                if !buf.is_null() {
                    core::ptr::copy_nonoverlapping(page_buf.as_ptr(), buf, 512);
                }
                if !eccbuf.is_null() {
                    core::ptr::copy_nonoverlapping(page_buf.as_ptr().add(512), eccbuf, 16);
                }
            }
            return RES_SUCCEED;
        }
        return RES_CHANGED_CARD;
    }
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    {
        return if backing_read(port, slot, page, buf, eccbuf) == 0 {
            RES_SUCCEED
        } else {
            RES_CHANGED_CARD
        };
    }
    #[allow(unreachable_code)]
    {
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
}

/// `McWritePage` (mcsio2): write one PS2 page + spare.
/// VMCMAN: backing writes with the upstream 5-retry loop,
/// `FailReplace` after exhaustion (upstream else-branch).
fn mc_write_page(
    port: i32,
    slot: i32,
    page: i32,
    pagebuf: *const u8,
    eccbuf: *const u8,
) -> i32 {
    // XFROMMAN upstream: compose the 528-byte page buffer
    // (data + spare), write it with the 5-retry loop.
    #[cfg(feature = "xfromman")]
    {
        let mut page_buf = [0u8; 528];
        unsafe {
            if !pagebuf.is_null() {
                core::ptr::copy_nonoverlapping(pagebuf, page_buf.as_mut_ptr(), 512);
            }
            if !eccbuf.is_null() {
                core::ptr::copy_nonoverlapping(eccbuf, page_buf.as_mut_ptr().add(512), 16);
            }
        }
        let mut retries = 0;
        loop {
            let r = unsafe {
                prussia_iop_rt::imports::flash_page_write(
                    core::ptr::addr_of!(FLASH_INFO),
                    page as u32,
                    page_buf.as_ptr() as *const c_void,
                )
            };
            if r == 0 {
                return RES_SUCCEED;
            }
            retries += 1;
            if retries >= 5 {
                break;
            }
        }
        return RES_FAIL_REPLACE;
    }
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    {
        let mut retries = 0;
        loop {
            if backing_write(port, slot, page, pagebuf, eccbuf) == 0 {
                return RES_SUCCEED;
            }
            retries += 1;
            if retries >= 5 {
                break;
            }
        }
        return RES_FAIL_REPLACE;
    }
    #[allow(unreachable_code)]
    {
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
    // VMCMAN: backing erase replaces the SIO2 erase command
    // (upstream branch inside the same 5-retry loop).
    #[cfg(any(feature = "vmcman", feature = "xfromman"))]
    {
        let mut retries = 0;
        loop {
            #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
            {
                if backing_erase(port, slot, page) == 0 {
                    break;
                }
            }
            #[cfg(feature = "xfromman")]
            {
                let r = unsafe {
                    prussia_iop_rt::imports::flash_page_erase(
                        core::ptr::addr_of!(FLASH_INFO),
                        page as u32,
                    )
                };
                if r == 0 {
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
    }
    #[cfg(not(feature = "vmcman"))]
    {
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
    // VMCMAN/XFROMMAN: upstream returns success here (no 0x01
    // program command; the backing/flash erase already ran).
    #[cfg(any(feature = "vmcman", feature = "xfromman"))]
    {
        return RES_SUCCEED;
    }
    #[allow(unreachable_code)]
    {
    let p = out_dma_buf();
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

/// `mcman_initPS2com`: set up the PS2 packet template and
/// register the secrman command/dev-id handlers. Empty on
/// VMCMAN; XFROMMAN instead detects/queries the DEV9 flash
/// (upstream guards).
fn init_ps2_com() {
    #[cfg(feature = "xfromman")]
    {
        unsafe {
            prussia_iop_rt::imports::flash_detect();
            prussia_iop_rt::imports::flash_get_info(
                core::ptr::addr_of_mut!(FLASH_INFO),
            );
        }
        return;
    }
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    {
        return;
    }
    #[allow(unreachable_code)]
    {
    unsafe {
        SecrSetMcCommandHandler(Some(secrman_mc_command));
        SecrSetMcDevIdHandler(Some(secrman_dev_id));
    }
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
}

/// `mcman_initPS1PDAcom`: set up the PS1/PDA packet template.
/// Empty on VMCMAN (upstream guard).
fn init_ps1_pda_com() {
    #[cfg(feature = "vmcman")]
    {
        return;
    }
    #[allow(unreachable_code)]
    {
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
}

// ============================================================
// Filesystem layer (ports of main.c cache/FS glue, ps2mc_fio.c
// and ps1mc_fio.c): cluster cache over the mcsio2 page
// primitives, FAT/directory handling, fd dispatch. Behaviour
// follows upstream including its quirks (documented inline).
// ============================================================

/// `sceMcResFullDevice`.
const RES_FULL_DEVICE: i32 = -3;
/// `sceMcResNoEntry`.
const RES_NO_ENTRY: i32 = -4;
/// `sceMcResNotEmpty`.
const RES_NOT_EMPTY: i32 = -6;
/// `sceMcResUpLimitHandle`.
const RES_UP_LIMIT_HANDLE: i32 = -7;
/// `sceMcResFailResetAuth`.
const RES_FAIL_RESET_AUTH: i32 = -11;
/// `sceMcResFailDetect2`.
const RES_FAIL_DETECT2: i32 = -13;
/// `sceMcResFailAuth`.
const RES_FAIL_AUTH: i32 = -90;
/// Card flags: bad-block reporting (`CF_BAD_BLOCK`).
const CF_BAD_BLOCK: u8 = 0x08;
/// Card flags: erased state is all-zeroes (`CF_ERASE_ZEROES`).
const CF_ERASE_ZEROES: u8 = 0x10;

/// Cluster size used by mcman (`MCMAN_CLUSTERSIZE`).
const MC_CLUSTER_SIZE: i32 = 1024;
/// FAT entries per FAT cluster (`MCMAN_CLUSTERFATENTRIES`).
const MC_FAT_ENTRIES: i32 = 256;
/// Cluster cache entries (`MAX_CACHEENTRY`).
const MAX_CACHE_ENTRY: usize = 0x24;
/// Open file handles (`MAX_FDHANDLES`).
const MAX_FD_HANDLES: usize = 3;
/// Cached directory entries (`MAX_CACHEDIRENTRY`).
const MAX_CACHE_DIR_ENTRY: usize = 3;

/// File attr: readable (`sceMcFileAttrReadable`).
const ATTR_READABLE: u16 = 0x0001;
/// File attr: writeable (`sceMcFileAttrWriteable`).
const ATTR_WRITEABLE: u16 = 0x0002;
/// File attr: executable (`sceMcFileAttrExecutable`).
const ATTR_EXECUTABLE: u16 = 0x0004;
/// File attr: duplicate-prohibited (`sceMcFileAttrDupProhibit`).
const ATTR_DUP_PROHIBIT: u16 = 0x0008;
/// File attr: regular file (`sceMcFileAttrFile`).
const ATTR_FILE: u16 = 0x0010;
/// File attr: sub-directory (`sceMcFileAttrSubdir`).
const ATTR_SUBDIR: u16 = 0x0020;
/// Create-directory flag (`sceMcFileCreateDir`).
const FILE_CREATE_DIR: i32 = 0x0040;
/// File attr: closed/unfinished (`sceMcFileAttrClosed`).
const ATTR_CLOSED: u16 = 0x0080;
/// Create-file flag (`sceMcFileCreateFile`, O_CREAT equivalent).
const FILE_CREATE_FILE: i32 = 0x0200;
/// Creation marker attr (`sceMcFile0400`).
const ATTR_0400: u16 = 0x0400;
/// File attr: PDA executable (`sceMcFileAttrPDAExec`).
const ATTR_PDA_EXEC: u16 = 0x0800;
/// File attr: PS1-format data (`sceMcFileAttrPS1`).
const ATTR_PS1: u16 = 0x1000;
/// File attr: hidden (`sceMcFileAttrHidden`).
const ATTR_HIDDEN: u16 = 0x2000;
/// File attr: entry exists (`sceMcFileAttrExists`).
const ATTR_EXISTS: u16 = 0x8000;

/// `sceMcStDateTime` (8 bytes).
#[repr(C)]
#[derive(Clone, Copy, PartialEq)]
struct McDateTime {
    resv2: u8,
    sec: u8,
    min: u8,
    hour: u8,
    day: u8,
    month: u8,
    year: u16,
}

impl McDateTime {
    const fn zeroed() -> Self {
        Self {
            resv2: 0,
            sec: 0,
            min: 0,
            hour: 0,
            day: 0,
            month: 0,
            year: 0,
        }
    }
}

const _: () = assert!(core::mem::size_of::<McDateTime>() == 8);

/// `McFsEntry` (PS2 directory entry, 512 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct FsEntry {
    mode: u16,
    unused: u16,
    length: u32,
    created: McDateTime,
    cluster: i32,
    dir_entry: i32,
    modified: McDateTime,
    attr: u32,
    unused2: [u32; 7],
    name: [u8; 32],
    unused3: [u8; 416],
}

impl FsEntry {
    const fn zeroed() -> Self {
        Self {
            mode: 0,
            unused: 0,
            length: 0,
            created: McDateTime::zeroed(),
            cluster: 0,
            dir_entry: 0,
            modified: McDateTime::zeroed(),
            attr: 0,
            unused2: [0; 7],
            name: [0; 32],
            unused3: [0; 416],
        }
    }
}

const _: () = assert!(core::mem::size_of::<FsEntry>() == 512);

/// `McFsEntryPS1` (PS1 directory entry, 128 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct FsEntryPs1 {
    mode: i32,
    length: i32,
    linked_block: i16,
    name: [u8; 20],
    field_1e: u8,
    field_1f: u8,
    created: McDateTime,
    field_28: i32,
    field_2c: u16,
    field_2e: u16,
    modified: McDateTime,
    field_38: i32,
    unused2: [u8; 65],
    field_7d: u8,
    field_7e: u8,
    edc: u8,
}

impl FsEntryPs1 {
    const fn zeroed() -> Self {
        Self {
            mode: 0,
            length: 0,
            linked_block: 0,
            name: [0; 20],
            field_1e: 0,
            field_1f: 0,
            created: McDateTime::zeroed(),
            field_28: 0,
            field_2c: 0,
            field_2e: 0,
            modified: McDateTime::zeroed(),
            field_38: 0,
            unused2: [0; 65],
            field_7d: 0,
            field_7e: 0,
            edc: 0,
        }
    }
}

const _: () = assert!(core::mem::size_of::<FsEntryPs1>() == 128);

/// `sceMcTblGetDir` (64 bytes, EE-facing directory record).
#[repr(C)]
#[derive(Clone, Copy)]
struct TblGetDir {
    create: McDateTime,
    modify: McDateTime,
    file_size_byte: u32,
    attr_file: u16,
    reserve1: u16,
    reserve2: u32,
    pda_apl_no: u32,
    entry_name: [u8; 32],
}

impl TblGetDir {
    const fn zeroed() -> Self {
        Self {
            create: McDateTime::zeroed(),
            modify: McDateTime::zeroed(),
            file_size_byte: 0,
            attr_file: 0,
            reserve1: 0,
            reserve2: 0,
            pda_apl_no: 0,
            entry_name: [0; 32],
        }
    }
}

const _: () = assert!(core::mem::size_of::<TblGetDir>() == 64);

/// `McCacheDir` (path-resolution scratch, 16 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct CacheDir {
    cluster: i32,
    fsindex: i32,
    maxent: i32,
    unused: u32,
}

impl CacheDir {
    const fn zeroed() -> Self {
        Self {
            cluster: 0,
            fsindex: 0,
            maxent: 0,
            unused: 0,
        }
    }
}

/// `MC_FHANDLE` (48 bytes). Link/size fields keep the C signed
/// semantics (-1 sentinels) in i32 storage.
#[repr(C)]
#[derive(Clone, Copy)]
struct FHandle {
    status: u8,
    wrflag: u8,
    rdflag: u8,
    unknown1: u8,
    drdflag: u8,
    unknown2: u8,
    port: u16,
    slot: u16,
    unknown3: u16,
    position: i32,
    filesize: i32,
    freeclink: i32,
    clink: i32,
    clust_offset: i32,
    cluster: i32,
    fsindex: i32,
    parent_cluster: i32,
    parent_fsindex: i32,
}

impl FHandle {
    const fn zeroed() -> Self {
        Self {
            status: 0,
            wrflag: 0,
            rdflag: 0,
            unknown1: 0,
            drdflag: 0,
            unknown2: 0,
            port: 0,
            slot: 0,
            unknown3: 0,
            position: 0,
            filesize: 0,
            freeclink: 0,
            clink: 0,
            clust_offset: 0,
            cluster: 0,
            fsindex: 0,
            parent_cluster: 0,
            parent_fsindex: 0,
        }
    }
}

const _: () = assert!(core::mem::size_of::<FHandle>() == 48);

/// `McCacheEntry` (16 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct CacheEntry {
    cluster: i32,
    cl_data: *mut u8,
    mc_slot: u16,
    wr_flag: u8,
    mc_port: u8,
    rd_flag: u8,
    unused: [u8; 3],
}

impl CacheEntry {
    const fn new() -> Self {
        Self {
            cluster: -1,
            cl_data: core::ptr::null_mut(),
            mc_slot: 0,
            wr_flag: 0,
            mc_port: 0,
            rd_flag: 0,
            unused: [0; 3],
        }
    }
}

const _: () = assert!(core::mem::size_of::<CacheEntry>() == 16);

/// `McFatCache`: root-directory cluster shortcut per (port, slot).
#[repr(C)]
#[derive(Clone, Copy)]
struct FatCache {
    entry: [i32; 1 + 256 * 2],
}

impl FatCache {
    const fn zeroed() -> Self {
        Self { entry: [0; 513] }
    }
}

static mut FDHANDLES: [FHandle; MAX_FD_HANDLES] = [FHandle::zeroed(); MAX_FD_HANDLES];
static mut CACHEBUF: [u8; MAX_CACHE_ENTRY * 1024] = [0; MAX_CACHE_ENTRY * 1024];
static mut ENTRYCACHE: [CacheEntry; MAX_CACHE_ENTRY] =
    [CacheEntry::new(); MAX_CACHE_ENTRY];
static mut MCCACHE_ORDER: [*mut CacheEntry; MAX_CACHE_ENTRY] =
    [core::ptr::null_mut(); MAX_CACHE_ENTRY];
static mut DIRCACHE: [FsEntry; MAX_CACHE_DIR_ENTRY] =
    [FsEntry::zeroed(); MAX_CACHE_DIR_ENTRY];
static mut FATCACHE: [[FatCache; 4]; 2] = [[FatCache::zeroed(); 4]; 2];
static mut PAGEBUF: [u8; 1056] = [0; 1056];
static mut PS1_PAGEBUF: [u8; 128] = [0; 128];
static mut PAGE_DATA: [*mut u8; 32] = [core::ptr::null_mut(); 32];
static mut ECC_DATA: [u8; 512] = [0; 512];
static mut BACKUP_BUF: [u8; 16384] = [0; 16384];
static mut BADBLOCK_PORT: i32 = 0;
static mut BADBLOCK_SLOT: i32 = 0;
static mut BADBLOCK: i32 = 0;
static mut REPLACEMENT_CLUSTER: [i32; 16] = [0; 16];
static mut WR_PORT: i32 = -1;
static mut WR_SLOT: i32 = -1;
static mut WR_BLOCK: i32 = -1;
static mut WR_FLAG3: i32 = -10;
static mut CURDIR_CLUSTER: i32 = -1;
static mut CURDIR_MAXENT: i32 = 0;
static mut CURDIR_LENGTH: i32 = 0;
static mut CURDIR_PATH: [u8; 1024] = [0; 1024];
static mut CURDIR_NAME: *const u8 = core::ptr::null();
static mut FS_MOD_TIME: McDateTime = McDateTime::zeroed();
static mut PS1_CUR_CLUSTER: i32 = 0;
static mut PS1_CUR_DIR: [u8; 64] = [0; 64];

const SUPERBLOCK_MAGIC: &[u8; 28] = b"Sony PS2 Memory Card Format ";
const SUPERBLOCK_VERSION: &[u8; 7] = b"1.2.0.0";

/// Write magic+version into a devinfo (byte loops: a bulk copy
/// inlines to unaligned loads sharing one HI16, which srxfixup
/// --irx1 rejects).
#[inline(never)]
fn superblock_magic_ptr() -> *const u8 {
    core::hint::black_box(SUPERBLOCK_MAGIC.as_ptr())
}

#[inline(never)]
fn superblock_version_ptr() -> *const u8 {
    core::hint::black_box(SUPERBLOCK_VERSION.as_ptr())
}

#[inline(never)]
fn write_superblock_magic(d: *mut DevInfo) {
    unsafe {
        let m = core::ptr::addr_of_mut!((*d).magic) as *mut u8;
        mem_zero(m, 28 + 12);
        let s = superblock_magic_ptr();
        for i in 0..28 {
            *m.add(i) = *s.add(i);
        }
        let v = superblock_version_ptr();
        for i in 0..7 {
            *m.add(28 + i) = *v.add(i);
        }
    }
}

#[inline(never)]
fn valid_card(port: i32, slot: i32) -> bool {
    (0..4).contains(&port) && (0..SLOT_LIMIT).contains(&slot)
}

#[inline(never)]
fn fhandle(fd: usize) -> *mut FHandle {
    let base = core::hint::black_box(core::ptr::addr_of_mut!(FDHANDLES)) as *mut FHandle;
    unsafe { base.add(fd) }
}

#[inline(never)]
fn dircache_at(i: usize) -> *mut FsEntry {
    let base = core::hint::black_box(core::ptr::addr_of_mut!(DIRCACHE)) as *mut FsEntry;
    unsafe { base.add(i) }
}

#[inline(never)]
fn entrycache_base() -> *mut CacheEntry {
    core::hint::black_box(core::ptr::addr_of_mut!(ENTRYCACHE)) as *mut CacheEntry
}

#[inline(never)]
fn cache_order() -> *mut *mut CacheEntry {
    core::hint::black_box(core::ptr::addr_of_mut!(MCCACHE_ORDER)) as *mut *mut CacheEntry
}

#[inline(never)]
fn pagebuf_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(PAGEBUF)) as *mut u8
}

#[inline(never)]
fn ps1_pagebuf_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(PS1_PAGEBUF)) as *mut u8
}

#[inline(never)]
fn ecc_data_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(ECC_DATA)) as *mut u8
}

#[inline(never)]
fn pagedata_ptr() -> *mut *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(PAGE_DATA)) as *mut *mut u8
}

#[inline(never)]
fn backup_buf_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(BACKUP_BUF)) as *mut u8
}

#[inline(never)]
fn curdir_path_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(CURDIR_PATH)) as *mut u8
}

#[inline(never)]
fn ps1_cur_dir_ptr() -> *mut u8 {
    core::hint::black_box(core::ptr::addr_of_mut!(PS1_CUR_DIR)) as *mut u8
}

#[inline(never)]
fn fatcache_entry(port: i32, slot: i32, num: i32) -> *mut i32 {
    let base = core::hint::black_box(core::ptr::addr_of_mut!(FATCACHE)) as *mut FatCache;
    let idx = ((port & 1) * 4 + slot) as usize;
    let fc = unsafe { base.add(idx) };
    unsafe { (*fc).entry.as_mut_ptr().add(num as usize) }
}

/// `mcman_chrpos`: index of `chr` in C string, or -1.
fn chrpos(s: *const u8, chr: u8) -> i32 {
    if s.is_null() || unsafe { *s } == 0 {
        return -1;
    }
    let mut i = 0i32;
    loop {
        if unsafe { *s.add(i as usize) } == chr {
            return i;
        }
        if unsafe { *s.add((i + 1) as usize) } == 0 {
            return -1;
        }
        i += 1;
    }
}

fn cstr_len(s: *const u8) -> i32 {
    let mut n = 0i32;
    while unsafe { *s.add(n as usize) } != 0 {
        n += 1;
    }
    n
}

/// Bounded length for fixed-size name fields (well-formed cards
/// NUL-pad names, so this matches C strlen there).
fn name_len(s: *const u8, max: usize) -> i32 {
    let mut n = 0usize;
    while n < max && unsafe { *s.add(n) } != 0 {
        n += 1;
    }
    n as i32
}

fn cstr_cmp(a: *const u8, b: *const u8) -> i32 {
    let mut i = 0usize;
    loop {
        let (x, y) = (unsafe { *a.add(i) }, unsafe { *b.add(i) });
        if x != y {
            return x as i32 - y as i32;
        }
        if x == 0 {
            return 0;
        }
        i += 1;
    }
}

fn cstr_ncmp(a: *const u8, b: *const u8, n: i32) -> i32 {
    let mut i = 0i32;
    while i < n {
        let (x, y) = (
            unsafe { *a.add(i as usize) },
            unsafe { *b.add(i as usize) },
        );
        if x != y {
            return x as i32 - y as i32;
        }
        if x == 0 {
            return 0;
        }
        i += 1;
    }
    0
}

fn cstr_copy(dst: *mut u8, src: *const u8) {
    let mut i = 0usize;
    loop {
        let c = unsafe { *src.add(i) };
        unsafe { *dst.add(i) = c };
        if c == 0 {
            break;
        }
        i += 1;
    }
}

/// strncpy semantics: copy src, NUL-pad (or truncate) to n bytes.
fn cstr_ncopy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0usize;
    while i < n {
        let c = unsafe { *src.add(i) };
        unsafe { *dst.add(i) = c };
        i += 1;
        if c == 0 {
            break;
        }
    }
    while i < n {
        unsafe { *dst.add(i) = 0 };
        i += 1;
    }
}

fn mem_zero(dst: *mut u8, n: usize) {
    unsafe { core::ptr::write_bytes(dst, 0, n) };
}

fn mem_set32(dst: *mut u8, n: usize, val: u32) {
    let words = n >> 2;
    for i in 0..words {
        unsafe { *(dst.add(i * 4) as *mut u32) = val };
    }
    for i in words * 4..n {
        unsafe { *dst.add(i) = val as u8 };
    }
}

/// Compare an FsEntry name field with a NUL-terminated literal.
fn name_eq(entry_name: *const u8, lit: &[u8]) -> bool {
    // lit excludes the trailing NUL.
    for i in 0..32usize {
        let c = unsafe { *entry_name.add(i) };
        let want = if i < lit.len() { lit[i] } else { 0 };
        if c != want {
            return false;
        }
        if c == 0 {
            return true;
        }
    }
    lit.len() == 32
}

/// Copy a whole FsEntry through a raw pointer (upstream copies
/// 64 bytes at a time; a single 512-byte copy is equivalent).
fn copy_fs_entry(dst: *mut FsEntry, src: *const FsEntry) {
    unsafe { core::ptr::copy_nonoverlapping(src as *const u8, dst as *mut u8, 512) };
}

/// `long_multiply`: 32x32 -> (hi, lo) via 16-bit splitting.
fn long_multiply(v1: u32, v2: u32) -> (u32, u32) {
    let a = (v1 >> 16) & 0xffff;
    let b = v1 & 0xffff;
    let c = (v2 >> 16) & 0xffff;
    let d = v2 & 0xffff;
    let mut lo = b * d;
    let x = a * d + c * b;
    let y = ((lo >> 16) & 0xffff) + x;
    lo = (lo & 0xffff) | ((y & 0xffff) << 16);
    let mut hi = (y >> 16) & 0xffff;
    hi += a * c;
    (hi, lo)
}

/// BCD byte to binary (`btoi`).
fn btoi(c: u8) -> u16 {
    (((c >> 4) & 0xf) * 10 + (c & 0xf)) as u16
}

/// `mcman_getmcrtime`: current CDVD clock as McDateTime.
fn get_mcrtime(tm: *mut McDateTime) {
    use prussia_iop_rt::imports::{sceCdRC, CdClock};
    let mut cd = CdClock::default();
    let mut retries = 64i32;
    loop {
        if unsafe { sceCdRC(&mut cd) } != 0 {
            break;
        }
        retries -= 1;
        if retries <= 0 {
            break;
        }
    }
    unsafe {
        if cd.stat & 0x80 != 0 {
            (*tm).year = 2000;
            (*tm).month = 3;
            (*tm).day = 4;
            (*tm).hour = 0;
            (*tm).min = 0;
            (*tm).sec = 0;
            (*tm).resv2 = 0;
        } else {
            (*tm).resv2 = 0;
            (*tm).sec = btoi(cd.second) as u8;
            (*tm).min = btoi(cd.minute) as u8;
            (*tm).hour = btoi(cd.hour) as u8;
            (*tm).day = btoi(cd.day) as u8;
            (*tm).month = if cd.month & 0x10 != 0 {
                (cd.month & 0xf) + 0xa
            } else {
                cd.month & 0xf
            };
            (*tm).year = btoi(cd.year) + 2000;
        }
    }
}

/// `mcman_checkdirpath`: wildcard (?/*) match of `str1` (entry
/// name) against pattern `str2`.
fn check_dir_path(str1: *const u8, str2: *const u8) -> bool {
    let mut p1 = str1;
    let mut p2 = str2;
    loop {
        let pos1 = chrpos(p2, b'?');
        let pos2 = chrpos(p2, b'*');
        if pos1 < 0 && pos2 < 0 {
            return cstr_cmp(p2, p1) == 0;
        }
        let mut pos = pos2;
        if pos1 >= 0 {
            pos = pos1;
            if pos2 >= 0 && pos1 < pos2 {
                pos = pos1;
            }
        }
        if cstr_ncmp(p2, p1, pos) != 0 {
            return false;
        }
        p2 = unsafe { p2.add(pos as usize) };
        p1 = unsafe { p1.add(pos as usize) };
        while unsafe { *p2 } == b'?' {
            if unsafe { *p1 } == 0 {
                return true;
            }
            p2 = unsafe { p2.add(1) };
            p1 = unsafe { p1.add(1) };
        }
        if unsafe { *p2 } != b'*' {
            break;
        }
    }
    while unsafe { *p2 } == b'*' || unsafe { *p2 } == b'?' {
        p2 = unsafe { p2.add(1) };
    }
    if unsafe { *p2 } != 0 {
        loop {
            let pos = chrpos(p1, unsafe { *p2 });
            if pos < 0 {
                return false;
            }
            p1 = unsafe { p1.add(pos as usize) };
            if check_dir_path(p1, p2) {
                break;
            }
            p1 = unsafe { p1.add(1) };
        }
    }
    true
}

/// `mcman_invhandles`: invalidate handles for (port, slot).
fn inv_handles(port: i32, slot: i32) {
    for i in 0..MAX_FD_HANDLES {
        let fh = fhandle(i);
        unsafe {
            if (*fh).port as i32 == port && (*fh).slot as i32 == slot {
                (*fh).status = 0;
            }
        }
    }
}

/// `mcman_correctdata`: ECC check/correct one 128-byte block.
/// Returns 0 ok, -1 single-bit fixed, -2 single-bit detected,
/// -3 uncorrectable (upstream codes).
fn correct_data(buf: *mut u8, ecc: *const u8) -> i32 {
    let mut eccbuf = [0u8; 12];
    McDataChecksum(buf, eccbuf.as_mut_ptr());
    let mut xor0 = (unsafe { *ecc } ^ eccbuf[0]) as i32;
    let xor1 = (unsafe { *ecc.add(1) } ^ eccbuf[1]) as i32;
    let xor2 = (unsafe { *ecc.add(2) } ^ eccbuf[2]) as i32;
    let mut xor3 = xor1 ^ xor2;
    let xor4 = (xor0 & 0xf) ^ (xor0 >> 4);
    if xor0 == 0 && xor1 == 0 && xor2 == 0 {
        return 0;
    }
    if xor3 == 0x7f && xor4 == 0x7 {
        if xor2 >= 0x80 {
            return -3;
        }
        unsafe {
            *buf.add(xor2 as usize) ^= 1u8 << (xor0 >> 4);
        }
        return -1;
    }
    xor0 = 0;
    let mut bits = 7i32;
    loop {
        if xor3 & 1 != 0 {
            xor0 += 1;
        }
        bits -= 1;
        xor3 >>= 1;
        if bits < 0 {
            break;
        }
    }
    let mut v4 = xor4;
    bits = 3;
    loop {
        if v4 & 1 != 0 {
            xor0 += 1;
        }
        bits -= 1;
        v4 >>= 1;
        if bits < 0 {
            break;
        }
    }
    if xor0 == 1 {
        -2
    } else {
        -3
    }
}

/// `McReadPage` core (main.c): raw page read with ECC correction
/// and retries. Internal raw reads use `mc_read_page` directly.
fn read_page_corr(port: i32, slot: i32, page: i32, buf: *mut u8) -> i32 {
    let pagesize = devinfo(port, slot).pagesize as i32;
    let count = (pagesize + 127) >> 7;
    let erase_byte: u8 = if devinfo(port, slot).cardflags & CF_ERASE_ZEROES != 0 {
        0x00
    } else {
        0xff
    };
    let mut eccbuf = [0u8; 32];
    let mut retries = 0i32;
    let mut ecres = 0i32;
    'retry: loop {
        if mc_read_page(port, slot, page, buf, eccbuf.as_mut_ptr()) == RES_SUCCEED {
            if devinfo(port, slot).cardflags & CF_USE_ECC != 0 {
                let spare = spare_size(port, slot);
                if spare > 0 && eccbuf[(spare - 1) as usize] == erase_byte {
                    break 'retry;
                }
                if count > 0 {
                    let mut pecc = eccbuf.as_mut_ptr();
                    let mut pdata = buf;
                    let mut index = 0i32;
                    loop {
                        let r = correct_data(pdata, pecc);
                        if r < ecres {
                            ecres = r;
                        }
                        pecc = unsafe { pecc.add(3) };
                        pdata = unsafe { pdata.add(128) };
                        index += 1;
                        if index >= count {
                            break;
                        }
                    }
                }
                if ecres == RES_SUCCEED {
                    break 'retry;
                }
                if retries == 4 && !(ecres < RES_NO_FORMAT) {
                    break 'retry;
                }
            } else {
                break 'retry;
            }
        }
        retries += 1;
        if retries >= 5 {
            break 'retry;
        }
    }
    if retries < 5 {
        RES_SUCCEED
    } else if ecres != RES_SUCCEED {
        RES_NO_FORMAT
    } else {
        RES_CHANGED_CARD
    }
}


/// `mcman_initcache`.
fn init_cache() {
    let base = entrycache_base();
    let order = cache_order();
    let buf = core::hint::black_box(core::ptr::addr_of_mut!(CACHEBUF)) as *mut u8;
    for i in 0..MAX_CACHE_ENTRY {
        unsafe {
            (*base.add(i)).cl_data = buf.add(i * 1024);
            *order.add(i) = base.add(MAX_CACHE_ENTRY - 1 - i);
            (*base.add(i)).cluster = -1;
        }
    }
    for i in 0..4 {
        let d0 = devinfo(0, i);
        d0.unknown3 = 0xffff_ffff;
        d0.unknown4 = 0xffff_ffff;
        let d0 = devinfo(0, i);
        d0.unknown5 = -1;
        let d1 = devinfo(1, i);
        d1.unknown3 = 0xffff_ffff;
        d1.unknown4 = 0xffff_ffff;
        let d1 = devinfo(1, i);
        d1.unknown5 = -1;
        for num in 0..513 {
            unsafe { *fatcache_entry(0, i, num) = -1 };
            unsafe { *fatcache_entry(1, i, num) = -1 };
        }
        unsafe { *fatcache_entry(0, i, 0) = 0 };
        unsafe { *fatcache_entry(1, i, 0) = 0 };
    }
}

/// `mcman_getcacheentry`.
fn get_cache_entry(port: i32, slot: i32, cluster: i32) -> *mut CacheEntry {
    let base = entrycache_base();
    for i in 0..MAX_CACHE_ENTRY {
        let e = unsafe { base.add(i) };
        unsafe {
            if (*e).mc_port as i32 == port
                && (*e).mc_slot as i32 == slot
                && (*e).cluster == cluster
            {
                return e;
            }
        }
    }
    core::ptr::null_mut()
}

/// `mcman_freecluster`.
fn free_cluster(port: i32, slot: i32, cluster: i32) {
    let base = entrycache_base();
    for i in 0..MAX_CACHE_ENTRY {
        let e = unsafe { base.add(i) };
        unsafe {
            if (*e).mc_port as i32 == port
                && (*e).mc_slot as i32 == slot
                && (*e).cluster == cluster
            {
                (*e).cluster = -1;
                (*e).wr_flag = 0;
            }
        }
    }
}

/// `mcman_clearcache`.
fn clear_cache(port: i32, slot: i32) -> i32 {
    let order = cache_order();
    let mut i = MAX_CACHE_ENTRY as i32 - 1;
    while i >= 0 {
        let e = unsafe { *order.add(i as usize) };
        unsafe {
            if (*e).mc_port as i32 == port
                && (*e).mc_slot as i32 == slot
                && (*e).cluster >= 0
            {
                (*e).mc_port = 0xff;
                (*e).mc_slot = 0xffff;
                (*e).wr_flag = 0;
                (*e).cluster = -1;
            }
        }
        i -= 1;
    }
    for i in 0..MAX_CACHE_ENTRY - 1 {
        let e = unsafe { *order.add(i) };
        if unsafe { (*e).cluster } < 0 {
            let mut found = false;
            for j in i + 1..MAX_CACHE_ENTRY {
                let e2 = unsafe { *order.add(j) };
                if unsafe { (*e2).cluster } >= 0 {
                    unsafe {
                        *order.add(i) = e2;
                        *order.add(j) = e;
                    }
                    found = true;
                    break;
                }
            }
            if !found {
                break;
            }
        }
    }
    for num in 0..513 {
        unsafe { *fatcache_entry(port, slot, num) = -1 };
    }
    unsafe { *fatcache_entry(port, slot, 0) = 0 };
    RES_SUCCEED
}

/// `mcman_get1stcacheEntp`.
fn first_cache_entry() -> *mut CacheEntry {
    unsafe { *cache_order() }
}

/// `Mc1stCacheEntSetWrFlagOff` body.
fn first_cache_wr_off() {
    let e = first_cache_entry();
    unsafe { (*e).wr_flag = 0xff };
}

/// `mcman_addcacheentry`: move entry to the MRU front.
fn add_cache_entry(mce: *mut CacheEntry) {
    let order = cache_order();
    let mut i = MAX_CACHE_ENTRY as i32 - 1;
    loop {
        if unsafe { *order.add(i as usize) } == mce {
            break;
        }
        i -= 1;
        if i < 0 {
            break;
        }
    }
    if i > 0 {
        let mut j = i;
        while j != 0 {
            unsafe {
                *order.add(j as usize) = *order.add((j - 1) as usize);
            }
            j -= 1;
        }
    }
    unsafe { *order.add(0) = mce };
}

/// `mcman_getFATindex`.
fn get_fat_index(port: i32, slot: i32, num: i32) -> i32 {
    unsafe { *fatcache_entry(port, slot, num) }
}

/// `McGetFATentry` body.
fn get_fat_entry(port: i32, slot: i32, fat_index: i32, out: *mut i32) -> i32 {
    let d = devinfo(port, slot);
    let fat_entries = d.fat_entries_per_cluster as i32;
    let ifc_list = d.ifc_list;
    let indirect_index = fat_index / nz32(fat_entries);
    let fat_offset = fat_index % nz32(fat_entries);
    let ifc_index = indirect_index / nz32(fat_entries);
    let indirect_offset = indirect_index % nz32(fat_entries);
    let mut mce: *mut CacheEntry = core::ptr::null_mut();
    let mut r = read_cluster(port, slot, ifc_list[ifc_index as usize] as i32, &mut mce);
    if r != RES_SUCCEED {
        return -78;
    }
    let fc = unsafe { (*mce).cl_data } as *const i32;
    let entry = unsafe { *fc.add(indirect_offset as usize) };
    r = read_cluster(port, slot, entry, &mut mce);
    if r != RES_SUCCEED {
        return -79;
    }
    let fc = unsafe { (*mce).cl_data } as *const i32;
    unsafe { *out = *fc.add(fat_offset as usize) };
    RES_SUCCEED
}

/// `McSetFATentry` body.
fn set_fat_entry(port: i32, slot: i32, fat_index: i32, fat_entry: i32) -> i32 {
    let d = devinfo(port, slot);
    let fat_entries = d.fat_entries_per_cluster as i32;
    let ifc_list = d.ifc_list;
    let indirect_index = fat_index / nz32(fat_entries);
    let fat_offset = fat_index % nz32(fat_entries);
    let ifc_index = indirect_index / nz32(fat_entries);
    let indirect_offset = indirect_index % nz32(fat_entries);
    let mut mce: *mut CacheEntry = core::ptr::null_mut();
    let mut r = read_cluster(port, slot, ifc_list[ifc_index as usize] as i32, &mut mce);
    if r != RES_SUCCEED {
        return -75;
    }
    let fc = unsafe { (*mce).cl_data } as *const i32;
    let entry = unsafe { *fc.add(indirect_offset as usize) };
    r = read_cluster(port, slot, entry, &mut mce);
    if r != RES_SUCCEED {
        return -76;
    }
    let fc = unsafe { (*mce).cl_data } as *mut i32;
    unsafe {
        *fc.add(fat_offset as usize) = fat_entry;
        (*mce).wr_flag = 1;
    }
    RES_SUCCEED
}

/// `McReadCluster` body (PS2 cached cluster read).
fn read_cluster(
    port: i32,
    slot: i32,
    cluster_in: i32,
    out: *mut *mut CacheEntry,
) -> i32 {
    let mut cluster = cluster_in;
    let d = devinfo(port, slot);
    let cpb = d.clusters_per_block as i32;
    let ppc = d.pages_per_cluster as i32;
    let pagesize = d.pagesize as i32;
    let backup1 = d.backup_block1 as i32;
    let badblock = unsafe { *badblock_ptr() };
    if badblock > 0 && cpb > 0 {
        let block = cluster / nz32(cpb);
        let off = cluster % nz32(cpb);
        let bad_port = unsafe { *badblock_port_ptr() };
        let bad_slot = unsafe { *badblock_slot_ptr() };
        if block == badblock && bad_port == port && bad_slot == slot {
            cluster = backup1 * cpb + off;
        } else {
            for i in 0..cpb {
                let rep = unsafe { *(replacement_ptr()).add(i as usize) };
                if rep != 0 && rep == cluster {
                    let boff = i % nz32(cpb);
                    cluster = backup1 * cpb + boff;
                }
            }
        }
    }
    let mut mce = get_cache_entry(port, slot, cluster);
    if mce.is_null() {
        let order = cache_order();
        mce = unsafe { *order.add(MAX_CACHE_ENTRY - 1) };
        unsafe {
            if (*mce).wr_flag != 0 {
                let r = flush_cache_entry(mce);
                if r != RES_SUCCEED {
                    return r;
                }
            }
            (*mce).mc_port = port as u8;
            (*mce).mc_slot = slot as u16;
            (*mce).cluster = cluster;
            (*mce).rd_flag = 0;
        }
        for i in 0..ppc {
            let r = read_page_corr(
                port,
                slot,
                cluster * ppc + i,
                unsafe { (*mce).cl_data.add((i * pagesize) as usize) },
            );
            if r != RES_SUCCEED {
                return -21;
            }
        }
    }
    add_cache_entry(mce);
    unsafe { *out = mce };
    RES_SUCCEED
}

/// `mcman_readclusterPS1` body.
fn read_cluster_ps1(
    port: i32,
    slot: i32,
    cluster: i32,
    out: *mut *mut CacheEntry,
) -> i32 {
    let pagesize = devinfo(port, slot).pagesize as i32;
    let mut mce = get_cache_entry(port, slot, cluster);
    if mce.is_null() {
        let order = cache_order();
        mce = unsafe { *order.add(MAX_CACHE_ENTRY - 1) };
        unsafe {
            if (*mce).wr_flag != 0 {
                let r = flush_cache_entry(mce);
                if r != RES_SUCCEED {
                    return r;
                }
            }
            (*mce).mc_port = port as u8;
            (*mce).mc_slot = slot as u16;
            (*mce).cluster = cluster;
        }
        let ppfc = MC_CLUSTER_SIZE / nz32(pagesize);
        for i in 0..ppfc {
            let r = mc_read_ps1_pda_card(
                port,
                slot,
                cluster + i,
                unsafe { (*mce).cl_data.add((i * pagesize) as usize) },
            );
            if r != RES_SUCCEED {
                return -21;
            }
        }
    }
    add_cache_entry(mce);
    unsafe { *out = mce };
    RES_SUCCEED
}

/// `McReadDirEntry` body: resolve (cluster, fsindex) through the
/// FAT chain with the fatcache shortcut for the root directory.
fn read_dir_entry(
    port: i32,
    slot: i32,
    cluster: i32,
    fsindex: i32,
    out: *mut *mut FsEntry,
) -> i32 {
    let d = devinfo(port, slot);
    let per_cluster = (d.cluster_size as i32) >> 9;
    let alloc_offset = d.alloc_offset as i32;
    let maxent = 0x402 / nz32(per_cluster);
    let index = fsindex / nz32(per_cluster);
    let mut clust = cluster;
    let mut i = 0i32;
    if cluster == 0 && index != 0 {
        if index < maxent {
            let e = unsafe { *fatcache_entry(port, slot, index) };
            if e >= 0 {
                clust = e;
            }
        }
        if index > 0 {
            loop {
                if i >= maxent {
                    break;
                }
                let e = unsafe { *fatcache_entry(port, slot, i) };
                if e < 0 {
                    break;
                }
                clust = e;
                i += 1;
                if i >= index {
                    break;
                }
            }
        }
        i -= 1;
    }
    if i < index {
        loop {
            let mut next = 0i32;
            let r = get_fat_entry(port, slot, clust, &mut next);
            if r != RES_SUCCEED {
                return -70;
            }
            clust = next;
            if clust as u32 == 0xffff_ffff {
                return RES_NO_ENTRY;
            }
            clust &= !0x8000_0000u32 as i32;
            i += 1;
            if cluster == 0 && i < maxent {
                unsafe { *fatcache_entry(port, slot, i) = clust };
            }
            if i >= index {
                break;
            }
        }
    }
    let mut mce: *mut CacheEntry = core::ptr::null_mut();
    let r = read_cluster(port, slot, alloc_offset + clust, &mut mce);
    if r != RES_SUCCEED {
        return -71;
    }
    let off = ((fsindex % nz32(per_cluster)) << 9) as usize;
    unsafe { *out = ((*mce).cl_data.add(off)) as *mut FsEntry };
    RES_SUCCEED
}

/// `mcman_readdirentryPS1` body.
fn read_dir_entry_ps1(
    port: i32,
    slot: i32,
    cluster: i32,
    out: *mut *mut FsEntryPs1,
) -> i32 {
    if cluster < 0 || cluster >= 15 {
        return -73;
    }
    let pagesize = devinfo(port, slot).pagesize as i32;
    let ppfc = MC_CLUSTER_SIZE / nz32(pagesize);
    let c1 = cluster + 1;
    let index = c1 / nz32(ppfc);
    let offset = c1 % nz32(ppfc);
    let mut mce: *mut CacheEntry = core::ptr::null_mut();
    let r = read_cluster_ps1(port, slot, index * ppfc, &mut mce);
    if r != RES_SUCCEED {
        return -74;
    }
    unsafe {
        *out = ((*mce).cl_data.add((offset << 7) as usize)) as *mut FsEntryPs1;
        (**out).field_7d = 0;
    }
    RES_SUCCEED
}

/// `McFlushCache` body.
fn flush_cache(port: i32, slot: i32) -> i32 {
    let order = cache_order();
    let mut i = MAX_CACHE_ENTRY as i32 - 1;
    while i >= 0 {
        let mce = unsafe { *order.add(i as usize) };
        unsafe {
            if (*mce).mc_port as i32 == port
                && (*mce).mc_slot as i32 == slot
                && (*mce).wr_flag != 0
            {
                let r = flush_cache_entry(mce);
                if r != RES_SUCCEED {
                    return r;
                }
            }
        }
        i -= 1;
    }
    RES_SUCCEED
}

/// `mcman_replaceBackupBlock`.
fn replace_backup_block(port: i32, slot: i32, block: i32) -> i32 {
    let badblock = unsafe { *badblock_ptr() };
    if badblock > 0 {
        return RES_FAIL_REPLACE;
    }
    let d = devinfo(port, slot);
    let mut i = 0usize;
    while i < 16 {
        if d.bad_block_list[i] == -1 {
            break;
        }
        i += 1;
    }
    if i >= 16 {
        return RES_FULL_DEVICE;
    }
    let alloc_end = d.alloc_end;
    let max_alloc = d.max_allocatable_clusters;
    if alloc_end.wrapping_sub(max_alloc) < 8 {
        return RES_FULL_DEVICE;
    }
    let d = devinfo(port, slot);
    d.alloc_end -= 8;
    d.bad_block_list[i] = block;
    unsafe {
        *badblock_port_ptr() = port;
        *badblock_slot_ptr() = slot;
        *badblock_ptr() = -1;
    }
    let d = devinfo(port, slot);
    ((d.alloc_offset + d.alloc_end) / nz_u32(d.clusters_per_block)) as i32
}

/// `mcman_fillbackupblock1`.
fn fill_backup_block1(
    port: i32,
    slot: i32,
    block: i32,
    pagedata: *const *mut u8,
    eccdata: *mut u8,
) -> i32 {
    let badblock = unsafe { *badblock_ptr() };
    if badblock != 0 {
        let bad_port = unsafe { *badblock_port_ptr() };
        let bad_slot = unsafe { *badblock_slot_ptr() };
        if badblock != block || bad_port != port || bad_slot != slot {
            return RES_FAIL_REPLACE;
        }
    }
    let d = devinfo(port, slot);
    let (alloc_off, cpb, blocksize, backup1, backup2) = (
        d.alloc_offset,
        d.clusters_per_block,
        d.blocksize as i32,
        d.backup_block1 as i32,
        d.backup_block2 as i32,
    );
    if (alloc_off / nz_u32(cpb)) as i32 == block {
        return RES_FAIL_REPLACE;
    }
    let mut r = mc_erase_block(
        port,
        slot,
        backup2,
        core::ptr::null_mut(),
        core::ptr::null_mut(),
    );
    if r != RES_SUCCEED {
        return r;
    }
    r = mc_erase_block(
        port,
        slot,
        backup1,
        core::ptr::null_mut(),
        core::ptr::null_mut(),
    );
    if r != RES_SUCCEED {
        return r;
    }
    let d = devinfo(port, slot);
    let mut i = 0usize;
    while i < 16 {
        if d.bad_block_list[i] == -1 {
            break;
        }
        i += 1;
    }
    if i >= 16 {
        return RES_FAIL_REPLACE;
    }
    let spare = spare_size(port, slot);
    let page_offset = backup1 * blocksize;
    let mut pe = eccdata;
    for i in 0..blocksize {
        let data = unsafe { *pagedata.add(i as usize) };
        r = mc_write_page(port, slot, page_offset + i, data, pe);
        if r != RES_SUCCEED {
            return r;
        }
        pe = unsafe { pe.add(spare as usize) };
    }
    unsafe {
        *badblock_port_ptr() = port;
        *badblock_slot_ptr() = slot;
        *badblock_ptr() = block;
        core::ptr::write_bytes(
            replacement_ptr(),
            0,
            16,
        );
    }
    RES_SUCCEED
}

/// `mcman_flushcacheentry`.
fn flush_cache_entry(mce: *mut CacheEntry) -> i32 {
    unsafe {
        if (*mce).wr_flag == 0 {
            return RES_SUCCEED;
        }
    }
    let port = unsafe { (*mce).mc_port as i32 };
    let slot = unsafe { (*mce).mc_slot as i32 };
    let d = devinfo(port, slot);
    let pagesize = d.pagesize as i32;
    let cardtype = d.cardtype;

    if cardtype == TYPE_NONE {
        unsafe { (*mce).wr_flag = 0 };
        return RES_SUCCEED;
    }

    if cardtype == TYPE_PS1 || cardtype == TYPE_PDA {
        let ppfc = MC_CLUSTER_SIZE / nz32(pagesize);
        let mut i = unsafe { (*mce).cluster };
        let mut j = 0i32;
        let mut r = 0i32;
        'lbl0: loop {
            if ppfc > 0 {
                loop {
                    let wr = unsafe { (*mce).wr_flag };
                    if (wr >> j) & 1 != 0 {
                        r = mc_write_ps1_pda_card(
                            port,
                            slot,
                            i,
                            unsafe { (*mce).cl_data.add((pagesize * j) as usize) },
                        );
                        if r == RES_FAIL_REPLACE {
                            break;
                        }
                        if r != RES_SUCCEED {
                            return -50;
                        }
                    }
                    i += 1;
                    j += 1;
                    if j >= ppfc {
                        break;
                    }
                }
            }
            if j == ppfc {
                r = probe_ps1_card2(port, slot);
                if r == -14 {
                    r = RES_FAIL_REPLACE;
                }
            }
            if cardtype != TYPE_PS1 {
                if r == RES_FAIL_REPLACE {
                    return r;
                }
                unsafe { (*mce).wr_flag = 0 };
                return RES_SUCCEED;
            }
            if r != 8 {
                unsafe { (*mce).wr_flag = 0 };
                return RES_SUCCEED;
            }
            let wr = unsafe { (*mce).wr_flag } as u32;
            if wr & !((!0u32) << j) == 0 {
                unsafe { (*mce).wr_flag = 0 };
                return RES_SUCCEED;
            }
            if j == 0 {
                unsafe { (*mce).wr_flag = 0 };
                return RES_SUCCEED;
            }
            j -= 1;
            i -= 1;
            loop {
                let wr = unsafe { (*mce).wr_flag };
                if (wr >> j) & 1 != 0 {
                    let fr = fill_ps1_backup_area(port, slot, i);
                    if fr != RES_SUCCEED {
                        return RES_FAIL_REPLACE;
                    }
                    continue 'lbl0;
                }
                j += 1;
                if j == 0 {
                    break;
                }
                if j > ppfc {
                    break;
                }
            }
            unsafe { (*mce).wr_flag = 0 };
            return RES_SUCCEED;
        }
    }

    // PS2: whole-block programming through the backup blocks.
    let d = devinfo(port, slot);
    let cpb = d.clusters_per_block as i32;
    let blocksize = d.blocksize as i32;
    let ppc = d.pages_per_cluster as i32;
    let cluster = unsafe { (*mce).cluster };
    let block = cluster / nz32(cpb);
    let sparesize = spare_size(port, slot);
    let mut flag = 0i32;
    let mut pmce: [*mut CacheEntry; 16] = [core::ptr::null_mut(); 16];
    {
        let base = entrycache_base();
        for idx in 0..MAX_CACHE_ENTRY {
            let e = unsafe { base.add(idx) };
            unsafe {
                if (*e).mc_slot as i32 == slot && (*e).mc_port as i32 == port {
                    let t1 = (*e).cluster / nz32(cpb);
                    let t2 = (*e).cluster % nz32(cpb);
                    if t1 == block && t2 >= 0 && t2 < 16 {
                        pmce[t2 as usize] = e;
                        if (*e).rd_flag == 0 {
                            flag = 1;
                        }
                    }
                }
            }
        }
    }
    let pagedata = pagedata_ptr();
    let backupbuf = backup_buf_ptr();
    if cpb > 0 {
        let mut pageindex = 0i32;
        for i in 0..cpb {
            if !pmce[i as usize].is_null() {
                let src = unsafe { (*pmce[i as usize]).cl_data };
                for j in 0..ppc {
                    unsafe {
                        *pagedata.add((pageindex + j) as usize) =
                            src.add((j * pagesize) as usize);
                    }
                }
            } else {
                for j in 0..ppc {
                    let offset = (pageindex + j) * pagesize;
                    unsafe {
                        *pagedata.add((pageindex + j) as usize) =
                            backupbuf.add(offset as usize);
                    }
                    let r = read_page_corr(
                        port,
                        slot,
                        (block * cpb + i) * ppc + j,
                        unsafe { backupbuf.add(offset as usize) },
                    );
                    if r != RES_SUCCEED {
                        return -51;
                    }
                }
            }
            pageindex += ppc;
        }
    }

    let eccdata = ecc_data_ptr();
    let pagebuf = pagebuf_ptr();
    let mut low_ecc = [0u8; 32];

    'lbl1: loop {
        let badblock = unsafe { *badblock_ptr() };
        if flag != 0 && badblock <= 0 {
            let backup1 = devinfo(port, slot).backup_block1 as i32;
            let mut r = mc_erase_block(
                port,
                slot,
                backup1,
                pagedata as *mut *mut c_void,
                eccdata as *mut c_void,
            );
            if r == RES_FAIL_REPLACE {
                let nb = replace_backup_block(port, slot, backup1);
                devinfo(port, slot).backup_block1 = nb as u32;
                continue 'lbl1;
            }
            if r != RES_SUCCEED {
                return -52;
            }
            unsafe { *(pagebuf as *mut u32) = (block as u32) | 0x8000_0000 };
            let ecc_count = if pagesize < 0 {
                (pagesize + 0x7f) >> 7
            } else {
                pagesize >> 7
            };
            let mut i = 0i32;
            loop {
                if i >= ecc_count {
                    break;
                }
                McDataChecksum(
                    unsafe { pagebuf.add((i * 128) as usize) },
                    low_ecc.as_mut_ptr().wrapping_add((i * 3) as usize),
                );
                i += 1;
            }
            let backup2 = devinfo(port, slot).backup_block2 as i32;
            r = mc_write_page(port, slot, backup2 * blocksize, pagebuf, low_ecc.as_ptr());
            if r == RES_FAIL_REPLACE {
                let nb = replace_backup_block(port, slot, backup2);
                devinfo(port, slot).backup_block2 = nb as u32;
                continue 'lbl1;
            }
            if r != RES_SUCCEED {
                return -53;
            }
            {
                let mut pe = eccdata;
                for i in 0..blocksize {
                    let data = unsafe { *pagedata.add(i as usize) };
                    r = mc_write_page(
                        port,
                        slot,
                        devinfo(port, slot).backup_block1 as i32 * blocksize + i,
                        data,
                        pe,
                    );
                    if r == RES_FAIL_REPLACE {
                        let b1 = devinfo(port, slot).backup_block1 as i32;
                        let nb = replace_backup_block(port, slot, b1);
                        devinfo(port, slot).backup_block1 = nb as u32;
                        continue 'lbl1;
                    }
                    if r != RES_SUCCEED {
                        return -54;
                    }
                    pe = unsafe { pe.add(sparesize as usize) };
                }
            }
            let backup2 = devinfo(port, slot).backup_block2 as i32;
            r = mc_write_page(
                port,
                slot,
                backup2 * blocksize + 1,
                pagebuf,
                low_ecc.as_ptr(),
            );
            if r == RES_FAIL_REPLACE {
                let nb = replace_backup_block(port, slot, backup2);
                devinfo(port, slot).backup_block2 = nb as u32;
                continue 'lbl1;
            }
            if r != RES_SUCCEED {
                return -55;
            }
        }

        let mut r = mc_erase_block(
            port,
            slot,
            block,
            pagedata as *mut *mut c_void,
            eccdata as *mut c_void,
        );
        if r == RES_FAIL_REPLACE {
            r = fill_backup_block1(port, slot, block, pagedata, eccdata);
            for e in pmce.iter() {
                if !e.is_null() {
                    unsafe { (**e).wr_flag = 0 };
                }
            }
            if r == RES_FAIL_REPLACE {
                return r;
            }
            return -58;
        }
        if r != RES_SUCCEED {
            return -57;
        }
        if blocksize > 0 {
            let mut pe = eccdata;
            for i in 0..blocksize {
                let ci = (i / nz32(ppc)) as usize;
                if ci >= 16 || pmce[ci].is_null() {
                    let data = unsafe { *pagedata.add(i as usize) };
                    r = mc_write_page(port, slot, block * blocksize + i, data, pe);
                    if r == RES_FAIL_REPLACE {
                        let fr = fill_backup_block1(port, slot, block, pagedata, eccdata);
                        for e in pmce.iter() {
                            if !e.is_null() {
                                unsafe { (**e).wr_flag = 0 };
                            }
                        }
                        if fr == RES_FAIL_REPLACE {
                            return fr;
                        }
                        return -58;
                    }
                    if r != RES_SUCCEED {
                        return -57;
                    }
                }
                pe = unsafe { pe.add(sparesize as usize) };
            }
        }
        if blocksize > 0 {
            let mut pe = eccdata;
            for i in 0..blocksize {
                let ci = (i / nz32(ppc)) as usize;
                if ci < 16 && !pmce[ci].is_null() {
                    let data = unsafe { *pagedata.add(i as usize) };
                    r = mc_write_page(port, slot, block * blocksize + i, data, pe);
                    if r == RES_FAIL_REPLACE {
                        let fr = fill_backup_block1(port, slot, block, pagedata, eccdata);
                        for e in pmce.iter() {
                            if !e.is_null() {
                                unsafe { (**e).wr_flag = 0 };
                            }
                        }
                        if fr == RES_FAIL_REPLACE {
                            return fr;
                        }
                        return -58;
                    }
                    if r != RES_SUCCEED {
                        return -57;
                    }
                }
                pe = unsafe { pe.add(sparesize as usize) };
            }
        }
        for e in pmce.iter() {
            if !e.is_null() {
                unsafe { (**e).wr_flag = 0 };
            }
        }
        let badblock = unsafe { *badblock_ptr() };
        if flag != 0 && badblock <= 0 {
            let backup2 = devinfo(port, slot).backup_block2 as i32;
            r = mc_erase_block(
                port,
                slot,
                backup2,
                core::ptr::null_mut(),
                core::ptr::null_mut(),
            );
            if r == RES_FAIL_REPLACE {
                let nb = replace_backup_block(port, slot, backup2);
                devinfo(port, slot).backup_block2 = nb as u32;
                continue 'lbl1;
            }
            if r != RES_SUCCEED {
                return -58;
            }
        }
        break 'lbl1;
    }
    RES_SUCCEED
}

/// `mcman_allocatable` helper (format/setdevinfos shared math).
fn allocatable_clusters(clusters_per_card: u32) -> i32 {
    let (hi, _) = long_multiply(clusters_per_card, 0x1062_4dd3);
    let temp = (hi >> 6).wrapping_sub(clusters_per_card >> 31);
    let t = (((((temp << 5).wrapping_sub(temp)) << 2)
        .wrapping_add(temp)
        << 3)
        .wrapping_add(1));
    t as i32
}

/// `mcman_setdevspec`.
fn set_dev_spec(port: i32, slot: i32) -> i32 {
    let d = devinfo(port, slot);
    let mut cardsize: i32 = 0;
    let r = mc_get_card_spec(
        port,
        slot,
        core::ptr::addr_of_mut!((*d).pagesize),
        core::ptr::addr_of_mut!((*d).blocksize),
        &mut cardsize,
        core::ptr::addr_of_mut!((*d).cardflags),
    );
    if r != RES_SUCCEED {
        return RES_FULL_DEVICE;
    }
    let d = devinfo(port, slot);
    let pagesize = d.pagesize as i32;
    let blocksize = d.blocksize as i32;
    d.pages_per_cluster = (MC_CLUSTER_SIZE / nz32(pagesize)) as u16;
    d.cluster_size = MC_CLUSTER_SIZE as u32;
    d.unknown1 = 0;
    d.unknown2 = 0;
    d.unused = 0xff00;
    d.fat_entries_per_cluster = MC_FAT_ENTRIES as u32;
    d.unknown5 = -1;
    d.rootdir_cluster2 = d.rootdir_cluster;
    let ppc = d.pages_per_cluster as i32;
    d.clusters_per_block = (blocksize / nz32(ppc)) as u32;
    d.clusters_per_card =
        ((cardsize / nz32(blocksize)) * (blocksize / nz32(ppc))) as u32;
    RES_SUCCEED
}

/// `mcman_setdevinfos`: read+validate the PS2 superblock.
fn set_dev_infos(port: i32, slot: i32) -> i32 {
    {
        let d = devinfo(port, slot);
        wmemset(d as *mut DevInfo as *mut u8, 384, 0);
        d.cardform = 0;
        d.cardtype = TYPE_NONE;
    }
    let r = set_dev_spec(port, slot);
    if r != RES_SUCCEED {
        return -49;
    }
    devinfo(port, slot).cardform = -1;
    let pagebuf = pagebuf_ptr();
    let r = read_page_corr(port, slot, 0, pagebuf);
    if r == RES_NO_FORMAT {
        return RES_NO_FORMAT;
    }
    if r != RES_SUCCEED {
        return -48;
    }
    if cstr_ncmp(SUPERBLOCK_MAGIC.as_ptr(), pagebuf, 28) != 0 {
        return RES_NO_FORMAT;
    }
    unsafe {
        if (*pagebuf.add(28) as i32 - 48 == 1) && (*pagebuf.add(30) as i32 - 48 == 0) {
            return RES_NO_FORMAT;
        }
    }
    let d = devinfo(port, slot);
    unsafe {
        core::ptr::copy_nonoverlapping(pagebuf, d as *mut DevInfo as *mut u8, 0x150);
    }
    devinfo(port, slot).cardtype = TYPE_PS2;
    let r = check_backup_blocks(port, slot);
    if r != RES_SUCCEED {
        return -47;
    }
    let mut pfse: *mut FsEntry = core::ptr::null_mut();
    let r = read_dir_entry(port, slot, 0, 0, &mut pfse);
    if r != RES_SUCCEED {
        return RES_NO_FORMAT;
    }
    if !name_eq(unsafe { (*pfse).name.as_ptr() }, b".") {
        return RES_NO_FORMAT;
    }
    let r = read_dir_entry(port, slot, 0, 1, &mut pfse);
    if r != RES_SUCCEED {
        return -45;
    }
    if !name_eq(unsafe { (*pfse).name.as_ptr() }, b"..") {
        return RES_NO_FORMAT;
    }
    devinfo(port, slot).cardform = 1;
    unsafe {
        if (*pagebuf.add(28) as i32 - 48 == 1) && (*pagebuf.add(30) as i32 - 48 == 1) {
            let d = devinfo(port, slot);
            let cpb = d.clusters_per_block;
            let b2 = d.backup_block2;
            if cpb * b2 == d.alloc_end {
                let d = devinfo(port, slot);
                d.alloc_end = cpb * b2 - d.alloc_offset;
            }
        }
    }
    let d = devinfo(port, slot);
    let (cpc, cpb, alloc_offset, bad_list) = (
        d.clusters_per_card,
        d.clusters_per_block,
        d.alloc_offset,
        d.bad_block_list,
    );
    let alloc_cap = allocatable_clusters(cpc);
    let mut valid = 0i32;
    let mut cnt = 0i32;
    let mut cur = alloc_offset as i32;
    while cnt < alloc_cap {
        if cur as u32 >= cpc {
            break;
        }
        if cpb > 0 && (cur % nz_u32(cpb) as i32 == 0 || alloc_offset as i32 == cur) {
            valid = 1;
            for rr in 0..16 {
                if cpb > 0 && (cur / nz_u32(cpb) as i32) as u32 == bad_list[rr] as u32 {
                    valid = 0;
                }
            }
        }
        if valid == 1 {
            cnt += 1;
        }
        cur += 1;
    }
    devinfo(port, slot).max_allocatable_clusters =
        (cur as u32).wrapping_sub(alloc_offset);
    RES_SUCCEED
}

/// `mcman_reportBadBlocks`.
fn report_bad_blocks(port: i32, slot: i32) -> i32 {
    let d = devinfo(port, slot);
    wmemset(
        core::ptr::addr_of_mut!((*d).bad_block_list) as *mut u8,
        128,
        -1,
    );
    let d = devinfo(port, slot);
    if d.cardflags & CF_BAD_BLOCK == 0 {
        return RES_SUCCEED;
    }
    let pagesize = d.pagesize as i32;
    let err_limit = (((pagesize as u32) & 0xffff) + ((pagesize as u32) & 1)) >> 1;
    let erase_byte: u8 = if d.cardflags & CF_ERASE_ZEROES != 0 {
        0xff
    } else {
        0x00
    };
    let (cpc, cpb, blocksize) = (
        d.clusters_per_card as i32,
        d.clusters_per_block as i32,
        d.blocksize as i32,
    );
    if cpb <= 0 || cpc / nz32(cpb) <= 0 {
        return RES_SUCCEED;
    }
    let pagebuf = pagebuf_ptr();
    let mut bad_blocks = 0i32;
    let mut block = 0i32;
    'blocks: loop {
        if bad_blocks >= 16 {
            break;
        }
        let mut err_cnt = 0i32;
        let mut page = 0i32;
        'pages: loop {
            let r = read_page_corr(port, slot, block * blocksize + page, pagebuf);
            if r == RES_NO_FORMAT {
                devinfo(port, slot).bad_block_list[bad_blocks as usize] = block;
                bad_blocks += 1;
                break 'pages;
            }
            if r != RES_SUCCEED {
                return r;
            }
            if devinfo(port, slot).cardflags & CF_USE_ECC == 0 {
                for i in 0..pagesize {
                    if unsafe { *pagebuf.add(i as usize) } != erase_byte {
                        err_cnt += 1;
                    }
                    if err_cnt >= err_limit as i32 {
                        devinfo(port, slot).bad_block_list[bad_blocks as usize] =
                            block;
                        bad_blocks += 1;
                        break;
                    }
                }
            }
            page += 1;
            if page >= 2 {
                break 'pages;
            }
        }
        block += 1;
        if (block as u32) >= (cpc / nz32(cpb)) as u32 {
            break 'blocks;
        }
    }
    RES_SUCCEED
}

/// `mcman_checkBackupBlocks`.
fn check_backup_blocks(port: i32, slot: i32) -> i32 {
    let d = devinfo(port, slot);
    let (blocksize, backup1, backup2, cpb, ppc, pagesize, erase_zeroes) = (
        d.blocksize as i32,
        d.backup_block1 as i32,
        d.backup_block2 as i32,
        d.clusters_per_block as i32,
        d.pages_per_cluster as i32,
        d.pagesize as i32,
        d.cardflags & CF_ERASE_ZEROES != 0,
    );
    let pagebuf = pagebuf_ptr();
    let r1 = read_page_corr(port, slot, backup2 * blocksize, pagebuf);
    let mut value1 = unsafe { *(pagebuf as *const u32) };
    if erase_zeroes && value1 == 0 {
        value1 = 0xffff_ffff;
    }
    if value1 != 0xffff_ffff {
        value1 &= !0x8000_0000u32;
    }
    let r2 = read_page_corr(port, slot, backup2 * blocksize + 1, pagebuf);
    let mut value2 = unsafe { *(pagebuf as *const u32) };
    if erase_zeroes && value2 == 0 {
        value2 = 0xffff_ffff;
    }
    if value2 != 0xffff_ffff {
        value2 &= !0x8000_0000u32;
    }
    if (value1 != 0xffff_ffff && value2 == 0xffff_ffff) || r1 < 0 || r2 < 0 {
        return mc_erase_block(
            port,
            slot,
            backup2,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        );
    }
    if value1 == 0xffff_ffff && value1 == value2 {
        return RES_SUCCEED;
    }
    let pagedata = pagedata_ptr();
    for r1v in 0..cpb {
        let mut mce: *mut CacheEntry = core::ptr::null_mut();
        let _ = read_cluster(port, slot, backup1 * cpb + r1v, &mut mce);
        unsafe { (*mce).rd_flag = 1 };
        for r2v in 0..ppc {
            unsafe {
                *pagedata.add((r1v * ppc + r2v) as usize) =
                    (*mce).cl_data.add((r2v * pagesize) as usize);
            }
        }
    }
    let mut r = mc_erase_block(
        port,
        slot,
        value1 as i32,
        pagedata as *mut *mut c_void,
        ecc_data_ptr() as *mut c_void,
    );
    if r != RES_SUCCEED {
        return r;
    }
    let eccsize_base = pagesize + if pagesize < 0 { 0x1f } else { 0 };
    let eccsize = eccsize_base >> 5;
    for r1v in 0..blocksize {
        let data = unsafe { *pagedata.add(r1v as usize) };
        r = mc_write_page(
            port,
            slot,
            value1 as i32 * blocksize + r1v,
            data,
            unsafe { ecc_data_ptr().add((eccsize * r1v) as usize) },
        );
        if r != RES_SUCCEED {
            return r;
        }
    }
    for r1v in 0..cpb {
        free_cluster(port, slot, backup1 * cpb + r1v);
    }
    mc_erase_block(
        port,
        slot,
        backup2,
        core::ptr::null_mut(),
        core::ptr::null_mut(),
    )
}

/// `mcman_writecluster` (format-time cluster tester).
fn write_cluster(port: i32, slot: i32, cluster: i32, flag: i32) -> i32 {
    let d = devinfo(port, slot);
    let cpb = d.clusters_per_block as i32;
    let blocksize = d.blocksize as i32;
    let pagesize = d.pagesize as i32;
    let bad_list = d.bad_block_list;
    let block = if cpb == 0 { 0 } else { cluster / nz32(cpb) };
    unsafe {
        let (wp, ws, wb) = (
            *wr_port_ptr(),
            *wr_slot_ptr(),
            *wr_block_ptr(),
        );
        if wp == port && ws == slot && wb == block {
            return *wr_flag3_ptr();
        }
        *wr_port_ptr() = port;
        *wr_slot_ptr() = slot;
        *wr_block_ptr() = block;
        *wr_flag3_ptr() = -9;
    }
    for i in 0..16 {
        if bad_list[i] < 0 {
            break;
        }
        if bad_list[i] == block {
            unsafe { *wr_flag3_ptr() = 0 };
            return RES_SUCCEED;
        }
    }
    if flag != 0 {
        let pagedata = pagedata_ptr();
        let pagebuf = pagebuf_ptr();
        for i in 1..blocksize {
            unsafe { *pagedata.add(i as usize) = core::ptr::null_mut() };
        }
        unsafe { *pagedata = pagebuf };
        let pageword_cnt = pagesize >> 2;
        let page = block * blocksize;
        let mut erase_value: u32 = if devinfo(port, slot).cardflags & CF_ERASE_ZEROES != 0 {
            0xffff_ffff
        } else {
            0x0000_0000
        };
        for i in 0..pageword_cnt {
            unsafe { *(pagebuf.add((i * 4) as usize) as *mut u32) = erase_value };
        }
        let mut r = mc_erase_block(
            port,
            slot,
            block,
            pagedata as *mut *mut c_void,
            ecc_data_ptr() as *mut c_void,
        );
        if r == RES_FAIL_REPLACE {
            return RES_SUCCEED;
        }
        if r != RES_SUCCEED {
            return RES_CHANGED_CARD;
        }
        for i in 1..blocksize {
            r = mc_write_page(port, slot, page + i, pagebuf, ecc_data_ptr());
            if r == RES_FAIL_REPLACE {
                return RES_SUCCEED;
            }
            if r != RES_SUCCEED {
                return RES_NO_FORMAT;
            }
        }
        for i in 1..blocksize {
            r = read_page_corr(port, slot, page + i, pagebuf);
            if r == RES_NO_FORMAT {
                return RES_SUCCEED;
            }
            if r != RES_SUCCEED {
                return RES_FULL_DEVICE;
            }
            for j in 0..pageword_cnt {
                if unsafe { *(pagebuf.add((j * 4) as usize) as *const u32) } != erase_value {
                    unsafe { *wr_flag3_ptr() = 0 };
                    return RES_SUCCEED;
                }
            }
        }
        r = mc_erase_block(
            port,
            slot,
            block,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        );
        if r != RES_SUCCEED {
            return RES_CHANGED_CARD;
        }
        r = mc_write_page(port, slot, page, pagebuf, ecc_data_ptr());
        if r == RES_FAIL_REPLACE {
            return RES_SUCCEED;
        }
        if r != RES_SUCCEED {
            return RES_NO_FORMAT;
        }
        r = read_page_corr(port, slot, page, pagebuf);
        if r == RES_NO_FORMAT {
            return RES_SUCCEED;
        }
        if r != RES_SUCCEED {
            return RES_FULL_DEVICE;
        }
        for j in 0..pageword_cnt {
            if unsafe { *(pagebuf.add((j * 4) as usize) as *const u32) } != erase_value {
                unsafe { *wr_flag3_ptr() = 0 };
                return RES_SUCCEED;
            }
        }
        r = mc_erase_block(
            port,
            slot,
            block,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        );
        if r == RES_FAIL_REPLACE {
            return RES_SUCCEED;
        }
        if r != RES_SUCCEED {
            return RES_FULL_DEVICE;
        }
        erase_value = !erase_value;
        for i in 0..blocksize {
            r = read_page_corr(port, slot, page + i, pagebuf);
            if r != RES_SUCCEED {
                return RES_DENIED_PERMIT;
            }
            for j in 0..pageword_cnt {
                if unsafe { *(pagebuf.add((j * 4) as usize) as *const u32) } != erase_value {
                    unsafe { *wr_flag3_ptr() = 0 };
                    return RES_SUCCEED;
                }
            }
        }
    }
    unsafe { *wr_flag3_ptr() = 1 };
    unsafe { *wr_flag3_ptr() }
}

/// `McCreateDirentry` body.
fn create_direntry(
    port: i32,
    slot: i32,
    parent_cluster: i32,
    num_entries: i32,
    cluster: i32,
    ctime: *const McDateTime,
) -> i32 {
    let alloc_offset = devinfo(port, slot).alloc_offset as i32;
    let mut mce: *mut CacheEntry = core::ptr::null_mut();
    let r = read_cluster(port, slot, alloc_offset + cluster, &mut mce);
    if r != RES_SUCCEED {
        return r;
    }
    let cl = unsafe { (*mce).cl_data };
    mem_zero(cl, MC_CLUSTER_SIZE as usize);
    let mfe = cl as *mut FsEntry;
    let mfe_next = unsafe { mfe.add(1) };
    unsafe {
        (*mfe).mode = ATTR_READABLE
            | ATTR_WRITEABLE
            | ATTR_EXECUTABLE
            | ATTR_SUBDIR
            | ATTR_0400
            | ATTR_EXISTS;
        if ctime.is_null() {
            get_mcrtime(core::ptr::addr_of_mut!((*mfe).created));
        } else {
            (*mfe).created = *ctime;
        }
        (*mfe).modified = (*mfe).created;
        (*mfe).length = 0;
        (*mfe).dir_entry = num_entries;
        (*mfe).cluster = parent_cluster;
        (*mfe).name[0] = b'.';
        (*mfe).name[1] = 0;
    }
    let cur: *mut FsEntry;
    if parent_cluster == 0 && num_entries == 0 {
        unsafe {
            (*mfe_next).created = (*mfe).created;
            (*mfe).length = 2;
        }
        cur = mfe_next;
        unsafe {
            (*cur).mode = ATTR_WRITEABLE
                | ATTR_EXECUTABLE
                | ATTR_SUBDIR
                | ATTR_0400
                | ATTR_EXISTS
                | ATTR_HIDDEN;
            (*cur).dir_entry = 0;
            (*cur).cluster = 0;
        }
    } else {
        let mut pfse: *mut FsEntry = core::ptr::null_mut();
        let _ = read_dir_entry(port, slot, parent_cluster, 0, &mut pfse);
        unsafe {
            (*mfe_next).created = (*pfse).created;
        }
        cur = mfe_next;
        unsafe {
            (*cur).mode = ATTR_READABLE
                | ATTR_WRITEABLE
                | ATTR_EXECUTABLE
                | ATTR_SUBDIR
                | ATTR_0400
                | ATTR_EXISTS;
            (*cur).dir_entry = (*pfse).dir_entry;
            (*cur).cluster = (*pfse).cluster;
        }
    }
    unsafe {
        (*cur).modified = (*cur).created;
        (*cur).length = 0;
        (*cur).name[0] = b'.';
        (*cur).name[1] = b'.';
        (*cur).name[2] = 0;
        (*mce).wr_flag = 1;
    }
    RES_SUCCEED
}

/// `McSetDirEntryState` body.
fn set_dir_entry_state(
    port: i32,
    slot: i32,
    cluster: i32,
    fsindex: i32,
    flags: i32,
) -> i32 {
    let mut fse: *mut FsEntry = core::ptr::null_mut();
    let r = read_dir_entry(port, slot, cluster, fsindex, &mut fse);
    if r != RES_SUCCEED {
        return r;
    }
    unsafe {
        if (*fse).name[0] == b'.' && ((*fse).name[1] == 0 || (*fse).name[1] == b'.') {
            return RES_NO_ENTRY;
        }
    }
    for i in 0..MAX_FD_HANDLES {
        let fh = fhandle(i);
        unsafe {
            if (*fh).status == 0 {
                continue;
            }
            if (*fh).port as i32 != port || (*fh).slot as i32 != slot {
                continue;
            }
            if (*fh).cluster != cluster {
                continue;
            }
            if (*fh).fsindex == fsindex {
                return RES_DENIED_PERMIT;
            }
        }
    }
    unsafe {
        if flags == 0 {
            (*fse).mode &= ATTR_EXISTS - 1;
        } else {
            (*fse).mode |= ATTR_EXISTS;
        }
    }
    first_cache_wr_off();
    let mut fat_index = unsafe { (*fse).cluster };
    if fat_index >= 0 {
        let d = devinfo(port, slot);
        if (fat_index as u32) < d.unknown2 {
            d.unknown2 = fat_index as u32;
        }
        devinfo(port, slot).unknown5 = -1;
        loop {
            let mut fat_entry = 0i32;
            let r = get_fat_entry(port, slot, fat_index, &mut fat_entry);
            if r != RES_SUCCEED {
                return r;
            }
            if flags == 0 {
                fat_entry &= !0x8000_0000u32 as i32;
                let d = devinfo(port, slot);
                if (fat_index as u32) < d.unknown2 {
                    d.unknown2 = fat_entry as u32;
                }
            } else {
                fat_entry |= -2147483648i32;
            }
            let r = set_fat_entry(port, slot, fat_index, fat_entry);
            if r != RES_SUCCEED {
                return r;
            }
            fat_index = fat_entry & !0x8000_0000u32 as i32;
            if fat_index == 0x7fff_ffff {
                break;
            }
        }
    }
    RES_SUCCEED
}

/// `mcman_fatRseek`.
fn fat_rseek(fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, position, freeclink, clink, clust_off) = unsafe {
        (
            (*fh).port as i32,
            (*fh).slot as i32,
            (*fh).position,
            (*fh).freeclink,
            (*fh).clink,
            (*fh).clust_offset,
        )
    };
    let d = devinfo(port, slot);
    let (cluster_size, alloc_offset) = (d.cluster_size as i32, d.alloc_offset as i32);
    let mut entries = position / nz32(cluster_size);
    let mut fat_index;
    if (entries as u32) < (clust_off as u32) {
        fat_index = freeclink;
    } else {
        fat_index = clink;
        entries -= clust_off;
    }
    if entries == 0 {
        if fat_index >= 0 {
            return fat_index + alloc_offset;
        }
        return RES_FULL_DEVICE;
    }
    loop {
        let mut fat_entry = 0i32;
        let r = get_fat_entry(port, slot, fat_index, &mut fat_entry);
        if r != RES_SUCCEED {
            return r;
        }
        fat_index = fat_entry;
        if fat_index >= -1 {
            return RES_FULL_DEVICE;
        }
        entries -= 1;
        fat_index &= !0x8000_0000u32 as i32;
        unsafe {
            (*fh).clink = fat_index;
            (*fh).clust_offset = position / nz32(cluster_size) - entries;
        }
        if entries <= 0 {
            break;
        }
    }
    fat_index + alloc_offset
}

/// `mcman_fatWseek`.
fn fat_wseek(fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, position) = unsafe {
        ((*fh).port as i32, (*fh).slot as i32, (*fh).position)
    };
    let d = devinfo(port, slot);
    let cluster_size = d.cluster_size as i32;
    let mut entries = position / nz32(cluster_size);
    let mut fat_index;
    let clust_off = unsafe { (*fh).clust_offset };
    if clust_off == 0 || (entries as u32) < (clust_off as u32) {
        fat_index = unsafe { (*fh).freeclink };
        if fat_index < 0 {
            fat_index = find_free2(port, slot, 1);
            if fat_index < 0 {
                return RES_FULL_DEVICE;
            }
            let mce = first_cache_entry();
            unsafe { (*fh).freeclink = fat_index };
            let r = close2(fd);
            if r != RES_SUCCEED {
                return r;
            }
            add_cache_entry(mce);
            let _ = flush_cache(port, slot);
        }
    } else {
        fat_index = unsafe { (*fh).clink };
        entries -= clust_off;
    }
    if entries != 0 {
        loop {
            let mut fat_entry = 0i32;
            let r = get_fat_entry(port, slot, fat_index, &mut fat_entry);
            if r != RES_SUCCEED {
                return r;
            }
            if (fat_entry as u32) >= 0xffff_ffff {
                let nr = find_free2(port, slot, 1);
                if nr < 0 {
                    return nr;
                }
                fat_entry = (nr as u32 | 0x8000_0000) as i32;
                let mce = first_cache_entry();
                let r = set_fat_entry(port, slot, fat_index, fat_entry);
                if r != RES_SUCCEED {
                    return r;
                }
                add_cache_entry(mce);
            }
            entries -= 1;
            fat_index = fat_entry & !0x8000_0000u32 as i32;
            if entries <= 0 {
                break;
            }
        }
    }
    unsafe {
        (*fh).clink = fat_index;
        (*fh).clust_offset = position / nz32(cluster_size);
    }
    RES_SUCCEED
}

/// `mcman_findfree2`.
fn find_free2(port: i32, slot: i32, reserve: i32) -> i32 {
    let d = devinfo(port, slot);
    let (fat_entries, max_alloc, alloc_offset, cpb, ifc_list) = (
        d.fat_entries_per_cluster as i32,
        d.max_allocatable_clusters,
        d.alloc_offset,
        d.clusters_per_block as i32,
        d.ifc_list,
    );
    let badblock = unsafe { *badblock_ptr() };
    let mut rfree = 0i32;
    let mut mce1: *mut CacheEntry = core::ptr::null_mut();
    let mut mce2: *mut CacheEntry = core::ptr::null_mut();
    let start = devinfo(port, slot).unknown2;
    let mut fat_index = start as i32;
    while (fat_index as u32) < max_alloc {
        let indirect_index = fat_index / nz32(fat_entries);
        let fat_offset = fat_index % nz32(fat_entries);
        if fat_offset == 0 || (fat_index as u32) == start {
            let ifc_index = indirect_index / nz32(fat_entries);
            let r = read_cluster(
                port,
                slot,
                ifc_list[ifc_index as usize] as i32,
                &mut mce1,
            );
            if r != RES_SUCCEED {
                return r;
            }
            let indirect_offset = indirect_index % nz32(fat_entries);
            let fc1 = unsafe { (*mce1).cl_data } as *const i32;
            let target = unsafe { *fc1.add(indirect_offset as usize) };
            let r = read_cluster(port, slot, target, &mut mce2);
            if r != RES_SUCCEED {
                return r;
            }
        }
        // Upstream re-reads the indirect FAT cluster every
        // iteration (the guard brace is commented out there);
        // the cached mce1 from the last load is reused.
        let indirect_offset = indirect_index % nz32(fat_entries);
        let _ = indirect_offset;
        if mce1.is_null() {
            break;
        }
        let fc1 = unsafe { (*mce1).cl_data } as *const i32;
        let target = unsafe { *fc1.add(indirect_offset as usize) };
        let r = read_cluster(port, slot, target, &mut mce2);
        if r != RES_SUCCEED {
            return r;
        }
        let fc2 = unsafe { (*mce2).cl_data } as *mut i32;
        let entry = unsafe { *fc2.add(fat_offset as usize) };
        if entry >= 0 {
            let block = if cpb == 0 {
                0
            } else {
                ((alloc_offset + fat_offset as u32) / nz32(cpb) as u32) as i32
            };
            if block != badblock {
                if reserve != 0 {
                    unsafe {
                        *fc2.add(fat_offset as usize) = -1;
                        (*mce2).wr_flag = 1;
                    }
                    devinfo(port, slot).unknown2 = fat_index as u32;
                    return fat_index;
                }
                rfree += 1;
            }
        }
        fat_index += 1;
    }
    if reserve != 0 {
        return RES_FULL_DEVICE;
    }
    if rfree != 0 {
        rfree
    } else {
        RES_FULL_DEVICE
    }
}

/// `mcman_getentspace`.
fn get_ent_space(port: i32, slot: i32, dirname: *const u8) -> i32 {
    let mut cache_dir = CacheDir::zeroed();
    let mut fse: *mut FsEntry = core::ptr::null_mut();
    let r = cache_dir_entry(port, slot, dirname, Some(&mut cache_dir), &mut fse, 1);
    if r > 0 {
        return RES_NO_ENTRY;
    }
    if r < 0 {
        return r;
    }
    let mfe = unsafe { *fse };
    let mut entspace = (mfe.length & 1) as i32;
    let mut i = 0u32;
    while i < mfe.length {
        let r = read_dir_entry(port, slot, mfe.cluster, i as i32, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
        if unsafe { (*fse).mode } & ATTR_EXISTS == 0 {
            entspace += 1;
        }
        i += 1;
    }
    entspace
}

/// `mcman_getdirinfo`: look up one path component inside the
/// directory described by `pfse`. Returns 0 found, 1 not found,
/// 2 hidden-denied, 3 hidden (see upstream comments).
fn get_dir_info(
    port: i32,
    slot: i32,
    pfse: *mut FsEntry,
    filename: *const u8,
    pcd: Option<*mut CacheDir>,
    unknown_flag: i32,
) -> i32 {
    let mut pos = chrpos(filename, b'/');
    if pos < 0 {
        pos = cstr_len(filename);
    }
    let mut ret = 0i32;
    let ps1flag = ps1_card_flag();
    let pcd_none_or_neg = |pcd: Option<*mut CacheDir>| -> bool {
        match pcd {
            None => true,
            Some(p) => (unsafe { (*p).maxent }) < 0,
        }
    };
    if pos == 2 && cstr_ncmp(filename, b"..\0".as_ptr(), 2) == 0 {
        let mut fse: *mut FsEntry = core::ptr::null_mut();
        let mut r = read_dir_entry(port, slot, unsafe { (*pfse).cluster }, 0, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
        r = read_dir_entry(port, slot, unsafe { (*fse).cluster }, 0, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
        if let Some(p) = pcd {
            unsafe {
                (*p).cluster = (*fse).cluster;
                (*p).fsindex = (*fse).dir_entry;
            }
        }
        r = read_dir_entry(
            port,
            slot,
            unsafe { (*fse).cluster },
            unsafe { (*fse).dir_entry },
            &mut fse,
        );
        if r != RES_SUCCEED {
            return r;
        }
        copy_fs_entry(pfse, fse);
        if unsafe { (*fse).mode } & ATTR_HIDDEN != 0 {
            ret = 1;
            if !ps1flag {
                ret = 2;
                if pcd_none_or_neg(pcd) {
                    return 3;
                }
            }
        }
        if pcd_none_or_neg(pcd) {
            return RES_SUCCEED;
        }
    } else if pos == 1 && cstr_ncmp(filename, b".\0".as_ptr(), 1) == 0 {
        let mut fse: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, unsafe { (*pfse).cluster }, 0, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
        if let Some(p) = pcd {
            unsafe {
                (*p).cluster = (*fse).cluster;
                (*p).fsindex = (*fse).dir_entry;
            }
        }
        if unsafe { (*fse).mode } & ATTR_HIDDEN != 0 {
            ret = 1;
            if !ps1flag {
                ret = 2;
                if pcd_none_or_neg(pcd) {
                    return 3;
                }
            } else if pcd_none_or_neg(pcd) {
                return RES_SUCCEED;
            }
        } else {
            ret = 1;
            if pcd_none_or_neg(pcd) {
                return RES_SUCCEED;
            }
        }
    }

    if let Some(p) = pcd {
        unsafe {
            if (*p).maxent >= 0 {
                (*p).maxent = (*pfse).length as i32;
            }
        }
    }
    let pfse_length = unsafe { (*pfse).length };
    if pfse_length > 0 {
        let mut i = 0i32;
        loop {
            let pfse_cluster = unsafe { (*pfse).cluster };
            let mut fse: *mut FsEntry = core::ptr::null_mut();
            let r = read_dir_entry(port, slot, pfse_cluster, i, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            let (fse_mode, fse_name_ptr) = unsafe { ((*fse).mode, (*fse).name.as_ptr()) };
            if let Some(p) = pcd {
                unsafe {
                    if fse_mode & ATTR_EXISTS == 0 && i < (*p).maxent {
                        (*p).maxent = i;
                    }
                }
            }
            if unknown_flag != 0 {
                if fse_mode & ATTR_EXISTS == 0 {
                    i += 1;
                    if (i as u32) >= pfse_length {
                        break;
                    }
                    continue;
                }
            } else if fse_mode & ATTR_EXISTS != 0 {
                i += 1;
                if (i as u32) >= pfse_length {
                    break;
                }
                continue;
            }
            if ret != 0 {
                i += 1;
                if (i as u32) >= pfse_length {
                    break;
                }
                continue;
            }
            let mut matched = false;
            let name_len = name_len(fse_name_ptr, 32);
            if pos >= 11
                && cstr_ncmp(
                    unsafe { filename.add(10) },
                    unsafe { fse_name_ptr.add(10) },
                    pos - 10,
                ) == 0
            {
                let len = if name_len >= pos { name_len } else { pos };
                if cstr_ncmp(filename, fse_name_ptr, len) == 0 {
                    matched = true;
                }
            }
            if !matched {
                let len = if name_len >= pos { name_len } else { pos };
                if cstr_ncmp(filename, fse_name_ptr, len) != 0 {
                    i += 1;
                    if (i as u32) >= pfse_length {
                        break;
                    }
                    continue;
                }
            }
            ret = 1;
            if fse_mode & ATTR_HIDDEN != 0 && !ps1flag {
                ret = 2;
            }
            match pcd {
                None => break,
                Some(p) => unsafe {
                    (*p).fsindex = i;
                    (*p).cluster = pfse_cluster;
                },
            }
            if let Some(p) = pcd {
                if unsafe { (*p).maxent } < 0 {
                    break;
                }
            }
            i += 1;
            if (i as u32) >= pfse_length {
                break;
            }
        }
    }
    if ret == 2 {
        return 2;
    }
    if ret < 1 {
        1
    } else {
        0
    }
}

/// `mcman_cachedirentry`: resolve a full path to its directory
/// entry. Returns 0 found, 1 missing-final (pcacheDir at the
/// parent), 2 missing-intermediate (or empty path on a dead
/// entry), 3 hidden-denied, negative on error.
fn cache_dir_entry(
    port: i32,
    slot: i32,
    filename: *const u8,
    pcache_dir: Option<*mut CacheDir>,
    pfse_out: *mut *mut FsEntry,
    unknown_flag: i32,
) -> i32 {
    let mut local_dir = CacheDir::zeroed();
    local_dir.maxent = -1;
    let pcd: *mut CacheDir = match pcache_dir {
        Some(p) => p,
        None => &mut local_dir as *mut CacheDir,
    };
    let mut p = filename;
    let (mut cluster, mut fsindex);
    if unsafe { *p } == b'/' {
        p = unsafe { p.add(1) };
        cluster = 0;
        fsindex = 0;
    } else {
        let d = devinfo(port, slot);
        cluster = d.rootdir_cluster2 as i32;
        fsindex = d.unknown1 as i32;
    }
    let mut fse: *mut FsEntry = core::ptr::null_mut();
    let mut r = read_dir_entry(port, slot, cluster, fsindex, &mut fse);
    if r != RES_SUCCEED {
        return r;
    }
    if unsafe { *p } == 0 {
        if unsafe { (*fse).mode } & ATTR_EXISTS == 0 {
            return 2;
        }
        copy_fs_entry(dircache_at(0), fse);
        r = get_dir_info(port, slot, dircache_at(0), b".\0".as_ptr(), Some(pcd), unknown_flag);
        let _ = read_dir_entry(
            port,
            slot,
            unsafe { (*pcd).cluster },
            unsafe { (*pcd).fsindex },
            pfse_out,
        );
        if r > 0 {
            return 2;
        }
        return r;
    }
    loop {
        let fmode = ATTR_READABLE | ATTR_EXECUTABLE;
        if unsafe { (*fse).mode } & fmode != fmode {
            return RES_DENIED_PERMIT;
        }
        copy_fs_entry(dircache_at(0), fse);
        r = get_dir_info(port, slot, dircache_at(0), p, Some(pcd), unknown_flag);
        if r > 0 {
            if chrpos(p, b'/') >= 0 {
                return 2;
            }
            unsafe {
                (*pcd).cluster = cluster;
                (*pcd).fsindex = fsindex;
            }
            return 1;
        }
        let rp = chrpos(p, b'/');
        if rp >= 0 && unsafe { *p.add((rp + 1) as usize) } != 0 {
            p = unsafe { p.add((rp + 1) as usize) };
            cluster = unsafe { (*pcd).cluster };
            fsindex = unsafe { (*pcd).fsindex };
            let _ = read_dir_entry(port, slot, cluster, fsindex, &mut fse);
        } else {
            let _ = read_dir_entry(
                port,
                slot,
                unsafe { (*pcd).cluster },
                unsafe { (*pcd).fsindex },
                pfse_out,
            );
            return RES_SUCCEED;
        }
        if unsafe { *p } == 0 {
            break;
        }
    }
    RES_SUCCEED
}


/// `io_stat_t` (40 bytes).
#[repr(C)]
#[derive(Clone, Copy)]
struct IoStat {
    mode: u32,
    attr: u32,
    size: u32,
    ctime: [u8; 8],
    atime: [u8; 8],
    mtime: [u8; 8],
    hisize: u32,
}

impl IoStat {
    const fn zeroed() -> Self {
        Self {
            mode: 0,
            attr: 0,
            size: 0,
            ctime: [0; 8],
            atime: [0; 8],
            mtime: [0; 8],
            hisize: 0,
        }
    }
}

const _: () = assert!(core::mem::size_of::<IoStat>() == 40);

/// `io_dirent_t`.
#[repr(C)]
struct IoDirent {
    stat: IoStat,
    name: [u8; 256],
    privdata: *mut c_void,
}

/// Map FsEntry mode bits onto io_stat mode (non-extended build).
fn io_mode_from_fse(mode: u16) -> u32 {
    let mut m = 0u32;
    if mode & ATTR_READABLE != 0 {
        m |= 0x01;
    }
    if mode & ATTR_WRITEABLE != 0 {
        m |= 0x02;
    }
    if mode & ATTR_EXECUTABLE != 0 {
        m |= 0x04;
    }
    if mode & ATTR_PS1 != 0 {
        m |= ATTR_PS1 as u32;
    }
    if mode & ATTR_PDA_EXEC != 0 {
        m |= ATTR_PDA_EXEC as u32;
    }
    if mode & ATTR_DUP_PROHIBIT != 0 {
        m |= ATTR_DUP_PROHIBIT as u32;
    }
    if mode & ATTR_SUBDIR != 0 {
        m |= 0x20;
    } else {
        m |= 0x10;
    }
    m
}

/// `mcman_format2`.
fn format2(port: i32, slot: i32) -> i32 {
    let d = devinfo(port, slot);
    let (cardform, cpc, cpb, blocksize_min, fat_entries) = (
        d.cardform,
        d.clusters_per_card as i32,
        d.clusters_per_block as i32,
        d.blocksize as i32,
        d.fat_entries_per_cluster as i32,
    );
    let version = d.version;
    if cardform < 0 {
        let d = devinfo(port, slot);
        for i in 0..32 {
            d.bad_block_list[i] = -1;
        }
        let d = devinfo(port, slot);
        d.rootdir_cluster = 0;
        d.rootdir_cluster2 = 0;
    } else if !(cardform > 0
        && (((version[0] as i32 - 48) >= 2) || ((version[2] as i32 - 48) >= 2)))
    {
        let r = report_bad_blocks(port, slot);
        if r != RES_SUCCEED && r != RES_NO_FORMAT {
            return RES_CHANGED_CARD;
        }
    }

    {
        let d = devinfo(port, slot);
        write_superblock_magic(d);
    }
    let mut size = blocksize_min;
    devinfo(port, slot).cardform = -1;
    unsafe {
        *wr_port_ptr() = -1;
        *wr_slot_ptr() = -1;
        *wr_block_ptr() = -1;
        *wr_flag3_ptr() = -10;
    }
    if blocksize_min <= 0 {
        size = 8;
    }
    let mut i = 0i32;
    for _ in 0..size {
        let r = write_cluster(port, slot, i, 1);
        if r == 0 {
            return RES_NO_FORMAT;
        }
        if r != 1 {
            return -40;
        }
        i += 1;
    }
    let mut fat_length = (((cpc << 2) - 1) / MC_CLUSTER_SIZE) + 1;
    let mut ifc_length = (((fat_length << 2) - 1) / MC_CLUSTER_SIZE) + 1;
    if !(ifc_length <= 32) {
        ifc_length = 32;
        fat_length = fat_entries << 5;
    }

    if ifc_length > 0 {
        let mut j = 0i32;
        loop {
            if (i as u32) >= (cpc as u32) {
                return RES_NO_FORMAT;
            }
            loop {
                if write_cluster(port, slot, i, 1) != 0 {
                    break;
                }
                i += 1;
                if (i as u32) >= (cpc as u32) {
                    break;
                }
            }
            if (i as u32) >= (cpc as u32) {
                return RES_NO_FORMAT;
            }
            devinfo(port, slot).ifc_list[j as usize] = i as u32;
            j += 1;
            i += 1;
            if j >= ifc_length {
                break;
            }
        }
    }

    if fat_length > 0 {
        let mut j = 0i32;
        let mut mce: *mut CacheEntry = core::ptr::null_mut();
        loop {
            let ifc_index = j / nz32(fat_entries);
            let indirect_offset = j % nz32(fat_entries);
            if indirect_offset == 0 {
                let ifc = devinfo(port, slot).ifc_list[ifc_index as usize] as i32;
                if read_cluster(port, slot, ifc, &mut mce) != RES_SUCCEED {
                    return -42;
                }
                unsafe { (*mce).wr_flag = 1 };
            }
            if (i as u32) >= (cpc as u32) {
                return RES_NO_FORMAT;
            }
            loop {
                let r = write_cluster(port, slot, i, 1);
                if r == 1 {
                    break;
                }
                if r < 0 {
                    return -43;
                }
                i += 1;
                if (i as u32) >= (cpc as u32) {
                    break;
                }
            }
            if (i as u32) >= (cpc as u32) {
                return RES_NO_FORMAT;
            }
            j += 1;
            let fc = unsafe { (*mce).cl_data } as *mut i32;
            unsafe { *fc.add(indirect_offset as usize) = i };
            i += 1;
            if j >= fat_length {
                break;
            }
        }
    }
    let alloc_offset = i;
    {
        let d = devinfo(port, slot);
        d.backup_block1 = 0;
        d.backup_block2 = 0;
    }
    i = (cpc / nz32(cpb)) - 1;
    while i > 0 {
        let r = write_cluster(port, slot, cpb * i, 1);
        if r < 0 {
            return -44;
        }
        let d = devinfo(port, slot);
        if r != 0 && d.backup_block1 == 0 {
            d.backup_block1 = i as u32;
        } else if r != 0 && d.backup_block2 == 0 {
            d.backup_block2 = i as u32;
            break;
        }
        i -= 1;
    }
    let backup2 = devinfo(port, slot).backup_block2 as i32;
    if mc_erase_block(
        port,
        slot,
        backup2,
        core::ptr::null_mut(),
        core::ptr::null_mut(),
    ) != RES_SUCCEED
    {
        return -45;
    }

    let alloc_cap = allocatable_clusters(cpc as u32);
    let mut j = alloc_offset;
    let mut z = 0i32;
    if (j as u32) < (i * cpb) as u32 {
        loop {
            let r = write_cluster(port, slot, j, 0);
            let fat_entry: i32;
            if r == 1 {
                if z == 0 {
                    let d = devinfo(port, slot);
                    d.alloc_offset = j as u32;
                    d.rootdir_cluster = 0;
                    fat_entry = -1;
                } else {
                    fat_entry = !0x8000_0000u32 as i32;
                }
                z += 1;
                if z == alloc_cap {
                    let d = devinfo(port, slot);
                    d.max_allocatable_clusters =
                        (j as u32).wrapping_sub(d.alloc_offset) + 1;
                }
            } else {
                if r != 0 {
                    return -45;
                }
                fat_entry = -3;
            }
            let ao = devinfo(port, slot).alloc_offset as i32;
            if set_fat_entry(port, slot, j - ao, fat_entry) != RES_SUCCEED {
                return -46;
            }
            j += 1;
            if !((j as u32) < (i * cpb) as u32) {
                break;
            }
        }
    }
    let d = devinfo(port, slot);
    d.alloc_end = ((i * cpb) as u32).wrapping_sub(d.alloc_offset);
    if d.max_allocatable_clusters == 0 {
        d.max_allocatable_clusters = (i * cpb) as u32;
    }
    if (z as u32) < (cpb as u32) {
        return RES_NO_FORMAT;
    }
    // Write the superblock (384 bytes) into cluster 0.
    {
        let mut mce: *mut CacheEntry = core::ptr::null_mut();
        if read_cluster(port, slot, 0, &mut mce) != RES_SUCCEED {
            return -48;
        }
        unsafe {
            (*mce).wr_flag = 1;
            let d = devinfo(port, slot);
            core::ptr::copy_nonoverlapping(
                d as *const DevInfo as *const u8,
                (*mce).cl_data,
                384,
            );
        }
    }
    {
        let d = devinfo(port, slot);
        d.unknown1 = 0;
        d.unknown2 = 0;
        d.unknown5 = -1;
        d.rootdir_cluster2 = d.rootdir_cluster;
    }
    if create_direntry(port, slot, 0, 0, 0, core::ptr::null()) != RES_SUCCEED {
        return -49;
    }
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    devinfo(port, slot).cardform = 1;
    RES_SUCCEED
}

/// `mcman_dread2`.
fn dread2(fd: i32, dirent: *mut IoDirent) -> i32 {
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).position } >= unsafe { (*fh).filesize } {
        return RES_SUCCEED;
    }
    loop {
        let (port, slot, freeclink, mut position, filesize) = unsafe {
            (
                (*fh).port as i32,
                (*fh).slot as i32,
                (*fh).freeclink,
                (*fh).position,
                (*fh).filesize,
            )
        };
        let mut fse: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, freeclink, position, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
        if unsafe { (*fse).mode } & ATTR_EXISTS != 0 {
            mem_zero(dirent as *mut u8, core::mem::size_of::<IoDirent>());
            unsafe {
                let name_dst = core::ptr::addr_of_mut!((*dirent).name) as *mut u8;
                core::ptr::copy_nonoverlapping(
                    (*fse).name.as_ptr(),
                    name_dst,
                    32,
                );
                *name_dst.add(32) = 0;
                (*dirent).stat.mode = io_mode_from_fse((*fse).mode);
                (*dirent).stat.attr = (*fse).attr;
                (*dirent).stat.size = (*fse).length;
                core::ptr::copy_nonoverlapping(
                    &(*fse).created as *const McDateTime as *const u8,
                    (*dirent).stat.ctime.as_mut_ptr(),
                    8,
                );
                core::ptr::copy_nonoverlapping(
                    &(*fse).modified as *const McDateTime as *const u8,
                    (*dirent).stat.mtime.as_mut_ptr(),
                    8,
                );
                (*fh).position = position + 1;
            }
            return 1;
        }
        unsafe { (*fh).position = position + 1 };
        position += 1;
        if position >= filesize {
            return RES_SUCCEED;
        }
    }
}

/// `mcman_getstat2`.
fn getstat2(port: i32, slot: i32, filename: *const u8, stat: *mut IoStat) -> i32 {
    let mut fse: *mut FsEntry = core::ptr::null_mut();
    let r = cache_dir_entry(port, slot, filename, None, &mut fse, 1);
    if r != RES_SUCCEED {
        return r;
    }
    mem_zero(stat as *mut u8, core::mem::size_of::<IoStat>());
    unsafe {
        (*stat).mode = io_mode_from_fse((*fse).mode);
        (*stat).attr = (*fse).attr;
        if (*fse).mode & ATTR_SUBDIR == 0 {
            (*stat).size = (*fse).length;
        }
        core::ptr::copy_nonoverlapping(
            &(*fse).created as *const McDateTime as *const u8,
            (*stat).ctime.as_mut_ptr(),
            8,
        );
        core::ptr::copy_nonoverlapping(
            &(*fse).modified as *const McDateTime as *const u8,
            (*stat).mtime.as_mut_ptr(),
            8,
        );
    }
    RES_SUCCEED
}

/// `mcman_setinfo2`.
fn setinfo2(
    port: i32,
    slot: i32,
    filename: *const u8,
    info: *const TblGetDir,
    mut flags: i32,
) -> i32 {
    let mut dir_info = CacheDir::zeroed();
    let mut fse: *mut FsEntry = core::ptr::null_mut();
    let r = cache_dir_entry(port, slot, filename, Some(&mut dir_info), &mut fse, 1);
    if r != RES_SUCCEED {
        return r;
    }
    if flags & ATTR_FILE as i32 != 0 {
        unsafe {
            let en = (*info).entry_name.as_ptr();
            if cstr_cmp(en, b".\0".as_ptr()) == 0 || cstr_cmp(en, b"..\0".as_ptr()) == 0 {
                return RES_NO_ENTRY;
            }
            if (*info).entry_name[0] == 0 {
                return RES_NO_ENTRY;
            }
        }
        if chrpos(unsafe { (*info).entry_name.as_ptr() }, b'/') >= 0 {
            return RES_NO_ENTRY;
        }
        if dir_info.fsindex < 2 {
            return RES_NO_ENTRY;
        }
        let mut rfse: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, dir_info.cluster, 0, &mut rfse);
        if r != RES_SUCCEED {
            return r;
        }
        let (cl, de) = unsafe { ((*rfse).cluster, (*rfse).dir_entry) };
        let r = read_dir_entry(port, slot, cl, de, &mut rfse);
        if r != RES_SUCCEED {
            return r;
        }
        let mut mfe = unsafe { *rfse };
        let rr = get_dir_info(
            port,
            slot,
            &mut mfe as *mut FsEntry,
            unsafe { (*info).entry_name.as_ptr() },
            None,
            1,
        );
        if rr != 1 {
            if rr < 2 {
                if rr == 0 {
                    return RES_NO_ENTRY;
                }
                return rr;
            } else if rr != 2 {
                return rr;
            }
            return RES_DENIED_PERMIT;
        }
    }
    let r = read_dir_entry(port, slot, dir_info.cluster, dir_info.fsindex, &mut fse);
    if r != RES_SUCCEED {
        return r;
    }
    first_cache_wr_off();
    let ps1flag = ps1_card_flag();
    unsafe {
        if flags == 0xFEED {
            (*fse).mode = (*info).attr_file;
            flags = ATTR_READABLE as i32 | ATTR_WRITEABLE as i32;
        }
        if flags & ATTR_DUP_PROHIBIT as i32 != 0 {
            (*fse).attr = (*info).reserve2;
        }
        if flags & ATTR_EXECUTABLE as i32 != 0 {
            let fmode: u16 = if ps1flag { 0x7fcf } else { 0x180f };
            (*fse).mode = ((*fse).mode & !fmode) | ((*info).attr_file & fmode);
        }
        if flags & FILE_CREATE_FILE != 0 {
            let fmode: u16 = if ps1flag { 0x380f } else { 0x180f };
            (*fse).mode = ((*fse).mode & !fmode) | ((*info).attr_file & fmode);
        }
        if flags & ATTR_READABLE as i32 != 0 {
            (*fse).created = (*info).create;
        }
        if flags & ATTR_WRITEABLE as i32 != 0 {
            (*fse).modified = (*info).modify;
        }
        if flags & ATTR_FILE as i32 != 0 {
            core::ptr::copy_nonoverlapping(
                (*info).entry_name.as_ptr(),
                (*fse).name.as_mut_ptr(),
                32,
            );
            (*fse).name[31] = 0;
        }
    }
    RES_SUCCEED
}

/// `mcman_read2`.
fn read2(fd: i32, buffer: *mut u8, mut nbyte: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let cluster_size = devinfo(port, slot).cluster_size as i32;
    let (position, filesize) = unsafe { ((*fh).position, (*fh).filesize) };
    if position >= filesize {
        return 0;
    }
    let mut temp = filesize - position;
    if nbyte > temp {
        nbyte = temp;
    }
    let mut rpos = 0i32;
    if nbyte > 0 {
        loop {
            let pos = unsafe { (*fh).position };
            let offset = pos % nz32(cluster_size);
            temp = cluster_size - offset;
            let size = if temp < nbyte { temp } else { nbyte };
            let r = fat_rseek(fd);
            if r <= 0 {
                return r;
            }
            let mut mce: *mut CacheEntry = core::ptr::null_mut();
            let r = read_cluster(port, slot, r, &mut mce);
            if r != RES_SUCCEED {
                return r;
            }
            unsafe {
                core::ptr::copy_nonoverlapping(
                    (*mce).cl_data.add(offset as usize),
                    buffer.add(rpos as usize),
                    size as usize,
                );
                (*mce).rd_flag = 1;
                (*fh).position += size;
            }
            rpos += size;
            nbyte -= size;
            if nbyte == 0 {
                break;
            }
        }
    }
    rpos
}

/// `mcman_write2`.
fn write2(fd: i32, buffer: *const u8, mut nbyte: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let cluster_size = devinfo(port, slot).cluster_size as i32;
    if nbyte != 0 && unsafe { (*fh).unknown2 } == 0 {
        unsafe { (*fh).unknown2 = 1 };
        let r = close2(fd);
        if r != RES_SUCCEED {
            return r;
        }
        let r = flush_cache(port, slot);
        if r != RES_SUCCEED {
            return r;
        }
    }
    let mut wpos = 0i32;
    if nbyte != 0 {
        loop {
            let mut r = fat_rseek(fd);
            if r == RES_FULL_DEVICE {
                let r2 = fat_wseek(fd);
                if r2 == r {
                    return RES_FULL_DEVICE;
                }
                if r2 != RES_SUCCEED {
                    return r2;
                }
                r = fat_rseek(fd);
            } else if r < 0 {
                return r;
            }
            let mut mce: *mut CacheEntry = core::ptr::null_mut();
            let r = read_cluster(port, slot, r, &mut mce);
            if r != RES_SUCCEED {
                return r;
            }
            unsafe { (*mce).rd_flag = 1 };
            let pos = unsafe { (*fh).position };
            let offset = pos % nz32(cluster_size);
            let avail = cluster_size - offset;
            let size = if avail < nbyte { avail } else { nbyte };
            unsafe {
                core::ptr::copy_nonoverlapping(
                    buffer.add(wpos as usize),
                    (*mce).cl_data.add(offset as usize),
                    size as usize,
                );
                (*mce).wr_flag = 1;
                (*fh).position += size;
            }
            let r_end = pos + size;
            let fsize = unsafe { (*fh).filesize };
            unsafe { (*fh).filesize = if (r_end as u32) < (fsize as u32) { fsize } else { r_end } };
            nbyte -= size;
            wpos += size;
            if nbyte == 0 {
                break;
            }
        }
    }
    let r = close2(fd);
    if r != RES_SUCCEED {
        return r;
    }
    wpos
}

/// `mcman_close2`.
fn close2(fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, cluster, fsindex, unknown2, freeclink, filesize, parent_cluster, parent_fsindex) =
        unsafe {
            (
                (*fh).port as i32,
                (*fh).slot as i32,
                (*fh).cluster,
                (*fh).fsindex,
                (*fh).unknown2,
                (*fh).freeclink,
                (*fh).filesize,
                (*fh).parent_cluster,
                (*fh).parent_fsindex,
            )
        };
    let mut fse1: *mut FsEntry = core::ptr::null_mut();
    let r = read_dir_entry(port, slot, cluster, fsindex, &mut fse1);
    if r != RES_SUCCEED {
        return -31;
    }
    unsafe {
        if unknown2 == 0 {
            (*fse1).mode |= ATTR_CLOSED;
        } else {
            (*fse1).mode &= 0xff7f;
        }
        get_mcrtime(core::ptr::addr_of_mut!((*fse1).modified));
        (*fse1).cluster = freeclink;
        (*fse1).length = filesize as u32;
    }
    first_cache_wr_off();
    let modtime = unsafe { (*fse1).modified };
    unsafe {
        let p = core::ptr::addr_of_mut!(FS_MOD_TIME);
        *p = modtime;
    }
    let mut fse2: *mut FsEntry = core::ptr::null_mut();
    let r = read_dir_entry(port, slot, parent_cluster, parent_fsindex, &mut fse2);
    if r != RES_SUCCEED {
        return r;
    }
    unsafe { (*fse2).modified = modtime };
    first_cache_wr_off();
    RES_SUCCEED
}

/// `mcman_open2`.
fn open2(port: i32, slot: i32, filename: *const u8, mut flags: i32) -> i32 {
    if flags & FILE_CREATE_FILE != 0 {
        flags |= ATTR_WRITEABLE as i32;
    }
    if unsafe { *filename } == 0 {
        return RES_NO_ENTRY;
    }
    let mut fd = 0usize;
    loop {
        if unsafe { (*fhandle(fd)).status } == 0 {
            break;
        }
        fd += 1;
        if fd >= MAX_FD_HANDLES {
            return RES_UP_LIMIT_HANDLE;
        }
    }
    let fh = fhandle(fd);
    unsafe { *fh = FHandle::zeroed() };
    let d = devinfo(port, slot);
    let cluster_size = d.cluster_size as i32;
    let mut cache_dir = CacheDir::zeroed();
    cache_dir.maxent = if flags & (FILE_CREATE_FILE | FILE_CREATE_DIR) == 0 {
        -1
    } else {
        0
    };
    let mut fse1: *mut FsEntry = core::ptr::null_mut();
    let mut r = cache_dir_entry(port, slot, filename, Some(&mut cache_dir), &mut fse1, 1);
    if r < 0 {
        return r;
    }
    if !fse1.is_null() {
        copy_fs_entry(dircache_at(1), fse1);
        if flags == 0 && unsafe { (*fse1).mode } & ATTR_EXISTS == 0 {
            r = 1;
        }
    }
    if r == 2 {
        return RES_NO_ENTRY;
    }
    if r == 3 {
        return RES_DENIED_PERMIT;
    }
    if r == 0 && flags & FILE_CREATE_DIR != 0 {
        return RES_NO_ENTRY;
    }
    if r == 1 && flags & (FILE_CREATE_FILE | FILE_CREATE_DIR) == 0 {
        return RES_NO_ENTRY;
    }
    let rdflag = (flags & ATTR_READABLE as i32) as u8;
    let wrflag = (flags & ATTR_WRITEABLE as i32) as u8;
    unsafe {
        (*fh).freeclink = -1;
        (*fh).clink = -1;
        (*fh).clust_offset = 0;
        (*fh).filesize = 0;
        (*fh).position = 0;
        (*fh).port = port as u16;
        (*fh).slot = slot as u16;
        (*fh).unknown2 = 0;
        (*fh).rdflag = rdflag;
        (*fh).wrflag = wrflag;
        (*fh).unknown1 = 0;
        (*fh).cluster = cache_dir.cluster;
        (*fh).fsindex = cache_dir.fsindex;
    }
    let ps1flag = ps1_card_flag();
    if r == 0 {
        let dc1_mode = unsafe { (*dircache_at(1)).mode };
        if wrflag != 0 && dc1_mode & ATTR_WRITEABLE == 0 {
            return RES_DENIED_PERMIT;
        }
        if !ps1flag && flags & ATTR_READABLE as i32 != 0 && dc1_mode & ATTR_READABLE == 0 {
            return RES_DENIED_PERMIT;
        }
        let mut fse2: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, cache_dir.cluster, 0, &mut fse2);
        if r != RES_SUCCEED {
            return r;
        }
        unsafe {
            (*fh).parent_cluster = (*fse2).cluster;
            (*fh).parent_fsindex = (*fse2).dir_entry;
        }
        if dc1_mode & ATTR_SUBDIR != 0 {
            if dc1_mode & ATTR_READABLE == 0 {
                return RES_DENIED_PERMIT;
            }
            let dc1 = unsafe { *dircache_at(1) };
            unsafe {
                (*fh).freeclink = dc1.cluster;
                (*fh).rdflag = 0;
                (*fh).wrflag = 0;
                (*fh).unknown1 = 0;
                (*fh).drdflag = 1;
                (*fh).status = 1;
                (*fh).filesize = dc1.length as i32;
                (*fh).clink = (*fh).freeclink;
            }
            return fd as i32;
        }
        if flags & ATTR_WRITEABLE as i32 != 0 {
            for i in 0..MAX_FD_HANDLES {
                let fh2 = fhandle(i);
                unsafe {
                    if (*fh2).status == 0
                        || (*fh2).port as i32 != port
                        || (*fh2).slot as i32 != slot
                        || (*fh2).cluster != cache_dir.cluster
                        || (*fh2).fsindex != cache_dir.fsindex
                    {
                        continue;
                    }
                    if (*fh2).wrflag != 0 {
                        return RES_DENIED_PERMIT;
                    }
                }
            }
        }
        if flags & FILE_CREATE_FILE != 0 {
            let r = set_dir_entry_state(port, slot, cache_dir.cluster, cache_dir.fsindex, 0);
            let _ = flush_cache(port, slot);
            if r != RES_SUCCEED {
                return -43;
            }
            if cache_dir.fsindex < cache_dir.maxent {
                cache_dir.maxent = cache_dir.fsindex;
            }
        } else {
            let dc1 = unsafe { *dircache_at(1) };
            unsafe {
                (*fh).freeclink = dc1.cluster;
                (*fh).filesize = dc1.length as i32;
                (*fh).clink = (*fh).freeclink;
                (*fh).rdflag = if (*fh).rdflag != 0 {
                    (dc1.mode as u8) & ATTR_READABLE as u8
                } else {
                    0
                };
                (*fh).wrflag = if (*fh).wrflag != 0 {
                    ((dc1.mode >> 1) & ATTR_READABLE) as u8
                } else {
                    0
                };
                (*fh).status = 1;
            }
            return fd as i32;
        }
    } else {
        unsafe {
            (*fh).parent_cluster = cache_dir.cluster;
            (*fh).parent_fsindex = cache_dir.fsindex;
        }
    }

    // Create a new entry in the parent directory.
    let (parent_cluster, parent_fsindex) =
        unsafe { ((*fh).parent_cluster, (*fh).parent_fsindex) };
    {
        let mut fse1b: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, parent_cluster, parent_fsindex, &mut fse1b);
        if r != RES_SUCCEED {
            return r;
        }
        copy_fs_entry(dircache_at(2), fse1b);
    }
    let mut i = -1i32;
    {
        let dc2_length = unsafe { (*dircache_at(2)).length as i32 };
        if dc2_length == cache_dir.maxent {
            let per = cluster_size >> 9;
            let fsindex = dc2_length / nz32(per);
            let fsoffset = dc2_length % nz32(per);
            if fsoffset == 0 {
                let dc2_cluster = unsafe { (*dircache_at(2)).cluster };
                let mut fat_index = dc2_cluster;
                i = fsindex;
                if dc2_cluster == 0 && i >= 2 {
                    if get_fat_index(port, slot, i - 1) >= 0 {
                        fat_index = get_fat_index(port, slot, i - 1);
                        i = 1;
                    }
                }
                i -= 1;
                if i != -1 {
                    loop {
                        let mut fat_entry = 0i32;
                        let r = get_fat_entry(port, slot, fat_index, &mut fat_entry);
                        if r != RES_SUCCEED {
                            return r;
                        }
                        if fat_entry >= -1 {
                            let nr = find_free2(port, slot, 1);
                            if nr < 0 {
                                return nr;
                            }
                            fat_entry = nr;
                            let mce = first_cache_entry();
                            fat_entry |= -2147483648i32;
                            let r = set_fat_entry(port, slot, fat_index, fat_entry);
                            if r != RES_SUCCEED {
                                return r;
                            }
                            add_cache_entry(mce);
                        }
                        i -= 1;
                        fat_index = fat_entry & !0x8000_0000u32 as i32;
                        if i == -1 {
                            break;
                        }
                    }
                }
            }
            let r = flush_cache(port, slot);
            if r != RES_SUCCEED {
                return r;
            }
            i = -1;
            unsafe { (*dircache_at(2)).length += 1 };
        }
    }
    let mut pos = 0i32;
    loop {
        let p = unsafe { filename.add((i + 1) as usize) };
        pos = i + 1;
        let rp = chrpos(p, b'/');
        if rp < 0 {
            break;
        }
        i = pos + rp;
    }
    let p_name = unsafe { filename.add(pos as usize) };
    let mut mcfree = 0i32;
    if flags & FILE_CREATE_DIR != 0 {
        let r = find_free2(port, slot, 1);
        if r < 0 {
            return r;
        }
        mcfree = r;
    }
    let mce_saved = first_cache_entry();
    unsafe { get_mcrtime(core::ptr::addr_of_mut!((*dircache_at(2)).modified)) };
    let mut fse2: *mut FsEntry = core::ptr::null_mut();
    let dc2_cluster = unsafe { (*dircache_at(2)).cluster };
    let dc2_modified = unsafe { (*dircache_at(2)).modified };
    let r = read_dir_entry(port, slot, dc2_cluster, cache_dir.maxent, &mut fse2);
    if r != RES_SUCCEED {
        return r;
    }
    mem_zero(fse2 as *mut u8, 512);
    unsafe {
        cstr_ncopy((*fse2).name.as_mut_ptr(), p_name, 32);
        (*fse2).created = dc2_modified;
        (*fse2).modified = dc2_modified;
    }
    first_cache_wr_off();
    add_cache_entry(mce_saved);
    if !ps1flag {
        flags &= !0x2000i32;
    }
    if flags & FILE_CREATE_DIR != 0 {
        unsafe {
            (*fse2).mode = ((flags & ATTR_HIDDEN as i32) as u16
                | ATTR_READABLE
                | ATTR_WRITEABLE
                | ATTR_EXECUTABLE
                | ATTR_SUBDIR
                | ATTR_0400
                | ATTR_EXISTS)
                | ((flags & (ATTR_PS1 as i32 | ATTR_PDA_EXEC as i32)) as u16);
            (*fse2).length = 2;
            (*fse2).cluster = mcfree;
        }
        let ctime_ptr = unsafe { core::ptr::addr_of!((*fse2).created) };
        let r = create_direntry(port, slot, dc2_cluster, cache_dir.maxent, mcfree, ctime_ptr);
        if r != RES_SUCCEED {
            return -46;
        }
        let mut fse1c: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, parent_cluster, parent_fsindex, &mut fse1c);
        if r != RES_SUCCEED {
            return r;
        }
        copy_fs_entry(fse1c, dircache_at(2));
        first_cache_wr_off();
        let r = flush_cache(port, slot);
        if r != RES_SUCCEED {
            return r;
        }
        return RES_SUCCEED;
    }
    unsafe {
        (*fse2).mode = ((flags & ATTR_HIDDEN as i32) as u16
            | ATTR_READABLE
            | ATTR_WRITEABLE
            | ATTR_EXECUTABLE
            | ATTR_FILE
            | ATTR_0400
            | ATTR_EXISTS)
            | ((flags & (ATTR_PS1 as i32 | ATTR_PDA_EXEC as i32)) as u16);
        (*fse2).cluster = -1;
        (*fh).cluster = dc2_cluster;
        (*fh).status = 1;
        (*fh).fsindex = cache_dir.maxent;
    }
    {
        let mut fse1d: *mut FsEntry = core::ptr::null_mut();
        let r = read_dir_entry(port, slot, parent_cluster, parent_fsindex, &mut fse1d);
        if r != RES_SUCCEED {
            return r;
        }
        copy_fs_entry(fse1d, dircache_at(2));
    }
    first_cache_wr_off();
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    fd as i32
}

/// `mcman_chdir`.
fn chdir2(port: i32, slot: i32, newdir: *const u8, currentdir: *mut u8) -> i32 {
    let mut cache_dir = CacheDir::zeroed();
    cache_dir.maxent = -1;
    let mut fse: *mut FsEntry = core::ptr::null_mut();
    let r = cache_dir_entry(port, slot, newdir, Some(&mut cache_dir), &mut fse, 1);
    if r < 0 {
        return r;
    }
    if ((r - 1) as u32) < 2 {
        return RES_NO_ENTRY;
    }
    {
        let d = devinfo(port, slot);
        d.rootdir_cluster2 = cache_dir.cluster as u32;
        d.unknown1 = cache_dir.fsindex as u32;
    }
    let mut cluster = cache_dir.cluster;
    if name_eq(unsafe { (*fse).name.as_ptr() }, b"..") {
        let r = read_dir_entry(port, slot, cluster, 0, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
    }
    if name_eq(unsafe { (*fse).name.as_ptr() }, b".") {
        let (fcl, fde) = unsafe { ((*fse).cluster, (*fse).dir_entry) };
        let d = devinfo(port, slot);
        d.rootdir_cluster2 = fcl as u32;
        d.unknown1 = fde as u32;
        cluster = fcl;
        let r = read_dir_entry(port, slot, cluster, fde, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
    }
    unsafe { *currentdir = 0 };
    loop {
        if !name_eq(unsafe { (*fse).name.as_ptr() }, b".") {
            let raw_len = name_len(unsafe { (*fse).name.as_ptr() }, 32);
            let len = if raw_len < 32 { raw_len } else { 32 };
            if cstr_len(currentdir) > 0 {
                let mut len2 = cstr_len(currentdir);
                loop {
                    unsafe {
                        *currentdir.add((1 + len2 + len) as usize) =
                            *currentdir.add(len2 as usize);
                    }
                    len2 -= 1;
                    if len2 < 0 {
                        break;
                    }
                }
                unsafe {
                    *currentdir.add(len as usize) = b'/';
                    cstr_ncopy(currentdir, (*fse).name.as_ptr(), len as usize);
                }
            } else {
                unsafe {
                    cstr_ncopy(currentdir, (*fse).name.as_ptr(), 32);
                    *currentdir.add(32) = 0;
                }
            }
            let r = read_dir_entry(port, slot, cluster, 0, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            let (fcl, fde) = unsafe { ((*fse).cluster, (*fse).dir_entry) };
            let r = read_dir_entry(port, slot, fcl, fde, &mut fse);
            if r == RES_SUCCEED {
                continue;
            }
            return r;
        }
        let mut len = cstr_len(currentdir);
        loop {
            unsafe {
                *currentdir.add((1 + len) as usize) = *currentdir.add(len as usize);
            }
            len -= 1;
            if len < 0 {
                break;
            }
        }
        unsafe { *currentdir = b'/' };
        return RES_SUCCEED;
    }
}

/// `mcman_getdir2`.
fn getdir2(
    port: i32,
    slot: i32,
    dirname: *const u8,
    flags: i32,
    maxent: i32,
    info: *mut TblGetDir,
) -> i32 {
    let flags = flags & 0xffff;
    let rootdir = devinfo(port, slot).rootdir_cluster;
    let mut nument = 0i32;
    let mut maxent = maxent;
    if flags == 0 {
        let path = curdir_path_ptr();
        cstr_ncopy(path, dirname, 1023);
        unsafe { *path.add(1023) = 0 };
        let mut pos = -1i32;
        loop {
            let base = unsafe { path.add(1) };
            let r = chrpos(unsafe { base.add(pos as usize) }, b'/');
            if r < 0 {
                break;
            }
            pos += 1 + r;
        }
        if pos <= 0 {
            if pos == 0 {
                unsafe { *path.add(1) = 0 };
            } else {
                unsafe { *path = 0 };
            }
        } else {
            unsafe { *path.add(pos as usize) = 0 };
        }
        unsafe {
            *curdir_name_ptr() =
                dirname.add((pos + 1) as usize);
        }
        let mut fse: *mut FsEntry = core::ptr::null_mut();
        let r = cache_dir_entry(port, slot, path, None, &mut fse, 1);
        if r > 0 {
            return RES_NO_ENTRY;
        }
        if r < 0 {
            return r;
        }
        if unsafe { (*fse).mode } & ATTR_SUBDIR == 0 {
            unsafe { *curdir_cluster_ptr() = -1 };
            return RES_NO_ENTRY;
        }
        unsafe {
            *curdir_cluster_ptr() = (*fse).cluster;
            *curdir_length_ptr() = (*fse).length as i32;
        }
        if unsafe { (*fse).cluster } as u32 == rootdir
            && unsafe { (*fse).dir_entry } == 0
        {
            unsafe { *curdir_maxent_ptr() = 2 };
        } else {
            unsafe { *curdir_maxent_ptr() = 0 };
        }
    } else if unsafe { *curdir_cluster_ptr() } < 0 {
        return RES_NO_ENTRY;
    }

    if maxent != 0 {
        let ps1flag = ps1_card_flag();
        let mut info_ptr = info;
        loop {
            let (cur_max, cur_len, cur_cluster) = unsafe {
                (
                    *curdir_maxent_ptr(),
                    *curdir_length_ptr(),
                    *curdir_cluster_ptr(),
                )
            };
            if cur_max >= cur_len {
                break;
            }
            let mut fse: *mut FsEntry = core::ptr::null_mut();
            let r = read_dir_entry(port, slot, cur_cluster, cur_max, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            unsafe { *curdir_maxent_ptr() = cur_max + 1 };
            let cur_max_after = cur_max + 1;
            let mode = unsafe { (*fse).mode };
            if mode & ATTR_EXISTS == 0 {
                if maxent == 0 {
                    break;
                }
                continue;
            }
            if mode & ATTR_HIDDEN != 0 && !ps1flag {
                if maxent == 0 {
                    break;
                }
                continue;
            }
            let curdirname = unsafe { *curdir_name_ptr() };
            if !check_dir_path(unsafe { (*fse).name.as_ptr() }, curdirname) {
                if maxent == 0 {
                    break;
                }
                continue;
            }
            mem_zero(info_ptr as *mut u8, core::mem::size_of::<TblGetDir>());
            if cur_max_after == 2 {
                let mut f2: *mut FsEntry = core::ptr::null_mut();
                let r = read_dir_entry(port, slot, cur_cluster, 0, &mut f2);
                if r != RES_SUCCEED {
                    return r;
                }
                let (c0, d0) = unsafe { ((*f2).cluster, (*f2).dir_entry) };
                let r = read_dir_entry(port, slot, c0, 0, &mut f2);
                if r != RES_SUCCEED {
                    return r;
                }
                let (c1, d1) = unsafe { ((*f2).cluster, (*f2).dir_entry) };
                let r = read_dir_entry(port, slot, c1, d1, &mut f2);
                if r != RES_SUCCEED {
                    return r;
                }
                fse = f2;
                unsafe {
                    (*info_ptr).entry_name[0] = b'.';
                    (*info_ptr).entry_name[1] = b'.';
                    (*info_ptr).entry_name[2] = 0;
                }
            } else if cur_max_after == 1 {
                let mut f2: *mut FsEntry = core::ptr::null_mut();
                let r = read_dir_entry(port, slot, cur_cluster, 0, &mut f2);
                if r != RES_SUCCEED {
                    return r;
                }
                let (c0, d0) = unsafe { ((*f2).cluster, (*f2).dir_entry) };
                let r = read_dir_entry(port, slot, c0, d0, &mut f2);
                if r != RES_SUCCEED {
                    return r;
                }
                fse = f2;
                unsafe {
                    (*info_ptr).entry_name[0] = b'.';
                    (*info_ptr).entry_name[1] = 0;
                }
            } else {
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        (*fse).name.as_ptr(),
                        (*info_ptr).entry_name.as_mut_ptr(),
                        32,
                    );
                }
            }
            unsafe {
                (*info_ptr).attr_file = (*fse).mode;
                (*info_ptr).reserve1 = (*fse).unused;
                (*info_ptr).create = (*fse).created;
                (*info_ptr).modify = (*fse).modified;
                if (*fse).mode & ATTR_SUBDIR == 0 {
                    (*info_ptr).file_size_byte = (*fse).length;
                }
            }
            nument += 1;
            maxent -= 1;
            info_ptr = unsafe { info_ptr.add(1) };
            if maxent == 0 {
                break;
            }
        }
    }
    nument
}

/// `mcman_delete2`.
fn delete2(port: i32, slot: i32, filename: *const u8, flags: i32) -> i32 {
    let mut cache_dir = CacheDir::zeroed();
    let mut fse1: *mut FsEntry = core::ptr::null_mut();
    let unknown_flag = if (flags as u32) < 1 { 1 } else { 0 };
    let r = cache_dir_entry(port, slot, filename, Some(&mut cache_dir), &mut fse1, unknown_flag);
    if r > 0 {
        return RES_NO_ENTRY;
    }
    if r < 0 {
        return r;
    }
    let ps1flag = ps1_card_flag();
    let (mode, cluster, dir_entry, length) = unsafe {
        (
            (*fse1).mode,
            (*fse1).cluster,
            (*fse1).dir_entry,
            (*fse1).length,
        )
    };
    if flags == 0 {
        if mode & ATTR_EXISTS == 0 {
            return RES_NO_ENTRY;
        }
    } else if mode & ATTR_EXISTS != 0 {
        return RES_NO_ENTRY;
    }
    if !ps1flag && flags == 0 && mode & ATTR_WRITEABLE == 0 {
        return RES_DENIED_PERMIT;
    }
    if cluster == 0 && dir_entry == 0 {
        return RES_NO_ENTRY;
    }
    if flags == 0 && mode & ATTR_SUBDIR != 0 && length > 2 {
        let mut i = 2i32;
        loop {
            let mut fse2: *mut FsEntry = core::ptr::null_mut();
            let r = read_dir_entry(port, slot, cluster, i, &mut fse2);
            if r != RES_SUCCEED {
                return r;
            }
            if unsafe { (*fse2).mode } & ATTR_EXISTS != 0 {
                return RES_NOT_EMPTY;
            }
            i += 1;
            if (i as u32) >= length {
                break;
            }
        }
    }
    let r = set_dir_entry_state(port, slot, cache_dir.cluster, cache_dir.fsindex, flags);
    if r != RES_SUCCEED {
        return r;
    }
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    RES_SUCCEED
}

/// `mcman_unformat2`.
fn unformat2(port: i32, slot: i32) -> i32 {
    let d = devinfo(port, slot);
    let (pagesize, blocksize, cpc, cpb, cardform, cardflags, bad_list) = (
        d.pagesize as i32,
        d.blocksize as i32,
        d.clusters_per_card as i32,
        d.clusters_per_block as i32,
        d.cardform,
        d.cardflags,
        d.bad_block_list,
    );
    let pageword_cnt = pagesize >> 2;
    let blocks_on_card = if cpb == 0 { 0 } else { cpc / nz32(cpb) };
    let mut erase_value: u32 = 0xffff_ffff;
    if cardflags & CF_ERASE_ZEROES == 0 {
        erase_value = 0;
    }
    let pagebuf = pagebuf_ptr();
    let eccdata = ecc_data_ptr();
    for i in 0..pageword_cnt {
        unsafe { *(pagebuf.add((i * 4) as usize) as *mut u32) = erase_value };
    }
    for i in 0..128 {
        unsafe { *(eccdata.add((i * 4) as usize) as *mut u32) = erase_value };
    }
    let erase_byte = (erase_value & 0xff) as u8;
    let mut i = 1i32;
    if i < blocks_on_card {
        loop {
            let page = i * blocksize;
            let mut j = -1i32;
            if cardform > 0 {
                j = 16;
                let mut jj = 0i32;
                loop {
                    if bad_list[jj as usize] <= 0 {
                        j = 16;
                        break;
                    }
                    if bad_list[jj as usize] == i {
                        j = 16;
                        break;
                    }
                    jj += 1;
                    if jj >= 16 {
                        break;
                    }
                }
            } else {
                let mut err_cnt = 0i32;
                j = -1;
                let mut z = 0i32;
                if blocksize > 0 {
                    loop {
                        let r = read_page_corr(port, slot, page + z, pagebuf);
                        if r == RES_NO_FORMAT {
                            j = -2;
                            break;
                        }
                        if r != RES_SUCCEED {
                            return -42;
                        }
                        if cardflags & CF_USE_ECC == 0 {
                            for l in 0..pagesize {
                                if unsafe { *pagebuf.add(l as usize) } != erase_byte {
                                    err_cnt += 1;
                                }
                                if (err_cnt as u32) >= ((cpb as u32) << 6) {
                                    j = 16;
                                    break;
                                }
                            }
                            if j != -1 {
                                break;
                            }
                        }
                        z += 1;
                        if z >= blocksize {
                            break;
                        }
                    }
                }
            }
            if cardflags & CF_USE_ECC != 0 && j == -1 {
                j = 16;
            }
            if j == 16 {
                let r = mc_erase_block(
                    port,
                    slot,
                    i,
                    core::ptr::null_mut(),
                    core::ptr::null_mut(),
                );
                if r != RES_SUCCEED {
                    return -43;
                }
            } else {
                for l in 0..pageword_cnt {
                    unsafe { *(pagebuf.add((l * 4) as usize) as *mut u32) = erase_value };
                }
                if blocksize > 0 {
                    let mut z = 0i32;
                    loop {
                        let r = mc_write_page(port, slot, page + z, pagebuf, eccdata);
                        if r != RES_SUCCEED {
                            return -44;
                        }
                        z += 1;
                        if z >= blocksize {
                            break;
                        }
                    }
                }
            }
            i += 1;
            if i >= blocks_on_card {
                break;
            }
        }
    }
    let r = mc_erase_block(
        port,
        slot,
        0,
        core::ptr::null_mut(),
        core::ptr::null_mut(),
    );
    if r != RES_SUCCEED {
        return -45;
    }
    RES_SUCCEED
}


/// PS1 dirty-page bit for a directory index (upstream marks the
/// first cache entry with `1 << ((idx+1) & 7 ...)` arithmetic).
fn ps1_cache_bit(idx: i32) -> i32 {
    let mut temp = if idx + 1 < 0 { idx + 8 } else { idx + 1 };
    temp &= !7;
    temp = (idx + 1) - temp;
    if temp < 0 {
        0
    } else {
        temp
    }
}

fn ps1_mark_dirty(mce: *mut CacheEntry, idx: i32) {
    unsafe { (*mce).wr_flag |= 1 << ps1_cache_bit(idx) };
}

/// `mcman_getPS1direntry`.
fn get_ps1_dir_entry(
    port: i32,
    slot: i32,
    filename: *const u8,
    out: *mut *mut FsEntryPs1,
    flag: i32,
) -> i32 {
    let mut p = filename;
    if unsafe { *p } == b'/' {
        p = unsafe { p.add(1) };
    }
    for i in 0..15 {
        let r = read_dir_entry_ps1(port, slot, i, out);
        if r != RES_SUCCEED {
            return r;
        }
        let want = if flag != 0 { 0x51 } else { 0xa1 };
        if unsafe { (**out).mode } != want {
            continue;
        }
        if cstr_cmp(p, unsafe { (**out).name.as_ptr() }) == 0 {
            return i;
        }
    }
    RES_NO_ENTRY
}

/// `mcman_clearPS1direntry`.
fn clear_ps1_dir_entry(port: i32, slot: i32, cluster_in: i32, flags: i32) -> i32 {
    let mut cluster = cluster_in;
    let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
    let r = read_dir_entry_ps1(port, slot, cluster, &mut fse);
    if r != RES_SUCCEED {
        return r;
    }
    for i in 0..MAX_FD_HANDLES {
        let fh = fhandle(i);
        unsafe {
            if (*fh).status != 0
                && (*fh).port as i32 == port
                && (*fh).slot as i32 == slot
                && (*fh).freeclink == cluster
            {
                return RES_DENIED_PERMIT;
            }
        }
    }
    if flags == 0 {
        if unsafe { (*fse).mode } != 0x51 {
            return RES_NO_ENTRY;
        }
    } else if unsafe { (*fse).mode } != 0xa1 {
        return RES_NO_ENTRY;
    }
    'chain: loop {
        let mce = first_cache_entry();
        ps1_mark_dirty(mce, cluster);
        unsafe {
            let fmode = (*fse).mode;
            (*fse).mode = if flags == 0 {
                (fmode & 0xf) | 0xa0
            } else {
                (fmode & 0xf) | 0x50
            };
            (*fse).edc = calc_edc(fse as *const u8, 127) as u8;
            if (*fse).linked_block < 0 || (*fse).linked_block >= 15 {
                let r = flush_cache(port, slot);
                if r != RES_SUCCEED {
                    return r;
                }
                return RES_SUCCEED;
            }
            cluster = (*fse).linked_block as i32;
        }
        let r = read_dir_entry_ps1(port, slot, cluster, &mut fse);
        if r != RES_SUCCEED {
            return r;
        }
        if flags == 0 {
            if unsafe { (*fse).mode } & 0xf0 != 0x50 {
                break 'chain;
            }
            continue 'chain;
        }
        if unsafe { (*fse).mode } & 0xf0 != 0xa0 {
            break 'chain;
        }
    }
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    RES_NO_ENTRY
}

/// `mcman_findfree1`.
fn find_free1(port: i32, slot: i32, reserve: i32) -> i32 {
    let mut free = 0i32;
    for i in 0..15 {
        let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
        let r = read_dir_entry_ps1(port, slot, i, &mut fse);
        if r != RES_SUCCEED {
            return -37;
        }
        if unsafe { (*fse).mode } & 0xf0 == 0xa0 {
            if reserve != 0 {
                return i;
            }
            free += 1;
        }
    }
    if reserve != 0 {
        return RES_FULL_DEVICE;
    }
    if free != 0 {
        free
    } else {
        RES_FULL_DEVICE
    }
}

/// `mcman_fatRseekPS1`: returns the absolute page or a negative res.
fn fat_rseek_ps1(fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, position, mut clust) = unsafe {
        (
            (*fh).port as i32,
            (*fh).slot as i32,
            (*fh).position,
            (*fh).freeclink,
        )
    };
    let d = devinfo(port, slot);
    let (cluster_size, pagesize) = (d.cluster_size as i32, d.pagesize as i32);
    let mut numclust = position / nz32(cluster_size) - 1;
    if numclust > -1 {
        loop {
            if clust < 0 {
                return RES_FULL_DEVICE;
            }
            let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
            let r = read_dir_entry_ps1(port, slot, clust, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            clust = unsafe { (*fse).linked_block } as i32;
            numclust -= 1;
            if numclust <= -1 {
                break;
            }
        }
    }
    if clust < 0 {
        return RES_FULL_DEVICE;
    }
    let mut rpos = position % nz32(cluster_size);
    if rpos < 0 {
        rpos += 1023;
    }
    ((clust + 1) << 6) + ((rpos >> 10) * (1024 / nz32(pagesize)))
}

/// `mcman_fatWseekPS1`.
fn fat_wseek_ps1(fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, position, freeclink) = unsafe {
        (
            (*fh).port as i32,
            (*fh).slot as i32,
            (*fh).position,
            (*fh).freeclink,
        )
    };
    let cluster_size = devinfo(port, slot).cluster_size as i32;
    let mut numclust = position / nz32(cluster_size);
    if numclust > 0 {
        let mut clust = freeclink;
        loop {
            let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
            let r = read_dir_entry_ps1(port, slot, clust, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            clust = unsafe { (*fse).linked_block } as i32;
            if clust < 0 {
                let r = fn_c8ca4(port, slot, fd);
                if r < 0 {
                    return r;
                }
                clust = r;
            }
            numclust -= 1;
            if numclust == 0 {
                break;
            }
        }
    }
    flush_cache(port, slot)
}

/// `mcman_FNC8ca4`: allocate/extend a PS1 block chain.
fn fn_c8ca4(port: i32, slot: i32, fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let d = devinfo(port, slot);
    let (cluster_size_raw, pagesize) = (d.cluster_size as i32, d.pagesize as i32);
    let mut cluster_size = if cluster_size_raw < 0 {
        cluster_size_raw + 1023
    } else {
        cluster_size_raw
    };
    cluster_size >>= 10;
    let pages_per_fatclust = 1024 / nz32(pagesize);
    let r0 = find_free1(port, slot, 1);
    if r0 < 0 {
        return r0;
    }
    let mut i = unsafe { (*fh).freeclink };
    let mut mcfree = r0;
    let mut j = -1i32;
    let mut fse1: *mut FsEntryPs1 = core::ptr::null_mut();
    while i >= 0 && i < 15 {
        if mcfree < i {
            if cluster_size > 0 {
                let mut ii = 0i32;
                loop {
                    free_cluster(
                        port,
                        slot,
                        ((mcfree * cluster_size) + ii) * pages_per_fatclust,
                    );
                    let mut mce: *mut CacheEntry = core::ptr::null_mut();
                    let r = read_cluster_ps1(
                        port,
                        slot,
                        ((ii * cluster_size) + ii) * pages_per_fatclust,
                        &mut mce,
                    );
                    if r != RES_SUCCEED {
                        return r;
                    }
                    unsafe {
                        (*mce).wr_flag = 0xff;
                        (*mce).cluster -= (ii - mcfree) * cluster_size;
                    }
                    ii += 1;
                    if ii >= cluster_size {
                        break;
                    }
                }
            }
            let mut fse1p: *mut FsEntryPs1 = core::ptr::null_mut();
            let r = read_dir_entry_ps1(port, slot, i, &mut fse1p);
            if r != RES_SUCCEED {
                return r;
            }
            fse1 = fse1p;
            let mut fse2: *mut FsEntryPs1 = core::ptr::null_mut();
            let r = read_dir_entry_ps1(port, slot, mcfree, &mut fse2);
            if r != RES_SUCCEED {
                return r;
            }
            let mce = first_cache_entry();
            ps1_mark_dirty(mce, mcfree);
            unsafe {
                core::ptr::copy_nonoverlapping(fse1 as *const u8, fse2 as *mut u8, 128);
            }
            if j >= 0 {
                let mut fse3: *mut FsEntryPs1 = core::ptr::null_mut();
                let r = read_dir_entry_ps1(port, slot, j, &mut fse3);
                if r != RES_SUCCEED {
                    return r;
                }
                let mce = first_cache_entry();
                ps1_mark_dirty(mce, j);
                unsafe {
                    (*fse3).linked_block = mcfree as i16;
                    (*fse3).edc = calc_edc(fse3 as *const u8, 127) as u8;
                }
            } else {
                unsafe { (*fh).freeclink = mcfree };
            }
            j = mcfree;
            mcfree = i;
        } else {
            j = i;
            let mut f1: *mut FsEntryPs1 = core::ptr::null_mut();
            let r = read_dir_entry_ps1(port, slot, j, &mut f1);
            if r != RES_SUCCEED {
                return r;
            }
            fse1 = f1;
        }
        i = unsafe { (*fse1).linked_block } as i32;
    }
    let mut fse2: *mut FsEntryPs1 = core::ptr::null_mut();
    let r = read_dir_entry_ps1(port, slot, mcfree, &mut fse2);
    if r != RES_SUCCEED {
        return r;
    }
    let mce = first_cache_entry();
    ps1_mark_dirty(mce, mcfree);
    mem_zero(fse2 as *mut u8, 128);
    unsafe {
        (*fse2).mode = 0x53;
        (*fse2).linked_block = -1;
        (*fse2).edc = calc_edc(fse2 as *const u8, 127) as u8;
    }
    let mut fse3: *mut FsEntryPs1 = core::ptr::null_mut();
    let r = read_dir_entry_ps1(port, slot, j, &mut fse3);
    if r != RES_SUCCEED {
        return r;
    }
    let mce = first_cache_entry();
    ps1_mark_dirty(mce, j);
    unsafe {
        if (*fse3).mode == 0x53 {
            (*fse3).mode = 0x52;
        }
        (*fse3).linked_block = mcfree as i16;
        (*fse3).edc = calc_edc(fse3 as *const u8, 127) as u8;
    }
    mcfree
}

/// `mcman_PS1pagetest`.
fn ps1_page_test(port: i32, slot: i32, page: i32) -> i32 {
    let buf = ps1_pagebuf_ptr();
    for i in 0..32 {
        unsafe { *(buf.add(i * 4) as *mut u32) = 0xffff_ffff };
    }
    let mut r = mc_write_ps1_pda_card(port, slot, page, buf);
    if r != RES_SUCCEED {
        return RES_DENIED_PERMIT;
    }
    r = mc_read_ps1_pda_card(port, slot, page, buf);
    if r != RES_SUCCEED {
        return RES_NOT_EMPTY;
    }
    for i in 0..32 {
        if unsafe { *(buf.add(i * 4) as *const u32) } != 0xffff_ffff {
            return 0;
        }
    }
    for i in 0..32 {
        unsafe { *(buf.add(i * 4) as *mut u32) = 0 };
    }
    r = mc_write_ps1_pda_card(port, slot, page, buf);
    if r != RES_SUCCEED {
        return RES_DENIED_PERMIT;
    }
    r = mc_read_ps1_pda_card(port, slot, page, buf);
    if r != RES_SUCCEED {
        return RES_NOT_EMPTY;
    }
    for i in 0..32 {
        if unsafe { *(buf.add(i * 4) as *const u32) } != 0 {
            return 0;
        }
    }
    1
}

/// `mcman_cachePS1dirs`.
fn cache_ps1_dirs(port: i32, slot: i32) -> i32 {
    let mut fs_t: [*mut FsEntryPs1; 15] = [core::ptr::null_mut(); 15];
    let mut mce_arr: [*mut CacheEntry; 2] = [core::ptr::null_mut(); 2];
    for i in 0..15 {
        let mut f: *mut FsEntryPs1 = core::ptr::null_mut();
        let r = read_dir_entry_ps1(port, slot, i, &mut f);
        if r != RES_SUCCEED {
            return r;
        }
        fs_t[i as usize] = f;
        unsafe { (*f).field_38 = (*f).length };
        if i == 0 {
            mce_arr[0] = first_cache_entry();
        } else if i == 7 {
            mce_arr[1] = first_cache_entry();
        }
    }
    let mut cluster_t = [-1i32; 15];
    for i in 0..15 {
        let mut temp1 = unsafe { (*fs_t[i as usize]).mode } & 0xf0;
        if unsafe { (*fs_t[i as usize]).mode } & 0xf != 1 {
            continue;
        }
        cluster_t[i as usize] = i;
        let mut linked_block = unsafe { (*fs_t[i as usize]).linked_block } as i32;
        while linked_block >= 0 && linked_block < 15 {
            if unsafe { (*fs_t[linked_block as usize]).mode } & 0xf0 != temp1 {
                temp1 = 0;
            }
            if unsafe { (*fs_t[linked_block as usize]).mode } == 0xa0 {
                break;
            }
            if cluster_t[linked_block as usize] != -1 {
                break;
            }
            cluster_t[linked_block as usize] = i;
            linked_block = unsafe { (*fs_t[linked_block as usize]).linked_block } as i32;
        }
        if (linked_block < 0 || linked_block >= 15) && temp1 != 0 {
            continue;
        }
        for j in 0..15 {
            if cluster_t[j as usize] != i {
                continue;
            }
            mem_zero(fs_t[j as usize] as *mut u8, 128);
            unsafe {
                (*fs_t[j as usize]).mode = 0xa0;
                (*fs_t[j as usize]).linked_block = -1;
                (*fs_t[j as usize]).edc =
                    calc_edc(fs_t[j as usize] as *const u8, 127) as u8;
            }
            let index = if j < 7 { 0 } else { 1 };
            ps1_mark_dirty(mce_arr[index], j);
        }
    }
    for i in 0..15 {
        if cluster_t[i as usize] != -1 || unsafe { (*fs_t[i as usize]).mode } == 0xa0 {
            continue;
        }
        mem_zero(fs_t[i as usize] as *mut u8, 128);
        unsafe {
            (*fs_t[i as usize]).mode = 0xa0;
            (*fs_t[i as usize]).linked_block = cluster_t[i as usize] as i16;
            (*fs_t[i as usize]).edc = calc_edc(fs_t[i as usize] as *const u8, 127) as u8;
        }
        let index = if i < 7 { 0 } else { 1 };
        ps1_mark_dirty(mce_arr[index], i);
    }
    RES_SUCCEED
}

/// `mcman_fillPS1backuparea`.
fn fill_ps1_backup_area(port: i32, slot: i32, block: i32) -> i32 {
    let buf = ps1_pagebuf_ptr();
    mem_zero(buf, 128);
    let mut curpage = 16i32;
    let mut i = 0i32;
    loop {
        let bad = devinfo(port, slot).bad_block_list[i as usize];
        if bad == block {
            devinfo(port, slot).bad_block_list[i as usize] = block | 0x0100_0000;
            unsafe {
                *(buf as *mut u32) = (block as u32) | 0x0100_0000;
                *buf.add(127) = calc_edc(buf, 127) as u8;
            }
            let r = mc_write_ps1_pda_card(port, slot, curpage, buf);
            if r != RES_SUCCEED {
                return -43;
            }
        } else if bad < 0 {
            unsafe {
                *(buf as *mut u32) = block as u32;
                *buf.add(127) = calc_edc(buf, 127) as u8;
            }
            let r = mc_write_ps1_pda_card(port, slot, curpage, buf);
            if r != RES_SUCCEED {
                return -43;
            }
            devinfo(port, slot).bad_block_list[i as usize] = block;
            break;
        }
        curpage += 1;
        i += 1;
        if i >= 20 {
            break;
        }
    }
    RES_SUCCEED
}

/// `mcman_setPS1devinfos`.
fn set_ps1_dev_infos(port: i32, slot: i32) -> i32 {
    {
        let d = devinfo(port, slot);
        mem_zero(d as *mut DevInfo as *mut u8, 384);
        let bl = core::ptr::addr_of_mut!((*d).bad_block_list) as *mut u8;
        for i in 0..128 {
            unsafe { *bl.add(i) = 0xff };
        }
        d.pagesize = 128;
        d.blocksize = 128;
        d.pages_per_cluster = 64;
        d.unused = 0xff00;
        d.cluster_size = 8192;
        d.fat_entries_per_cluster = 2048;
        d.clusters_per_card = 16;
        d.clusters_per_block = 0;
        d.cardform = 0;
        d.cardtype = TYPE_PS1;
    }
    let buf = ps1_pagebuf_ptr();
    let r = mc_read_ps1_pda_card(port, slot, 0, buf);
    if r < 0 {
        return -14;
    }
    let out1 = unsafe {
        *(core::hint::black_box(core::ptr::addr_of!(OUTBUFS_PS1)) as *const u8).add(1)
    };
    if out1 != 0 {
        return -15;
    }
    devinfo(port, slot).cardform = -1;
    unsafe {
        if *buf != 0x4d || *buf.add(1) != 0x43 {
            return RES_NO_FORMAT;
        }
    }
    for i in 0..20 {
        let r = mc_read_ps1_pda_card(port, slot, i + 16, buf);
        if r != RES_SUCCEED {
            return -43;
        }
        if unsafe { *buf.add(127) } == calc_edc(buf, 127) as u8 {
            devinfo(port, slot).bad_block_list[i as usize] =
                unsafe { *(buf as *const i32) };
        }
    }
    let r = cache_ps1_dirs(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    devinfo(port, slot).cardform = 1;
    RES_SUCCEED
}

/// `mcman_format1`.
fn format1(port: i32, slot: i32) -> i32 {
    inv_handles(port, slot);
    devinfo(port, slot).cardform = -1;
    for i in 0..56 {
        let r = ps1_page_test(port, slot, i);
        if r == 0 {
            return RES_NO_FORMAT;
        }
        if r != 1 {
            return -41;
        }
    }
    let buf = ps1_pagebuf_ptr();
    mem_zero(buf, 128);
    unsafe {
        *(buf as *mut u32) = 0xa0;
        *(buf.add(4) as *mut u16) = 0xffff;
        *buf.add(127) = calc_edc(buf, 127) as u8;
    }
    for i in 1..15 {
        let r = mc_write_ps1_pda_card(port, slot, i, buf);
        if r != RES_SUCCEED {
            return -42;
        }
    }
    mem_zero(buf, 128);
    unsafe { *(buf as *mut u32) = 0xffff_ffff };
    for i in 0..20 {
        let bad = devinfo(port, slot).bad_block_list[i as usize];
        unsafe {
            *(buf as *mut u32) = bad as u32;
            *buf.add(127) = calc_edc(buf, 127) as u8;
        }
        let r = mc_write_ps1_pda_card(port, slot, i + 16, buf);
        if r != RES_SUCCEED {
            return -43;
        }
    }
    mem_zero(buf, 128);
    unsafe {
        *buf = 0x4d;
        *buf.add(1) = 0x43;
        *buf.add(127) = 0x0e;
    }
    let r = mc_write_ps1_pda_card(port, slot, 0, buf);
    if r != RES_SUCCEED {
        return -44;
    }
    devinfo(port, slot).cardform = 1;
    RES_SUCCEED
}

/// `mcman_open1` (XMCMAN flavour).
fn open1(port: i32, slot: i32, filename: *const u8, mut flags: i32) -> i32 {
    if flags & FILE_CREATE_FILE != 0 {
        flags |= ATTR_WRITEABLE as i32;
    }
    let mut fd = 0usize;
    loop {
        if unsafe { (*fhandle(fd)).status } == 0 {
            break;
        }
        fd += 1;
        if fd >= MAX_FD_HANDLES {
            return RES_UP_LIMIT_HANDLE;
        }
    }
    let fh = fhandle(fd);
    unsafe {
        *fh = FHandle::zeroed();
        (*fh).port = port as u16;
        (*fh).slot = slot as u16;
    }
    let mut p = filename;
    if unsafe { *p } == b'/' {
        p = unsafe { p.add(1) };
    }
    if unsafe { *p } == 0 || (unsafe { *p } == b'.' && unsafe { *p.add(1) } == 0) {
        unsafe {
            (*fh).filesize = 15;
            (*fh).drdflag = 1;
            (*fh).status = 1;
        }
        return fd as i32;
    }
    let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
    let mut r = get_ps1_dir_entry(port, slot, p, &mut fse, 1);
    if !fse.is_null() && unsafe { (*fse).mode } & 0xf0 == 0xa0 {
        r = RES_NO_ENTRY;
    }
    unsafe { (*fh).freeclink = r };
    if r >= 0 && !fse.is_null() {
        unsafe {
            (*fh).filesize = if (*fse).field_7d == 1 {
                (*fse).field_38
            } else {
                (*fse).length
            };
        }
    } else {
        unsafe { (*fh).filesize = 0 };
    }
    unsafe {
        (*fh).rdflag = (flags & ATTR_READABLE as i32) as u8;
        (*fh).wrflag = (flags & ATTR_WRITEABLE as i32) as u8;
        (*fh).unknown1 = 0;
    }
    if flags & FILE_CREATE_FILE == 0 {
        if r < 0 {
            return RES_NO_ENTRY;
        }
        unsafe { (*fh).status = 1 };
        return fd as i32;
    }
    for i in 0..MAX_FD_HANDLES {
        let o = fhandle(i);
        unsafe {
            if (*o).status != 0
                && (*o).port as i32 == port
                && (*o).slot as i32 == slot
                && (*o).freeclink == r
                && (*fh).wrflag != 0
            {
                return RES_DENIED_PERMIT;
            }
        }
    }
    if r >= 0 {
        r = clear_ps1_dir_entry(port, slot, r, 0);
        if r != RES_SUCCEED {
            return r;
        }
    }
    let mut cluster = -1i32;
    for i in 0..15 {
        let mut f: *mut FsEntryPs1 = core::ptr::null_mut();
        let r = read_dir_entry_ps1(port, slot, i, &mut f);
        if r != RES_SUCCEED {
            return r;
        }
        if unsafe { (*f).mode } & 0xf0 == 0xa0 {
            if cluster < 0 {
                cluster = i;
            }
            if unsafe { (*f).mode } != 0xa0 {
                mem_zero(f as *mut u8, 128);
                unsafe {
                    (*f).mode = 0xa0;
                    (*f).linked_block = -1;
                    (*f).edc = calc_edc(f as *const u8, 127) as u8;
                }
                let mce = first_cache_entry();
                ps1_mark_dirty(mce, i);
            }
        }
    }
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    if cluster < 0 {
        return RES_FULL_DEVICE;
    }
    let mut f: *mut FsEntryPs1 = core::ptr::null_mut();
    let r = read_dir_entry_ps1(port, slot, cluster, &mut f);
    if r != RES_SUCCEED {
        return r;
    }
    mem_zero(f as *mut u8, 128);
    unsafe {
        (*f).mode = 0x51;
        (*f).length = 0;
        (*f).linked_block = -1;
        cstr_ncopy((*f).name.as_mut_ptr(), p, 20);
        if flags & ATTR_PDA_EXEC as i32 != 0 {
            (*f).field_7e = 1;
        }
        (*f).edc = calc_edc(f as *const u8, 127) as u8;
        (*fh).freeclink = cluster;
    }
    let mce = first_cache_entry();
    ps1_mark_dirty(mce, cluster);
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    unsafe {
        (*fh).unknown2 = 1;
        (*fh).status = 1;
    }
    fd as i32
}

/// `mcman_read1`.
fn read1(fd: i32, buffer: *mut u8, mut nbyte: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, filesize) = unsafe {
        ((*fh).port as i32, (*fh).slot as i32, (*fh).filesize)
    };
    if unsafe { (*fh).position } >= filesize {
        return 0;
    }
    if (nbyte as u32) >= (filesize - unsafe { (*fh).position }) as u32 {
        nbyte = filesize - unsafe { (*fh).position };
    }
    let mut rpos = 0i32;
    if nbyte != 0 {
        loop {
            let pos = unsafe { (*fh).position };
            let temp = if pos < 0 { pos + 0x3ff } else { pos };
            let offset = pos - (temp & !0x3ff);
            let maxsize = MC_CLUSTER_SIZE - offset;
            let size = if maxsize < nbyte { maxsize } else { nbyte };
            let r = fat_rseek_ps1(fd);
            if r < 0 {
                return r;
            }
            let mut mce: *mut CacheEntry = core::ptr::null_mut();
            let r = read_cluster_ps1(port, slot, r, &mut mce);
            if r != RES_SUCCEED {
                return r;
            }
            unsafe {
                core::ptr::copy_nonoverlapping(
                    (*mce).cl_data.add(offset as usize),
                    buffer.add(rpos as usize),
                    size as usize,
                );
                (*fh).position += size;
            }
            rpos += size;
            nbyte -= size;
            if nbyte == 0 {
                break;
            }
        }
    }
    rpos
}

/// `mcman_write1`.
fn write1(fd: i32, buffer: *const u8, mut nbyte: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    if nbyte != 0 && unsafe { (*fh).unknown2 } == 0 {
        unsafe { (*fh).unknown2 = 1 };
        let r = close1(fd);
        if r != RES_SUCCEED {
            return r;
        }
        let r = flush_cache(port, slot);
        if r != RES_SUCCEED {
            return r;
        }
    }
    let mut wpos = 0i32;
    if nbyte != 0 {
        loop {
            let mut r = fat_rseek_ps1(fd);
            if r == RES_FULL_DEVICE {
                r = fat_wseek_ps1(fd);
                if r == RES_FULL_DEVICE {
                    return r;
                }
                if r != RES_SUCCEED {
                    return r;
                }
                r = fat_rseek_ps1(fd);
            } else if r < 0 {
                return r;
            }
            let mut mce: *mut CacheEntry = core::ptr::null_mut();
            let r = read_cluster_ps1(port, slot, r, &mut mce);
            if r != RES_SUCCEED {
                return r;
            }
            let pos = unsafe { (*fh).position };
            let temp = if pos < 0 { pos + 0x3ff } else { pos };
            let offset = pos - (temp & !0x3ff);
            let maxsize = MC_CLUSTER_SIZE - offset;
            let size = if maxsize < nbyte { maxsize } else { nbyte };
            unsafe {
                core::ptr::copy_nonoverlapping(
                    buffer.add(wpos as usize),
                    (*mce).cl_data.add(offset as usize),
                    size as usize,
                );
                (*mce).wr_flag = 0xff;
                (*fh).position += size;
                if (*fh).position >= (*fh).filesize {
                    (*fh).filesize = (*fh).position;
                }
            }
            nbyte -= size;
            wpos += size;
            if nbyte == 0 {
                break;
            }
        }
    }
    let _ = close1(fd);
    wpos
}

/// `mcman_dread1`.
fn dread1(fd: i32, dirent: *mut IoDirent) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
    if unsafe { (*fh).position } < unsafe { (*fh).filesize } {
        loop {
            let pos = unsafe { (*fh).position };
            let r = read_dir_entry_ps1(port, slot, pos, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            if unsafe { (*fse).mode } == 0x51 {
                break;
            }
            unsafe { (*fh).position += 1 };
            if unsafe { (*fh).position } >= unsafe { (*fh).filesize } {
                break;
            }
        }
    }
    if unsafe { (*fh).position } >= unsafe { (*fh).filesize } {
        return 0;
    }
    unsafe { (*fh).position += 1 };
    mem_zero(dirent as *mut u8, core::mem::size_of::<IoDirent>());
    unsafe {
        cstr_ncopy(
            (*dirent).name.as_mut_ptr(),
            (*fse).name.as_ptr(),
            20,
        );
        (*dirent).name[20] = 0;
        (*dirent).stat.mode = 0x01 | 0x02 | 0x04 | 0x10 | ATTR_DUP_PROHIBIT as u32 | ATTR_PS1 as u32;
        if (*fse).field_7e == 1 {
            (*dirent).stat.mode |= ATTR_PDA_EXEC as u32;
        }
        if (*fse).field_7d == 1 {
            core::ptr::copy_nonoverlapping(
                &(*fse).created as *const McDateTime as *const u8,
                (*dirent).stat.ctime.as_mut_ptr(),
                8,
            );
            core::ptr::copy_nonoverlapping(
                &(*fse).modified as *const McDateTime as *const u8,
                (*dirent).stat.mtime.as_mut_ptr(),
                8,
            );
            (*dirent).stat.size = (*fse).field_38 as u32;
            (*dirent).stat.attr = (*fse).field_28 as u32;
        } else {
            (*dirent).stat.size = (*fse).length as u32;
        }
    }
    1
}

/// `mcman_getstat1`.
fn getstat1(port: i32, slot: i32, filename: *const u8, stat: *mut IoStat) -> i32 {
    let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
    let mut r = get_ps1_dir_entry(port, slot, filename, &mut fse, 1);
    if !fse.is_null() && unsafe { (*fse).mode } & 0xf0 == 0xa0 {
        r = RES_NO_ENTRY;
    }
    if r < 0 {
        return RES_NO_ENTRY;
    }
    mem_zero(stat as *mut u8, core::mem::size_of::<IoStat>());
    unsafe {
        (*stat).mode = 0x01 | 0x02 | 0x04 | 0x10 | ATTR_DUP_PROHIBIT as u32;
        if (*fse).field_7d == 1 {
            if (*fse).field_2c & ATTR_CLOSED != 0 {
                (*stat).mode |= ATTR_CLOSED as u32;
            }
            core::ptr::copy_nonoverlapping(
                &(*fse).created as *const McDateTime as *const u8,
                (*stat).ctime.as_mut_ptr(),
                8,
            );
            core::ptr::copy_nonoverlapping(
                &(*fse).modified as *const McDateTime as *const u8,
                (*stat).mtime.as_mut_ptr(),
                8,
            );
            (*stat).size = (*fse).field_38 as u32;
            (*stat).attr = (*fse).field_28 as u32;
            return RES_SUCCEED;
        }
        (*stat).size = (*fse).length as u32;
    }
    RES_SUCCEED
}

/// `mcman_setinfo1` (XMCMAN flavour).
fn setinfo1(
    port: i32,
    slot: i32,
    filename: *const u8,
    info: *const TblGetDir,
    mut flags: i32,
) -> i32 {
    let mut ret = 0i32;
    if flags & ATTR_FILE as i32 != 0 {
        let mut fse1: *mut FsEntryPs1 = core::ptr::null_mut();
        let r = get_ps1_dir_entry(
            port,
            slot,
            unsafe { (*info).entry_name.as_ptr() },
            &mut fse1,
            1,
        );
        if r < 0 {
            if r != RES_NO_ENTRY {
                ret = r;
            } else {
                let en = unsafe { (*info).entry_name.as_ptr() };
                if cstr_cmp(en, b".\0".as_ptr()) == 0
                    || cstr_cmp(en, b"..\0".as_ptr()) == 0
                    || unsafe { (*info).entry_name[0] } == 0
                {
                    ret = RES_NO_ENTRY;
                }
            }
        }
    }
    let mut fse2: *mut FsEntryPs1 = core::ptr::null_mut();
    let mut r = get_ps1_dir_entry(port, slot, filename, &mut fse2, 1);
    if !fse2.is_null() && unsafe { (*fse2).mode } & 0xf0 == 0 {
        r = RES_NO_ENTRY;
    }
    if r < 0 {
        return r;
    }
    if ret != RES_SUCCEED {
        return RES_NO_ENTRY;
    }
    let mce = first_cache_entry();
    ps1_mark_dirty(mce, r);
    unsafe {
        (*fse2).field_7d = 0;
        (*fse2).field_2c = 0;
    }
    flags &= -12;
    unsafe {
        if flags & ATTR_EXECUTABLE as i32 != 0 {
            (*fse2).field_7e = if (*info).attr_file & ATTR_PDA_EXEC != 0 {
                1
            } else {
                0
            };
        }
        if flags == 0xFEED {
            flags = ATTR_READABLE as i32 | ATTR_WRITEABLE as i32;
        }
        if flags & ATTR_DUP_PROHIBIT as i32 != 0 {
            (*fse2).field_28 = (*info).reserve2 as i32;
        }
        if flags & ATTR_READABLE as i32 != 0 {
            (*fse2).created = (*info).create;
        }
        if flags & ATTR_WRITEABLE as i32 != 0 {
            (*fse2).modified = (*info).modify;
        }
        if flags & ATTR_FILE as i32 != 0 {
            cstr_ncopy((*fse2).name.as_mut_ptr(), (*info).entry_name.as_ptr(), 20);
        }
        (*fse2).field_1e = 0;
    }
    flush_cache(port, slot)
}

/// `mcman_getdir1`.
fn getdir1(
    port: i32,
    slot: i32,
    dirname: *const u8,
    flags: i32,
    mut maxent: i32,
    info: *mut TblGetDir,
) -> i32 {
    let flags = flags & 0xffff;
    let mut count = 0i32;
    if flags == 0 {
        unsafe { *ps1_cur_cluster_ptr() = 0 };
        let mut p = dirname;
        loop {
            let rp = chrpos(p, b'/');
            if rp < 0 {
                break;
            }
            p = unsafe { p.add((rp + 1) as usize) };
        }
        cstr_ncopy(ps1_cur_dir_ptr(), p, 63);
    }
    let mut info_ptr = info;
    if maxent != 0 {
        loop {
            let cur = unsafe { *ps1_cur_cluster_ptr() };
            if cur >= 15 {
                break;
            }
            let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
            let r = read_dir_entry_ps1(port, slot, cur, &mut fse);
            if r != RES_SUCCEED {
                return r;
            }
            unsafe { *ps1_cur_cluster_ptr() = cur + 1 };
            if unsafe { (*fse).mode } != 0x51 {
                continue;
            }
            let curdir = ps1_cur_dir_ptr();
            if !check_dir_path(unsafe { (*fse).name.as_ptr() }, curdir) {
                continue;
            }
            mem_zero(info_ptr as *mut u8, core::mem::size_of::<TblGetDir>());
            unsafe {
                (*info_ptr).attr_file = 0x9417;
                if (*fse).field_7e == 1 {
                    (*info_ptr).attr_file = 0x9c17;
                }
                if (*fse).field_7d == 1 {
                    if (*fse).field_2c & ATTR_CLOSED != 0 {
                        (*info_ptr).attr_file |= ATTR_CLOSED;
                    }
                    (*info_ptr).reserve1 = (*fse).field_2e;
                    (*info_ptr).create = (*fse).created;
                    (*info_ptr).modify = (*fse).modified;
                    (*info_ptr).file_size_byte = (*fse).field_38 as u32;
                    (*info_ptr).reserve2 = (*fse).field_28 as u32;
                } else {
                    (*info_ptr).file_size_byte = (*fse).length as u32;
                }
                cstr_ncopy((*info_ptr).entry_name.as_mut_ptr(), (*fse).name.as_ptr(), 20);
                (*info_ptr).entry_name[20] = 0;
            }
            count += 1;
            info_ptr = unsafe { info_ptr.add(1) };
            maxent -= 1;
            if maxent == 0 {
                break;
            }
        }
    }
    count
}

/// `mcman_delete1`.
fn delete1(port: i32, slot: i32, filename: *const u8, flags: i32) -> i32 {
    let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
    let flag = if (flags as u32) < 1 { 1 } else { 0 };
    let r = get_ps1_dir_entry(port, slot, filename, &mut fse, flag);
    if r < 0 {
        return r;
    }
    clear_ps1_dir_entry(port, slot, r, flags)
}

/// `mcman_close1` (XMCMAN flavour).
fn close1(fd: i32) -> i32 {
    let fh = fhandle(fd as usize);
    let (port, slot, freeclink, filesize) = unsafe {
        (
            (*fh).port as i32,
            (*fh).slot as i32,
            (*fh).freeclink,
            (*fh).filesize,
        )
    };
    let mut fse: *mut FsEntryPs1 = core::ptr::null_mut();
    let r = read_dir_entry_ps1(port, slot, freeclink, &mut fse);
    if r != RES_SUCCEED {
        return -31;
    }
    let mce = first_cache_entry();
    ps1_mark_dirty(mce, freeclink);
    unsafe {
        if filesize == 0 {
            (*fse).length = 0x2000;
        } else {
            let mut temp = (filesize - 1) >> 13;
            temp += 1;
            (*fse).length = temp << 13;
        }
        (*fse).field_7d = 0;
        (*fse).field_2c = 0;
        (*fse).field_38 = 0;
        core::ptr::write_bytes(core::ptr::addr_of_mut!((*fse).created) as *mut u8, 0, 8);
        core::ptr::write_bytes(core::ptr::addr_of_mut!((*fse).modified) as *mut u8, 0, 8);
        (*fse).edc = calc_edc(fse as *const u8, 127) as u8;
    }
    let r = flush_cache(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    RES_SUCCEED
}

/// `mcman_unformat1`.
fn unformat1(port: i32, slot: i32) -> i32 {
    let buf = ps1_pagebuf_ptr();
    mem_zero(buf, 128);
    let mut r = 0i32;
    for i in 0..1024 {
        r = mc_write_ps1_pda_card(port, slot, i, buf);
        if r != RES_SUCCEED {
            return -41;
        }
    }
    r
}

/// `McCheckBlock` body.
fn check_block(port: i32, slot: i32, block: i32) -> i32 {
    let d = devinfo(port, slot);
    let (blocksize, pagesize, cardform, cardflags, bad_list) = (
        d.blocksize as i32,
        d.pagesize as i32,
        d.cardform,
        d.cardflags,
        d.bad_block_list,
    );
    let page = block * blocksize;
    let pageword_cnt = pagesize >> 2;
    let mut ecc_count = pagesize;
    if pagesize < 0 {
        ecc_count += 127;
    }
    ecc_count >>= 7;
    let bad_list_hit = cardform > 0 && {
        let mut hit = false;
        for i in 0..16 {
            if bad_list[i] <= 0 {
                break;
            }
            if bad_list[i] == block {
                hit = true;
                break;
            }
        }
        hit
    };
    let pagebuf = pagebuf_ptr();
    let eccdata = ecc_data_ptr();
    if !bad_list_hit {
        let mut flag_ecc_ok = true;
        'eccscan: {
            for i in 0..blocksize {
                let r = mc_read_page(port, slot, page + i, pagebuf, eccdata);
                if r != RES_SUCCEED {
                    return -45;
                }
                if cardflags & CF_USE_ECC != 0 {
                    let spare = spare_size(port, slot);
                    if spare <= 0 || unsafe { *eccdata.add((spare - 1) as usize) } != 0xff {
                        let mut p_page = pagebuf;
                        let mut p_ecc = eccdata;
                        for _j in 0..ecc_count {
                            let r = correct_data(p_page, p_ecc);
                            if r != RES_SUCCEED {
                                flag_ecc_ok = false;
                                break 'eccscan;
                            }
                            p_ecc = unsafe { p_ecc.add(3) };
                            p_page = unsafe { p_page.add(128) };
                        }
                    }
                }
            }
        }
        if !flag_ecc_ok {
            return finish_check_bad(port, slot, block, pageword_cnt);
        }
        // Pattern 0x5a5aa5a5 write/read verify.
        for j in 0..pageword_cnt {
            unsafe { *(pagebuf.add((j * 4) as usize) as *mut u32) = 0x5a5a_a5a5 };
        }
        for j in 0..128 {
            unsafe { *(eccdata.add((j * 4) as usize) as *mut u32) = 0x5a5a_a5a5 };
        }
        let mut r = mc_erase_block(
            port,
            slot,
            block,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        );
        if r != RES_SUCCEED {
            if probe_ps2_card2(port, slot) != RES_SUCCEED {
                return -45;
            }
            return finish_check_bad(port, slot, block, pageword_cnt);
        }
        for i in 0..blocksize {
            r = mc_write_page(port, slot, page + i, pagebuf, eccdata);
            if r != RES_SUCCEED {
                if probe_ps2_card2(port, slot) != RES_SUCCEED {
                    return -44;
                }
                return finish_check_bad(port, slot, block, pageword_cnt);
            }
        }
        for i in 0..blocksize {
            r = mc_read_page(port, slot, page + i, pagebuf, eccdata);
            if r != RES_SUCCEED {
                return -45;
            }
            for j in 0..pageword_cnt {
                if unsafe { *(pagebuf.add((j * 4) as usize) as *const u32) } != 0x5a5a_a5a5 {
                    return finish_check_bad(port, slot, block, pageword_cnt);
                }
            }
            for j in 0..128 {
                if unsafe { *(eccdata.add((j * 4) as usize) as *const u32) } != 0x5a5a_a5a5 {
                    return finish_check_bad(port, slot, block, pageword_cnt);
                }
            }
        }
        // Pattern 0x05a55a5a write/read verify.
        for j in 0..pageword_cnt {
            unsafe { *(pagebuf.add((j * 4) as usize) as *mut u32) = 0x05a5_5a5a };
        }
        for j in 0..128 {
            unsafe { *(eccdata.add((j * 4) as usize) as *mut u32) = 0x05a5_5a5a };
        }
        r = mc_erase_block(
            port,
            slot,
            block,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        );
        if r != RES_SUCCEED {
            if probe_ps2_card2(port, slot) != RES_SUCCEED {
                return -42;
            }
            return finish_check_bad(port, slot, block, pageword_cnt);
        }
        for i in 0..blocksize {
            r = mc_write_page(port, slot, page + i, pagebuf, eccdata);
            if r != RES_SUCCEED {
                if probe_ps2_card2(port, slot) != RES_SUCCEED {
                    return -46;
                }
                return finish_check_bad(port, slot, block, pageword_cnt);
            }
        }
        for i in 0..blocksize {
            r = mc_read_page(port, slot, page + i, pagebuf, eccdata);
            if r != RES_SUCCEED {
                return -45;
            }
            for j in 0..pageword_cnt {
                if unsafe { *(pagebuf.add((j * 4) as usize) as *const u32) } != 0x05a5_5a5a {
                    return finish_check_bad(port, slot, block, pageword_cnt);
                }
            }
            for j in 0..128 {
                if unsafe { *(eccdata.add((j * 4) as usize) as *const u32) } != 0x05a5_5a5a {
                    return finish_check_bad(port, slot, block, pageword_cnt);
                }
            }
        }
        // Good block: leave it erased.
        let _ = mc_erase_block(
            port,
            slot,
            block,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        );
        return RES_SUCCEED;
    }
    finish_check_bad(port, slot, block, pageword_cnt)
}

/// Bad-block tail of McCheckBlock: fill with the erase pattern
/// and report 1 (upstream `flag != 16` path).
fn finish_check_bad(port: i32, slot: i32, block: i32, pageword_cnt: i32) -> i32 {
    let d = devinfo(port, slot);
    let (blocksize, pagesize) = (d.blocksize as i32, d.pagesize as i32);
    let erase_value: u32 = if d.cardflags & CF_ERASE_ZEROES != 0 {
        0xffff_ffff
    } else {
        0
    };
    let page = block * blocksize;
    let pagebuf = pagebuf_ptr();
    let eccdata = ecc_data_ptr();
    for j in 0..pageword_cnt {
        unsafe { *(pagebuf.add((j * 4) as usize) as *mut u32) = erase_value };
    }
    for j in 0..128 {
        unsafe { *(eccdata.add((j * 4) as usize) as *mut u32) = erase_value };
    }
    let _ = pagesize;
    for i in 0..blocksize {
        let r = mc_write_page(port, slot, page + i, pagebuf, eccdata);
        if r != RES_SUCCEED && probe_ps2_card2(port, slot) != RES_SUCCEED {
            return -48;
        }
    }
    1
}

/// `mcman_clearsuperblock`.
fn clear_superblock(port: i32, slot: i32) -> i32 {
    let d = devinfo(port, slot);
    write_superblock_magic(d);
    for i in (0..384usize).step_by(1024) {
        let _ = i;
        let mut mce: *mut CacheEntry = core::ptr::null_mut();
        let r = read_cluster(port, slot, 0, &mut mce);
        if r != RES_SUCCEED {
            return -48;
        }
        unsafe {
            (*mce).wr_flag = 1;
            let d = devinfo(port, slot);
            core::ptr::copy_nonoverlapping(
                d as *const DevInfo as *const u8,
                (*mce).cl_data,
                384,
            );
        }
        break;
    }
    flush_cache(port, slot)
}

/// `McReplaceBadBlock` (export 24): promote the backup copy of a
/// block that failed programming, rewiring FAT/dir references.
fn replace_bad_block() -> i32 {
    let badblock = unsafe { *badblock_ptr() };
    if badblock == 0 {
        return RES_SUCCEED;
    }
    let port = unsafe { *badblock_port_ptr() };
    let slot = unsafe { *badblock_slot_ptr() };
    if badblock < 0 {
        unsafe { *badblock_ptr() = 0 };
    } else {
        match replace_bad_block_inner(port, slot, badblock) {
            Ok(r) => return r,
            Err(()) => {
                unsafe { *badblock_ptr() = 0 };
                return RES_FAIL_REPLACE;
            }
        }
    }
    clear_superblock(port, slot)
}

fn replace_bad_block_inner(port: i32, slot: i32, badblock: i32) -> Result<i32, ()> {
    macro_rules! try_res {
        ($e:expr) => {
            if $e != RES_SUCCEED {
                return Err(());
            }
        };
    }
    let _ = flush_cache(port, slot);
    let _ = clear_cache(port, slot);
    let d = devinfo(port, slot);
    let (cpb, alloc_offset, alloc_end, max_alloc, ifc_list, fat_entries, cpc, cluster_size, backup1) = (
        d.clusters_per_block as i32,
        d.alloc_offset as i32,
        d.alloc_end as i32,
        d.max_allocatable_clusters as i32,
        d.ifc_list,
        d.fat_entries_per_cluster as i32,
        d.clusters_per_card as i32,
        d.cluster_size as i32,
        d.backup_block1 as i32,
    );
    let mut free_slot: Option<usize> = None;
    for i in 0..16 {
        if d.bad_block_list[i] == -1 {
            free_slot = Some(i);
            break;
        }
    }
    let idx = match free_slot {
        Some(v) => v,
        None => return Err(()),
    };
    if alloc_end >= max_alloc + 8 {
        let d = devinfo(port, slot);
        d.max_allocatable_clusters =
            (d.max_allocatable_clusters as i32 + 8) as u32;
        d.bad_block_list[idx] = badblock;
    }
    let mut fat_length = (((cpc << 2) - 1) / nz32(cluster_size)) + 1;
    let mut numifc = (((fat_length << 2) - 1) / nz32(cluster_size)) + 1;
    if numifc > 32 {
        numifc = 32;
        fat_length = fat_entries << 5;
    }
    let mut fat_entry = [0i32; 16];
    let mut value: u32 = if cpb >= 32 { 0xffff_ffff } else { (1u32 << cpb) - 1 };
    for i in 0..cpb {
        let clust = badblock * cpb + i;
        if (clust as u32) < (alloc_offset as u32) {
            fat_entry[i as usize] = 0;
        } else {
            let mut fe = 0i32;
            try_res!(get_fat_entry(port, slot, clust - alloc_offset, &mut fe));
            fat_entry[i as usize] = fe;
            if fe & -2147483648 == 0 || (fe < -1 && fe >= -9) {
                value &= !(1u32 << i);
            }
        }
    }
    if cpb > 0 {
        for i in 0..cpb {
            if value & (1u32 << i) != 0 {
                let r = find_free2(port, slot, 1);
                if r < 0 {
                    unsafe {
                        *(replacement_ptr()).add(i as usize) = r;
                    }
                    return Err(());
                }
                unsafe {
                    *(replacement_ptr()).add(i as usize) =
                        r + alloc_offset;
                }
            }
        }
    }
    if cpb > 0 {
        for i in 0..cpb {
            if value & (1u32 << i) != 0 && fat_entry[i as usize] != 0 {
                let base = (fat_entry[i as usize] & !0x8000_0000u32 as i32) + alloc_offset;
                let index = base / nz32(cpb);
                let offset = (base % nz32(cpb)) as usize;
                if index == badblock {
                    let rep = unsafe {
                        *(replacement_ptr()).add(offset)
                    };
                    fat_entry[i as usize] = (rep - alloc_offset) | -2147483648;
                }
            }
        }
    }
    if cpb > 0 {
        for i in 0..cpb {
            let rep =
                unsafe { *(replacement_ptr()).add(i as usize) };
            if rep != 0 && fat_entry[i as usize] != 0 {
                try_res!(set_fat_entry(
                    port,
                    slot,
                    rep + alloc_offset,
                    fat_entry[i as usize]
                ));
            }
        }
    }
    for i in 0..numifc {
        let index = (ifc_list[i as usize] as i32) / nz32(cpb);
        let offset = ((ifc_list[i as usize] as i32) % nz32(cpb)) as u32;
        if index == badblock {
            value &= !(1u32 << offset);
            let rep = unsafe {
                *(replacement_ptr()).add(i as usize)
            };
            devinfo(port, slot).ifc_list[i as usize] = rep as u32;
        }
    }
    if value != 0 {
        let mut mce: *mut CacheEntry = core::ptr::null_mut();
        for i in 0..fat_length {
            let index = i / nz32(fat_entries);
            let offset = i % nz32(fat_entries);
            if offset == 0 {
                let ifc = devinfo(port, slot).ifc_list[index as usize] as i32;
                try_res!(read_cluster(port, slot, ifc, &mut mce));
            }
            let word = unsafe {
                *(((*mce).cl_data.add(offset as usize)) as *const u32)
            };
            let index2 = (word as i32) / nz32(cpb);
            let offset2 = ((word as i32) % nz32(cpb)) as u32;
            if index2 == badblock {
                value &= !(1u32 << offset2);
                let rep = unsafe {
                    *(replacement_ptr()).add(offset2 as usize)
                };
                unsafe {
                    *((*mce).cl_data.add(offset as usize) as *mut u32) = rep as u32;
                    (*mce).wr_flag = 1;
                }
            }
        }
        let _ = flush_cache(port, slot);
        let _ = clear_cache(port, slot);
    }
    if value != 0 {
        let value2 = value;
        let mut v = value;
        for i in 0..alloc_end {
            let mut fe2 = 0i32;
            try_res!(get_fat_entry(port, slot, i, &mut fe2));
            let base = (fe2 & !0x8000_0000u32 as i32) + alloc_offset;
            let index = base / nz32(cpb);
            let offset = (base % nz32(cpb)) as u32;
            if index == badblock {
                v &= !(1u32 << offset);
                let rep = unsafe {
                    *(replacement_ptr()).add(offset as usize)
                };
                try_res!(set_fat_entry(
                    port,
                    slot,
                    i,
                    (rep - alloc_offset) | -2147483648
                ));
            }
        }
        value = v;
        if value2 != value {
            let _ = flush_cache(port, slot);
        }
        // Directory walk (upstream lbl_dd8c/ded0 traversal).
        let mut fse: *mut FsEntry = core::ptr::null_mut();
        try_res!(read_dir_entry(port, slot, 0, 0, &mut fse));
        let mut curentry = 2i32;
        let mut s3 = 0i32;
        let mut length = unsafe { (*fse).length } as i32;
        let mut done = false;
        while !done {
            'dd8c: loop {
                if curentry >= length {
                    break 'dd8c;
                }
                try_res!(read_dir_entry(port, slot, s3, curentry, &mut fse));
                let (fcl, flen, fmode, fde) = unsafe {
                    (
                        (*fse).cluster,
                        (*fse).length,
                        (*fse).mode,
                        (*fse).dir_entry,
                    )
                };
                let cluster = fcl;
                let base = fcl + alloc_offset;
                let index = base / nz32(cpb);
                let offset = (base % nz32(cpb)) as usize;
                let temp = flen as i32;
                if index == badblock {
                    let rep = unsafe {
                        *(replacement_ptr()).add(offset)
                    };
                    unsafe { (*fse).cluster = rep - alloc_offset };
                    first_cache_wr_off();
                }
                if fmode & ATTR_SUBDIR == 0 {
                    curentry += 1;
                    continue 'dd8c;
                }
                try_res!(read_dir_entry(port, slot, cluster, 0, &mut fse));
                if unsafe { (*fse).mode } & ATTR_SUBDIR == 0 {
                    curentry += 1;
                    continue 'dd8c;
                }
                if unsafe { (*fse).cluster } != 0 {
                    curentry += 1;
                    continue 'dd8c;
                }
                if unsafe { (*fse).dir_entry } != curentry {
                    curentry += 1;
                    continue 'dd8c;
                }
                curentry += 1;
                if !name_eq(unsafe { (*fse).name.as_ptr() }, b".") {
                    continue 'dd8c;
                }
                s3 = cluster;
                curentry = 2;
                length = temp;
            }
            // ded0: climb back to the parent of s3.
            try_res!(read_dir_entry(port, slot, s3, 1, &mut fse));
            {
                let base = unsafe { (*fse).cluster } + alloc_offset;
                let index = base / nz32(cpb);
                let offset = (base % nz32(cpb)) as usize;
                if index == badblock {
                    let rep = unsafe {
                        *(replacement_ptr()).add(offset)
                    };
                    unsafe { (*fse).cluster = rep - alloc_offset };
                    first_cache_wr_off();
                }
            }
            let (fc, fd) = unsafe { ((*fse).cluster, (*fse).dir_entry) };
            try_res!(read_dir_entry(port, slot, fc, fd, &mut fse));
            length = unsafe { (*fse).length } as i32;
            try_res!(read_dir_entry(port, slot, s3, 0, &mut fse));
            let new_s3 = unsafe { (*fse).cluster };
            let base = new_s3 + alloc_offset;
            let index = base / nz32(cpb);
            let offset = (base % nz32(cpb)) as usize;
            let new_cur = unsafe { (*fse).dir_entry } + 1;
            if index == badblock {
                let rep = unsafe {
                    *(replacement_ptr()).add(offset)
                };
                unsafe { (*fse).cluster = rep - alloc_offset };
                first_cache_wr_off();
            }
            s3 = new_s3;
            curentry = new_cur;
            if s3 != 0 || curentry != 1 {
                continue;
            }
            done = true;
        }
    }
    // e030: mark the bad block's FAT entries bad, adopt backups.
    if cpb > 0 {
        for i in 0..cpb {
            let clust = badblock * cpb + i;
            if (clust as u32) >= (alloc_offset as u32) {
                try_res!(set_fat_entry(port, slot, clust - alloc_offset, -3));
            }
        }
    }
    let _ = flush_cache(port, slot);
    let _ = clear_cache(port, slot);
    unsafe { *badblock_ptr() = 0 };
    if cpb > 0 {
        for i in 0..cpb {
            let rep =
                unsafe { *(replacement_ptr()).add(i as usize) };
            if rep != 0 {
                let mut mce: *mut CacheEntry = core::ptr::null_mut();
                try_res!(read_cluster(port, slot, backup1 * cpb + i, &mut mce));
                unsafe {
                    (*mce).cluster = rep;
                    (*mce).wr_flag = 1;
                }
            }
        }
    }
    let _ = flush_cache(port, slot);
    Ok(clear_superblock(port, slot))
}


/// `mcman_getcnum`: card number for secrman authentication.
/// Dongleman flavor (upstream `BUILDING_DONGLEMAN`): always
/// the impossible-with-4-slots value `0xF` (xored with 0x40
/// by the mechacon dongle auth path).
fn get_cnum(port: i32, slot: i32) -> i32 {
    #[cfg(feature = "dongleman")]
    {
        let _ = (port, slot);
        0xF
    }
    #[cfg(not(feature = "dongleman"))]
    {
        ((port & 1) << 3) + slot
    }
}

/// `secrman_mc_command`: secrman command handler (runs the
/// transfer secrman built for card authentication).
extern "C" fn secrman_mc_command(port: i32, slot: i32, td: *mut c_void) -> i32 {
    mcsio2_transfer(port, slot, td as *mut TransferData)
}

/// `mcman_getcnum` as secrman dev-id handler.
extern "C" fn secrman_dev_id(port: i32, slot: i32) -> i32 {
    get_cnum(port, slot)
}

/// `mcman_probePS2Card` (authenticated probe): reset auth, run
/// the secrman challenge, set/get terminator, then read the
/// superblock into the devinfo slot.
fn probe_ps2_card_auth(port: i32, slot: i32) -> i32 {
    let mut r = card_changed(port, slot);
    if r == RES_SUCCEED {
        r = McGetFormat(port, slot);
        if r != 0 {
            return RES_SUCCEED;
        }
    }
    // VMCMAN/XFROMMAN upstream: auth reset/challenge and both
    // terminator commands are compiled out; fall through to
    // clear_cache + set_dev_infos (which reads the backing /
    // flash superblock).
    #[cfg(not(any(feature = "vmcman", feature = "xfromman")))]
    {
    if reset_auth(port, slot) != RES_SUCCEED {
        return RES_FAIL_RESET_AUTH;
    }
    if unsafe { SecrAuthCard(port + 2, slot, get_cnum(port, slot)) } == 0 {
        return RES_FAIL_AUTH;
    }
    let p = out_dma_buf();
    let mut retries = 0i32;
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
    } // cfg(not(any(vmcman,xfromman))) auth + terminator-get
    let _ = clear_cache(port, slot);
    #[cfg(not(any(feature = "vmcman", feature = "xfromman")))]
    {
    let p = out_dma_buf();
    sio2packet_add(port, slot, -1, core::ptr::null());
    sio2packet_add(port, slot, 0x08, core::ptr::null());
    sio2packet_add(port, slot, -2, core::ptr::null());
    let mut retries = 0i32;
    loop {
        mcsio2_transfer(port, slot, packet_mut());
        if stat_ok() && unsafe { *p.add(4) } == 0x5a {
            break;
        }
        retries += 1;
        if retries >= 5 {
            break;
        }
    }
    if retries >= 5 {
        return RES_FAIL_DETECT2;
    }
    } // cfg(not(any(vmcman,xfromman))) terminator-set
    r = set_dev_infos(port, slot);
    if r == 0 {
        return RES_CHANGED_CARD;
    }
    if r != RES_NO_FORMAT {
        return RES_FAIL_DETECT2;
    }
    r
}

/// `mcman_probePS1Card` (authenticated probe).
fn probe_ps1_card_auth(port: i32, slot: i32) -> i32 {
    let pkt = packet_ps1_mut();
    unsafe {
        (*pkt).regdata[0] = (((port & 1) + 2) & 3) as u32 | 0x000c_0340;
        (*pkt).in_size = 3;
        (*pkt).out_size = 3;
        (*pkt).regdata[1] = 0;
    }
    let inb = core::hint::black_box(core::ptr::addr_of_mut!(INBUFS_PS1)) as *mut u8;
    let outb = core::hint::black_box(core::ptr::addr_of!(OUTBUFS_PS1)) as *mut u8;
    unsafe {
        *inb = 0x81;
        *inb.add(1) = 0x52;
    }
    let mut retries = 0i32;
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
        return -11;
    }
    if unsafe { *outb.add(1) } == 0 {
        if devinfo(port, slot).cardform != 0 {
            return RES_SUCCEED;
        }
        return RES_NO_FORMAT;
    } else if unsafe { *outb.add(1) } != 8 {
        return -12;
    }
    let _ = clear_cache(port, slot);
    mem_zero(outb, 128);
    let r = mc_write_ps1_pda_card(port, slot, 63, outb);
    if r < 0 {
        return -13;
    }
    let r = set_ps1_dev_infos(port, slot);
    if r == 0 {
        return RES_CHANGED_CARD;
    }
    r
}

/// `McDetectCard2` body (authenticated detection).
fn detectcard2(port: i32, slot: i32) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    // VMCMAN/XFROMMAN upstream: PS2-only authenticated-record probe.
    #[cfg(any(feature = "vmcman", feature = "xfromman"))]
    {
        let r = probe_ps2_card_auth(port, slot);
        if r >= -9 {
            devinfo(port, slot).cardtype = TYPE_PS2;
            return r;
        }
        let d = devinfo(port, slot);
        d.cardtype = TYPE_NONE;
        d.cardform = 0;
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
        return r;
    }
    #[allow(unreachable_code)]
    {
    let cardtype = devinfo(port, slot).cardtype;
    let mut r: i32;
    if cardtype == TYPE_NONE || cardtype == TYPE_PS2 {
        r = probe_ps2_card_auth(port, slot);
        if r < -9 {
            r = probe_ps1_card_auth(port, slot);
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
        r = probe_ps1_card_auth(port, slot);
        if r != 0 {
            if r < -9 || r >= 0 {
                r = probe_ps2_card_auth(port, slot);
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
    inv_handles(port, slot);
    let _ = clear_cache(port, slot);
    r
    }
}


/// `McDetectCard` (export 5): fast detection using the cached
/// format state (populated by the authenticated probe).
#[no_mangle]
pub extern "C" fn McDetectCard(port: i32, slot: i32) -> i32 {
    detectcard(port, slot)
}

/// `McDetectCard2` (export 21, XMCMAN only): authenticated
/// detection (secrman auth + superblock read).
#[no_mangle]
pub extern "C" fn McDetectCard2(port: i32, slot: i32) -> i32 {
    detectcard2(port, slot)
}

/// `McOpen` (export 6): detect-gated dispatch by card type.
#[no_mangle]
pub extern "C" fn McOpen(port: i32, slot: i32, filename: *const u8, flags: i32) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let mut flags = flags;
    if !ps1_card_flag() {
        flags &= !0x2000;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        open2(port, slot, filename, flags)
    } else {
        open1(port, slot, filename, flags)
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McClose` (export 7).
#[no_mangle]
pub extern "C" fn McClose(fd: i32) -> i32 {
    if !(0..MAX_FD_HANDLES as i32).contains(&fd) {
        return RES_DENIED_PERMIT;
    }
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).status } == 0 {
        return RES_DENIED_PERMIT;
    }
    unsafe { (*fh).status = 0 };
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let mut r = flush_cache(port, slot);
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    if r != RES_SUCCEED {
        return r;
    }
    if unsafe { (*fh).unknown2 } != 0 {
        unsafe { (*fh).unknown2 = 0 };
        r = if devinfo(port, slot).cardtype == TYPE_PS2 {
            close2(fd)
        } else {
            close1(fd)
        };
        if r < -9 {
            inv_handles(port, slot);
            let _ = clear_cache(port, slot);
        }
        if r != RES_SUCCEED {
            return r;
        }
    }
    r = flush_cache(port, slot);
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McRead` (export 8).
#[no_mangle]
pub extern "C" fn McRead(fd: i32, buf: *mut c_void, length: i32) -> i32 {
    if !(0..MAX_FD_HANDLES as i32).contains(&fd) {
        return RES_DENIED_PERMIT;
    }
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).status } == 0 || unsafe { (*fh).rdflag } == 0 {
        return RES_DENIED_PERMIT;
    }
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        read2(fd, buf as *mut u8, length)
    } else {
        read1(fd, buf as *mut u8, length)
    };
    if r < 0 {
        unsafe { (*fh).status = 0 };
    }
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McWrite` (export 9).
#[no_mangle]
pub extern "C" fn McWrite(fd: i32, buf: *mut c_void, length: i32) -> i32 {
    if !(0..MAX_FD_HANDLES as i32).contains(&fd) {
        return RES_DENIED_PERMIT;
    }
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).status } == 0 || unsafe { (*fh).wrflag } == 0 {
        return RES_DENIED_PERMIT;
    }
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        write2(fd, buf as *const u8, length)
    } else {
        write1(fd, buf as *const u8, length)
    };
    if r < 0 {
        unsafe { (*fh).status = 0 };
    }
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McSeek` (export 10).
#[no_mangle]
pub extern "C" fn McSeek(fd: i32, offset: i32, origin: i32) -> i32 {
    if !(0..MAX_FD_HANDLES as i32).contains(&fd) {
        return RES_DENIED_PERMIT;
    }
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).status } == 0 {
        return RES_DENIED_PERMIT;
    }
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let pos = match origin {
        0 => offset,
        2 => (unsafe { (*fh).filesize }) + offset,
        _ => (unsafe { (*fh).position }) + offset,
    };
    let pos = if pos < 0 { 0 } else { pos };
    unsafe { (*fh).position = pos };
    pos
}

/// `McFormat` (export 11).
#[no_mangle]
pub extern "C" fn McFormat(port: i32, slot: i32) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    inv_handles(port, slot);
    let r = detectcard(port, slot);
    if r < -2 {
        return r;
    }
    let _ = clear_cache(port, slot);
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        format2(port, slot)
    } else {
        format1(port, slot)
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McGetDir` (export 12).
#[no_mangle]
pub extern "C" fn McGetDir(
    port: i32,
    slot: i32,
    dirname: *const u8,
    flags: i32,
    maxent: i32,
    info: *mut c_void,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        getdir2(port, slot, dirname, flags & 0xffff, maxent, info as *mut TblGetDir)
    } else {
        getdir1(port, slot, dirname, flags & 0xffff, maxent, info as *mut TblGetDir)
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McDelete` (export 13).
#[no_mangle]
pub extern "C" fn McDelete(
    port: i32,
    slot: i32,
    filename: *const u8,
    flags: i32,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        delete2(port, slot, filename, flags)
    } else {
        delete1(port, slot, filename, flags)
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McFlush` (export 14).
#[no_mangle]
pub extern "C" fn McFlush(fd: i32) -> i32 {
    if !(0..MAX_FD_HANDLES as i32).contains(&fd) {
        return RES_DENIED_PERMIT;
    }
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).status } == 0 {
        return RES_DENIED_PERMIT;
    }
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let mut r = flush_cache(port, slot);
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    if r != RES_SUCCEED {
        unsafe { (*fh).status = 0 };
        return r;
    }
    if unsafe { (*fh).unknown2 } != 0 {
        unsafe { (*fh).unknown2 = 0 };
        r = if devinfo(port, slot).cardtype == TYPE_PS2 {
            close2(fd)
        } else {
            close1(fd)
        };
        if r < -9 {
            inv_handles(port, slot);
            let _ = clear_cache(port, slot);
        }
        if r != RES_SUCCEED {
            unsafe { (*fh).status = 0 };
            return r;
        }
    }
    r = flush_cache(port, slot);
    if r < 0 {
        unsafe { (*fh).status = 0 };
    }
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McChDir` (export 15).
#[no_mangle]
pub extern "C" fn McChDir(
    port: i32,
    slot: i32,
    newdir: *const u8,
    currentdir: *mut u8,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        chdir2(port, slot, newdir, currentdir)
    } else {
        unsafe { *currentdir = 0 };
        RES_SUCCEED
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McSetFileInfo` (export 16).
#[no_mangle]
pub extern "C" fn McSetFileInfo(
    port: i32,
    slot: i32,
    filename: *const u8,
    info: *mut c_void,
    flags: i32,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let mut r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        setinfo2(port, slot, filename, info as *const TblGetDir, flags)
    } else {
        setinfo1(port, slot, filename, info as *const TblGetDir, flags)
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    if r == RES_SUCCEED {
        r = flush_cache(port, slot);
        if r < -9 {
            inv_handles(port, slot);
            let _ = clear_cache(port, slot);
        }
    }
    r
}

/// `McReadPage` (export 18): page read with ECC correction and
/// retries (main.c wrapper over the raw mcsio2 read).
#[no_mangle]
pub extern "C" fn McReadPage(
    port: i32,
    slot: i32,
    page: i32,
    buf: *mut c_void,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    read_page_corr(port, slot, page, buf as *mut u8)
}

/// `McGetEntSpace` (export 23): free directory entries (PS2 only).
#[no_mangle]
pub extern "C" fn McGetEntSpace(
    port: i32,
    slot: i32,
    dirname: *const u8,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        get_ent_space(port, slot, dirname)
    } else {
        r
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McReplaceBadBlock` (export 24): promote the backup copy of
/// a block that failed programming.
#[no_mangle]
pub extern "C" fn McReplaceBadBlock() -> i32 {
    replace_bad_block()
}

/// `McCloseAll` (export 25): close every open handle.
#[no_mangle]
#[inline(never)]
pub extern "C" fn McCloseAll() -> i32 {
    let mut rv = 0i32;
    for fd in 0..MAX_FD_HANDLES as i32 {
        if unsafe { (*fhandle(fd as usize)).status } != 0 {
            let rc = McClose(fd);
            if rc < rv {
                rv = rc;
            }
        }
    }
    rv
}

/// `McUnformat` (export 36).
#[no_mangle]
pub extern "C" fn McUnformat(port: i32, slot: i32) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    inv_handles(port, slot);
    let r = detectcard(port, slot);
    if r < -2 {
        return r;
    }
    let _ = clear_cache(port, slot);
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        unformat2(port, slot)
    } else {
        unformat1(port, slot)
    };
    devinfo(port, slot).cardform = 0;
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `McGetFreeClusters` (export 38): FAT free count for a
/// formatted card; 0 otherwise or when the device is full.
#[no_mangle]
pub extern "C" fn McGetFreeClusters(port: i32, slot: i32) -> i32 {
    if !valid_card(port, slot) {
        return 0;
    }
    let d = devinfo(port, slot);
    if d.cardform <= 0 {
        return 0;
    }
    let mut mcfree = match d.cardtype {
        TYPE_PS2 => find_free2(port, slot, 0),
        TYPE_PS1 | TYPE_PDA => find_free1(port, slot, 0),
        _ => 0,
    };
    if mcfree == RES_FULL_DEVICE {
        mcfree = 0;
    }
    mcfree
}

/// `McGetFATentry` (export 44).
#[no_mangle]
pub extern "C" fn McGetFATentry(
    port: i32,
    slot: i32,
    fat_index: i32,
    fat_entry: *mut i32,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    get_fat_entry(port, slot, fat_index, fat_entry)
}

/// `McCheckBlock` (export 45).
#[no_mangle]
pub extern "C" fn McCheckBlock(port: i32, slot: i32, block: i32) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    check_block(port, slot, block)
}

/// `McSetFATentry` (export 46).
#[no_mangle]
pub extern "C" fn McSetFATentry(
    port: i32,
    slot: i32,
    fat_index: i32,
    fat_entry: i32,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    set_fat_entry(port, slot, fat_index, fat_entry)
}

/// `McReadDirEntry` (export 47): pointer into the cluster
/// cache (valid until the entry is evicted, as upstream).
#[no_mangle]
pub extern "C" fn McReadDirEntry(
    port: i32,
    slot: i32,
    cluster: i32,
    fsindex: i32,
    pfse: *mut *mut c_void,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    read_dir_entry(port, slot, cluster, fsindex, pfse as *mut *mut FsEntry)
}

/// `Mc1stCacheEntSetWrFlagOff` (export 48).
#[no_mangle]
pub extern "C" fn Mc1stCacheEntSetWrFlagOff() {
    first_cache_wr_off();
}

/// `McCreateDirentry` (export 49).
#[no_mangle]
pub extern "C" fn McCreateDirentry(
    port: i32,
    slot: i32,
    parent_cluster: i32,
    num_entries: i32,
    cluster: i32,
    ctime: *const c_void,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    create_direntry(
        port,
        slot,
        parent_cluster,
        num_entries,
        cluster,
        ctime as *const McDateTime,
    )
}

/// `McReadCluster` (export 50): cached cluster pointer out.
#[no_mangle]
pub extern "C" fn McReadCluster(
    port: i32,
    slot: i32,
    cluster: i32,
    pmce: *mut *mut c_void,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    read_cluster(port, slot, cluster, pmce as *mut *mut CacheEntry)
}

/// `McFlushCache` (export 51).
#[no_mangle]
pub extern "C" fn McFlushCache(port: i32, slot: i32) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    flush_cache(port, slot)
}

/// `McSetDirEntryState` (export 52).
#[no_mangle]
pub extern "C" fn McSetDirEntryState(
    port: i32,
    slot: i32,
    cluster: i32,
    fsindex: i32,
    flags: i32,
) -> i32 {
    if !valid_card(port, slot) {
        return RES_FAIL_DETECT;
    }
    set_dir_entry_state(port, slot, cluster, fsindex, flags)
}


/// `mcman_dread` (main.c): fd-dispatched directory read.
fn mcman_dread_op(fd: i32, dirent: *mut IoDirent) -> i32 {
    if !(0..MAX_FD_HANDLES as i32).contains(&fd) {
        return RES_DENIED_PERMIT;
    }
    let fh = fhandle(fd as usize);
    if unsafe { (*fh).status } == 0 || unsafe { (*fh).drdflag } == 0 {
        return RES_DENIED_PERMIT;
    }
    let (port, slot) = unsafe { ((*fh).port as i32, (*fh).slot as i32) };
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        dread2(fd, dirent)
    } else {
        dread1(fd, dirent)
    };
    if r < 0 {
        unsafe { (*fh).status = 0 };
    }
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

/// `mcman_getstat` (main.c): cardtype-dispatched stat.
fn mcman_getstat_op(
    port: i32,
    slot: i32,
    filename: *const u8,
    stat: *mut IoStat,
) -> i32 {
    let r = detectcard(port, slot);
    if r != RES_SUCCEED {
        return r;
    }
    let r = if devinfo(port, slot).cardtype == TYPE_PS2 {
        getstat2(port, slot, filename, stat)
    } else {
        getstat1(port, slot, filename, stat)
    };
    if r < -9 {
        inv_handles(port, slot);
        let _ = clear_cache(port, slot);
    }
    r
}

// ============================================================
// mcdev.c: the "mc" IOMAN device (mc0:/mc1: via ioman's unit
// numbering) + the modload kelf-path callback.
// ============================================================

static mut MC_PORT_NUM: i32 = 0;
static mut MC_SLOT_NUM: i32 = 0;
static mut IO_SEMA_ID: i32 = 0;

#[inline(never)]
fn mc_port_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(MC_PORT_NUM))
}

#[inline(never)]
fn mc_slot_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(MC_SLOT_NUM))
}

#[inline(never)]
fn io_sema_ptr() -> *mut i32 {
    core::hint::black_box(core::ptr::addr_of_mut!(IO_SEMA_ID))
}

fn io_wait() {
    let id = unsafe { *io_sema_ptr() };
    if id > 0 {
        let _ = unsafe { prussia_iop_kernel::imports::WaitSema(id) };
    }
}

fn io_signal() {
    let id = unsafe { *io_sema_ptr() };
    if id > 0 {
        let _ = unsafe { prussia_iop_kernel::imports::SignalSema(id) };
    }
}

/// `mcman_ioerrcode`: map Mc* results to negated errnos.
fn io_errcode(errcode: i32) -> i32 {
    let mut r = errcode;
    if r < 0 {
        r = match r + 8 {
            0 => -5,   // EIO
            1 => -24,  // EMFILE
            2 => -17,  // EEXIST
            3 => -13,  // EACCES
            4 => -2,   // ENOENT
            5 => -28,  // ENOSPC
            6 => -47,  // EFORMAT
            _ => -6,   // ENXIO
        };
    }
    r
}

/// `mcman_modloadcb`: parse "mc<port>:..." kelf paths.
extern "C" fn modload_cb(filename: *const u8, port: *mut i32, slot: *mut i32) -> i32 {
    unsafe {
        let mut path = filename;
        if *path == 0x20 {
            path = path.add(1);
            while *path == 0x20 {
                path = path.add(1);
            }
        }
        if (*path | 0x20) != b'm' {
            return 0;
        }
        if (*path.add(1) | 0x20) != b'c' {
            return 0;
        }
        if cstr_len(path) < 2 {
            return 2;
        }
        let mut upos = chrpos(path, b':');
        if upos < 0 {
            upos = cstr_len(path);
        }
        if !port.is_null() {
            upos -= 1;
            if upos < 0 {
                return 0;
            }
            let d = (*path.add(upos as usize)).wrapping_sub(0x30);
            *port = if d < 10 { d as i32 } else { 0 };
        }
        upos -= 1;
        if !port.is_null() {
            *port += 2;
        }
        if !slot.is_null() {
            *slot = 0;
            let mut m = 1i32;
            loop {
                if upos < 0 {
                    break;
                }
                let c = *path.add(upos as usize);
                upos -= 1;
                if c.wrapping_sub(0x30) >= 10 {
                    break;
                }
                let v = (m << 2) + m;
                if upos < 0 {
                    break;
                }
                *slot += m * ((*path.add(upos as usize) as i32) - 0x30);
                m = v << 1;
            }
        }
        1
    }
}

/// `mcman_unit2card`. VMCMAN upstream: port always 0, slot is
/// the low unit bits masked by `MCMAN_MAXSLOT - 1` (= 9);
/// XFROMMAN upstream: port and slot always 0.
fn unit2card(unit: u32) {
    unsafe {
        #[cfg(feature = "xfromman")]
        {
            let _ = unit;
            *mc_port_ptr() = 0;
            *mc_slot_ptr() = 0;
        }
        #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
        {
            *mc_port_ptr() = 0;
            *mc_slot_ptr() = (unit & 9) as i32;
        }
        #[cfg(not(any(feature = "vmcman", feature = "xfromman")))]
        {
            *mc_port_ptr() = (unit & 1) as i32;
            *mc_slot_ptr() = ((unit >> 1) & 3) as i32;
        }
    }
}

fn mc_cur_port() -> i32 {
    unsafe { *mc_port_ptr() }
}

fn mc_cur_slot() -> i32 {
    unsafe { *mc_slot_ptr() }
}

use prussia_iop_kernel::ioman::{IopDevice, IopDeviceOps, IopFile, IoDirent as KIopDirent, IoStat as KIopStat, IOP_DT_FS};
#[cfg(feature = "vmcman")]
use prussia_iop_kernel::ioman::{IopDeviceOpsX, IoxDirent, IoxStat, IOP_DT_FSEXT};

const _: () = assert!(core::mem::size_of::<IoDirent>() == core::mem::size_of::<KIopDirent>());
const _: () = assert!(core::mem::size_of::<IoStat>() == core::mem::size_of::<KIopStat>());

extern "C" fn mc_init(_dev: *mut IopDevice) -> i32 {
    0
}

extern "C" fn mc_deinit(_dev: *mut IopDevice) -> i32 {
    let _ = McCloseAll();
    let id = unsafe { *io_sema_ptr() };
    if id > 0 {
        let _ = unsafe { prussia_iop_kernel::imports::DeleteSema(id) };
    }
    0
}

extern "C" fn mc_open(f: *mut IopFile, filename: *const u8, flags: i32) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        r = McOpen(port, slot, filename, flags);
        if r >= 0 {
            unsafe { (*f).privdata = r as *mut c_void };
        }
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_close(f: *mut IopFile) -> i32 {
    io_wait();
    let r = McClose(unsafe { (*f).privdata as i32 });
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_lseek(f: *mut IopFile, pos: i32, where_: i32) -> i32 {
    io_wait();
    let r = McSeek(unsafe { (*f).privdata as i32 }, pos, where_);
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_read(f: *mut IopFile, buf: *mut u8, size: i32) -> i32 {
    io_wait();
    let r = McRead(unsafe { (*f).privdata as i32 }, buf as *mut c_void, size);
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_write(f: *mut IopFile, buf: *const u8, size: i32) -> i32 {
    io_wait();
    let r = McWrite(unsafe { (*f).privdata as i32 }, buf as *mut c_void, size);
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_format(f: *mut IopFile) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -2 {
        r = McFormat(port, slot);
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_remove(f: *mut IopFile, filename: *const u8) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        r = McDelete(port, slot, filename, 0);
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_mkdir(f: *mut IopFile, dirname: *const u8) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        r = McOpen(port, slot, dirname, FILE_CREATE_DIR);
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_rmdir(f: *mut IopFile, dirname: *const u8) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        r = McDelete(port, slot, dirname, 0);
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_dopen(f: *mut IopFile, dirname: *const u8) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        r = McOpen(port, slot, dirname, 0);
        if r >= 0 {
            unsafe { (*f).privdata = r as *mut c_void };
        }
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_dclose(f: *mut IopFile) -> i32 {
    io_wait();
    let r = McClose(unsafe { (*f).privdata as i32 });
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_dread(f: *mut IopFile, dirent: *mut KIopDirent) -> i32 {
    io_wait();
    let r = mcman_dread_op(
        unsafe { (*f).privdata as i32 },
        dirent as *mut IoDirent,
    );
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_getstat(f: *mut IopFile, filename: *const u8, stat: *mut KIopStat) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        r = mcman_getstat_op(port, slot, filename, stat as *mut IoStat);
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_chstat(
    f: *mut IopFile,
    filename: *const u8,
    stat: *mut KIopStat,
    statmask: u32,
) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        let mut flags = 0i32;
        let mut mctbl = TblGetDir::zeroed();
        unsafe {
            if statmask & 0x02 != 0 {
                // SCE_CST_ATTR
                flags |= ATTR_DUP_PROHIBIT as i32;
                mctbl.reserve2 = (*stat).attr;
            }
            if statmask & 0x01 != 0 {
                // SCE_CST_MODE
                flags |= FILE_CREATE_FILE;
                let mut af = 0u16;
                let mode = (*stat).mode;
                if mode & 0x01 != 0 {
                    af |= ATTR_READABLE;
                }
                if mode & 0x02 != 0 {
                    af |= ATTR_WRITEABLE;
                }
                if mode & 0x04 != 0 {
                    af |= ATTR_EXECUTABLE;
                }
                if mode & 0x08 != 0 {
                    af |= ATTR_DUP_PROHIBIT;
                }
                if mode & ATTR_PS1 as u32 != 0 {
                    af |= ATTR_PS1;
                }
                if mode & ATTR_PDA_EXEC as u32 != 0 {
                    af |= ATTR_PDA_EXEC;
                }
                mctbl.attr_file = af;
            }
            if statmask & 0x08 != 0 {
                // SCE_CST_CT
                flags |= ATTR_READABLE as i32;
                core::ptr::copy_nonoverlapping(
                    (*stat).ctime.as_ptr(),
                    &mut mctbl.create as *mut McDateTime as *mut u8,
                    8,
                );
            }
            if statmask & 0x20 != 0 {
                // SCE_CST_MT
                flags |= ATTR_WRITEABLE as i32;
                core::ptr::copy_nonoverlapping(
                    (*stat).mtime.as_ptr(),
                    &mut mctbl.modify as *mut McDateTime as *mut u8,
                    8,
                );
            }
        }
        r = McSetFileInfo(
            port,
            slot,
            filename,
            &mut mctbl as *mut TblGetDir as *mut c_void,
            flags,
        );
    }
    io_signal();
    io_errcode(r)
}

extern "C" fn mc_ioctl(_f: *mut IopFile, _cmd: i32, _param: *mut c_void) -> i32 {
    io_wait();
    io_signal();
    0
}

static MC_OPS: IopDeviceOps = IopDeviceOps {
    init: mc_init,
    deinit: mc_deinit,
    format: mc_format,
    open: mc_open,
    close: mc_close,
    read: mc_read,
    write: mc_write,
    lseek: mc_lseek,
    ioctl: mc_ioctl,
    remove: mc_remove,
    mkdir: mc_mkdir,
    rmdir: mc_rmdir,
    dopen: mc_dopen,
    dclose: mc_dclose,
    dread: mc_dread,
    getstat: mc_getstat,
    chstat: mc_chstat,
};

static mut MCDEV: IopDevice = IopDevice {
    name: b"mc\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"Memory Card\0".as_ptr(),
    ops: &MC_OPS,
};

/// XFROMMAN device (`mcdev.c` XFROMMAN descriptor): plain
/// ioman ops (no FSEXT), shared with the `mc` device.
#[cfg(feature = "xfromman")]
static mut XFROMDEV: IopDevice = IopDevice {
    name: b"xfrom\0".as_ptr(),
    device_type: IOP_DT_FS,
    version: 1,
    desc: b"External flash rom\0".as_ptr(),
    ops: &MC_OPS,
};

// ============================================================
// VMCMAN extended device (mcdev.c with
// MCMAN_ENABLE_EXTENDED_DEV_OPS): the "vmc" FSEXT device.
// Plain slots wrap the existing handlers (signature
// deltas only); extended slots port mc_rename / mc_mount /
// mc_umount / mc_lseek64, the rest are upstream's no-op
// success stubs (io-sema wait/signal only).
// ============================================================

#[cfg(feature = "vmcman")]
fn plain_to_ioxstat(p: &KIopStat) -> IoxStat {
    IoxStat {
        mode: p.mode,
        attr: p.attr,
        size: p.size,
        ctime: p.ctime,
        atime: p.atime,
        mtime: p.mtime,
        hisize: p.hisize,
        private_0: 0,
        private_1: 0,
        private_2: 0,
        private_3: 0,
        private_4: 0,
        private_5: 0,
    }
}

#[cfg(feature = "vmcman")]
fn ioxstat_to_plain(x: &IoxStat) -> KIopStat {
    KIopStat {
        mode: x.mode,
        attr: x.attr,
        size: x.size,
        ctime: x.ctime,
        atime: x.atime,
        mtime: x.mtime,
        hisize: x.hisize,
    }
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_format_x(f: *mut IopFile, _dev: *const u8, _blockdev: *const u8, _arg: *mut c_void, _arglen: i32) -> i32 {
    mc_format(f)
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_open_x(f: *mut IopFile, name: *const u8, flags: i32, _mode: i32) -> i32 {
    mc_open(f, name, flags)
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_mkdir_x(f: *mut IopFile, path: *const u8, _mode: i32) -> i32 {
    mc_mkdir(f, path)
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_dread_x(f: *mut IopFile, buf: *mut IoxDirent) -> i32 {
    let mut tmp: KIopDirent = unsafe { core::mem::MaybeUninit::zeroed().assume_init() };
    let r = mc_dread(f, &mut tmp);
    if r >= 0 {
        unsafe {
            (*buf).stat = plain_to_ioxstat(&tmp.stat);
            (*buf).name = tmp.name;
            (*buf).privdata = tmp.privdata;
        }
    }
    r
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_getstat_x(f: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    let mut tmp: KIopStat = unsafe { core::mem::MaybeUninit::zeroed().assume_init() };
    let r = mc_getstat(f, name, &mut tmp);
    if r >= 0 {
        unsafe { *stat = plain_to_ioxstat(&tmp) };
    }
    r
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_chstat_x(f: *mut IopFile, name: *const u8, stat: *mut IoxStat, statmask: u32) -> i32 {
    let mut tmp = ioxstat_to_plain(unsafe { &*stat });
    let r = mc_chstat(f, name, &mut tmp, statmask);
    if r >= 0 {
        unsafe { *stat = plain_to_ioxstat(&tmp) };
    }
    r
}

/// `mc_rename` (extended): rename by rewriting the entry name.
#[cfg(feature = "vmcman")]
extern "C" fn mc_rename_x(f: *mut IopFile, old: *const u8, new_: *const u8) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let (port, slot) = (mc_cur_port(), mc_cur_slot());
    let mut r = McDetectCard2(port, slot);
    if r >= -1 {
        let mut l = 0usize;
        while unsafe { *new_.add(l) } != 0 && l < 4096 {
            l += 1;
        }
        if l < 32 {
            let mut mctbl = TblGetDir::zeroed();
            unsafe {
                core::ptr::copy_nonoverlapping(new_, mctbl.entry_name.as_mut_ptr(), l);
            }
            mctbl.entry_name[l] = 0;
            r = McSetFileInfo(
                port,
                slot,
                old,
                &mut mctbl as *mut TblGetDir as *mut c_void,
                ATTR_FILE as i32,
            );
            r = io_errcode(r);
        } else {
            r = -91; // ENAMETOOLONG
        }
    } else {
        r = io_errcode(r);
    }
    io_signal();
    r
}

/// `mc_mount` (extended, VMCMAN): bind the backing image named
/// by `devname` to this unit's slot.
#[cfg(feature = "vmcman")]
extern "C" fn mc_mount_x(
    f: *mut IopFile,
    _fsname: *const u8,
    devname: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let r = backing_mount(mc_cur_port(), mc_cur_slot(), devname);
    io_signal();
    r
}

/// `mc_umount` (extended, VMCMAN).
#[cfg(feature = "vmcman")]
extern "C" fn mc_umount_x(f: *mut IopFile, _fsname: *const u8) -> i32 {
    io_wait();
    unit2card(unsafe { (*f).unit } as u32);
    let r = backing_umount(mc_cur_port(), mc_cur_slot());
    io_signal();
    r
}

/// `mc_lseek64` (extended): delegates to `mc_lseek`.
#[cfg(feature = "vmcman")]
extern "C" fn mc_lseek64_x(f: *mut IopFile, pos: i64, where_: i32) -> i64 {
    mc_lseek(f, pos as i32, where_) as i64
}

// Upstream no-op extended stubs (io-sema wait/signal, return 0):
// mc_chdir, mc_sync, mc_devctl, mc_symlink, mc_readlink,
// mc_ioctl2.
#[cfg(feature = "vmcman")]
extern "C" fn mc_ext_noop_str(_f: *mut IopFile, _name: *const u8) -> i32 {
    io_wait();
    io_signal();
    0
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_sync_x(_f: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    io_wait();
    io_signal();
    0
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_ext_noop_str_str(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    io_wait();
    io_signal();
    0
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_devctl_x(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    io_wait();
    io_signal();
    0
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_readlink_x(
    _f: *mut IopFile,
    _path: *const u8,
    _buf: *mut u8,
    _buflen: u32,
) -> i32 {
    io_wait();
    io_signal();
    0
}

#[cfg(feature = "vmcman")]
extern "C" fn mc_ioctl2_x(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    io_wait();
    io_signal();
    0
}

#[cfg(feature = "vmcman")]
static MC_OPS_X: IopDeviceOpsX = IopDeviceOpsX {
    init: mc_init,
    deinit: mc_deinit,
    format: mc_format_x,
    open: mc_open_x,
    close: mc_close,
    read: mc_read,
    write: mc_write,
    lseek: mc_lseek,
    ioctl: mc_ioctl,
    remove: mc_remove,
    mkdir: mc_mkdir_x,
    rmdir: mc_rmdir,
    dopen: mc_dopen,
    dclose: mc_dclose,
    dread: mc_dread_x,
    getstat: mc_getstat_x,
    chstat: mc_chstat_x,
    rename: mc_rename_x,
    chdir: mc_ext_noop_str,
    sync: mc_sync_x,
    mount: mc_mount_x,
    umount: mc_umount_x,
    lseek64: mc_lseek64_x,
    devctl: mc_devctl_x,
    symlink: mc_ext_noop_str_str,
    readlink: mc_readlink_x,
    ioctl2: mc_ioctl2_x,
};

#[cfg(feature = "vmcman")]
static mut VMCDEV: IopDevice = IopDevice {
    name: b"vmc\0".as_ptr(),
    device_type: IOP_DT_FS | IOP_DT_FSEXT,
    version: 1,
    desc: b"Virtual Memory Card\0".as_ptr(),
    // Extended table behind the plain ops pointer (see
    // IopDeviceOpsX docs): FSEXT makes iomanX read all 27 slots.
    ops: core::ptr::addr_of!(MC_OPS_X) as *const IopDeviceOps,
};

/// `mcman_initdev`. VMCMAN upstream: no modload callback, the
/// `vmc` FSEXT device is deleted-then-added via iomanX.
#[inline(never)]
fn init_dev() -> i32 {
    #[cfg(not(any(feature = "vmcman", feature = "xfromman")))]
    {
        unsafe {
            prussia_iop_rt::imports::SetCheckKelfPathCallback(Some(modload_cb));
        }
        let _ = prussia_iop_kernel::ioman::remove_driver(b"mc");
        if unsafe { prussia_iop_kernel::ioman::add_driver(&MCDEV) }.is_err() {
            let _ = McCloseAll();
            return 1;
        }
    }
    #[cfg(feature = "xfromman")]
    {
        let _ = prussia_iop_kernel::ioman::remove_driver(b"xfrom");
        if unsafe { prussia_iop_kernel::ioman::add_driver(&XFROMDEV) }.is_err() {
            let _ = McCloseAll();
            return 1;
        }
    }
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    {
        let _ = prussia_iop_kernel::ioman::remove_driver(b"vmc");
        if unsafe { prussia_iop_kernel::ioman::add_ext_driver(&VMCDEV) }.is_err() {
            let _ = McCloseAll();
            return 1;
        }
    }
    let param = prussia_iop_kernel::sema::IopSema {
        attr: 1,
        option: 0,
        initial: 1,
        max: 1,
    };
    let id = unsafe {
        prussia_iop_kernel::imports::CreateSema(
            &param as *const prussia_iop_kernel::sema::IopSema as *const c_void,
        )
    };
    unsafe { *io_sema_ptr() = id };
    0
}

/// `mcman_deinitdev`.
#[inline(never)]
fn deinit_dev() {
    io_wait();
    #[cfg(feature = "xfromman")]
    let _ = prussia_iop_kernel::ioman::remove_driver(b"xfrom");
    #[cfg(all(feature = "vmcman", not(feature = "xfromman")))]
    let _ = prussia_iop_kernel::ioman::remove_driver(b"vmc");
    #[cfg(not(any(feature = "vmcman", feature = "xfromman")))]
    let _ = prussia_iop_kernel::ioman::remove_driver(b"mc");
}

/// `mcman_deinitPS1PDAcom` (upstream is a stub).
fn deinit_ps1_pda_com() {}

/// `mcman_deinitPS2com`: deregister the secrman handlers.
/// No-op on VMCMAN/XFROMMAN (upstream guard; handlers never
/// registered).
#[inline(never)]
fn deinit_ps2_com() {
    #[cfg(not(any(feature = "vmcman", feature = "xfromman")))]
    unsafe {
        SecrSetMcCommandHandler(None);
        SecrSetMcDevIdHandler(None);
    }
}

// Export table (`mcman` v2.3 XMCMAN default / v1.1 mcman1300), generated from
// ps2sdk's exports.tab: header (magic 0x41c00000, next=0, version
// 2.3, mode=0, name "mcman") then one .word per entry,
// terminated by a zero word.
#[cfg(all(not(feature = "mcman1300"), not(feature = "xfromman")))]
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
);#[cfg(all(feature = "mcman1300", not(feature = "xfromman")))]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_mcman\n",
    "_exp_mcman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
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
    ".word McEraseBlock\n",
    ".word McReadPage\n",
    ".word McWritePage\n",
    ".word McDataChecksum\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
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
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word 0\n",
);

// `xfromman` v2.3 export table (BUILDING_XFROMMAN): same entry
// layout as the non-XMCMAN (mcman1300) table, header name
// "xfromman" + version 2.3 per exports.tab. Defines the same
// `_exp_mcman` symbol (flavor cfgs are mutually exclusive) so
// `exp_mcman_ptr` and registration stay flavor-agnostic.
#[cfg(feature = "xfromman")]
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_mcman\n",
    "_exp_mcman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0203\n",
    ".short 0\n",
    ".ascii \"xfromman\"\n",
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
    ".word McEraseBlock\n",
    ".word McReadPage\n",
    ".word McWritePage\n",
    ".word McDataChecksum\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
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
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word _dummy\n",
    ".word 0\n",
);
