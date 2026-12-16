//! Runtime IOPRP image generation (`ee/ioprpgen` port):
//! build an IOPRP image (RESET/ROMDIR/EXTINFO header, extinfo
//! block, padded module payloads) in EE RAM for use with the
//! IOP reboot path ([`crate::bootstrap::iop_reboot`]).
//!
//! Transliteration of ps2sdk `ee/ioprpgen/src/ioprpgen.c`
//! (AFL 2.0). The write-callback design is preserved: a
//! null/empty buffer installs a discarding callback that
//! only measures, so callers do the upstream two-pass
//! size-then-write dance. Entries are a Rust slice instead
//! of a NULL-terminated C array; the reserved-name check
//! (`RESET`/`ROMDIR`/`EXTINFO`) and all size/padding
//! arithmetic (including the unsigned wrap for zero-size
//! entries) are upstream's verbatim.
//!
//! The host tool in `tools/ioprpgen` generates the same
//! image format from files at build time; this module is
//! the EE runtime equivalent.

/// Write callback: `(userdata, ctx, buf, size) -> bytes written`.
/// `buf == null` requests zero padding of `size` bytes
/// (upstream convention).
pub type WriteCallback =
    fn(*mut core::ffi::c_void, &IoprpgenCtx, *const u8, u32) -> i32;

/// `struct ioprpgen_ctx` (`ioprpgen.h`).
pub struct IoprpgenCtx {
    /// Write callback.
    pub write_cb: WriteCallback,
    /// Opaque pointer passed to the callback.
    pub write_cb_userdata: *mut core::ffi::c_void,
}

/// `struct ioprpgen_memwrite_ctx`: memory-buffer writer state.
pub struct IoprpgenMemwriteCtx {
    /// Output buffer base.
    pub write_ptr: *mut u8,
    /// Output buffer size in bytes.
    pub write_ptr_size: u32,
    /// Current write position in bytes.
    pub write_ptr_curpos: u32,
}

/// `struct ioprpgen_entry`: one module payload.
/// `name` is truncated to 9 chars + NUL on the wire
/// (upstream `strlcpy` into the 10-byte ROMDIR field).
pub struct IoprpgenEntry<'a> {
    /// ROMDIR entry name.
    pub name: &'a str,
    /// Module data (IRX image bytes).
    pub data: &'a [u8],
}

fn dummy_write_cb(
    _userdata: *mut core::ffi::c_void,
    _ctx: &IoprpgenCtx,
    _buf: *const u8,
    size: u32,
) -> i32 {
    size as i32
}

fn membuf_write_cb(
    userdata: *mut core::ffi::c_void,
    _ctx: &IoprpgenCtx,
    buf: *const u8,
    size: u32,
) -> i32 {
    let memwrite_ctx = unsafe { &mut *(userdata as *mut IoprpgenMemwriteCtx) };
    if memwrite_ctx.write_ptr_curpos.wrapping_add(size) > memwrite_ctx.write_ptr_size {
        return 0;
    }
    if !buf.is_null() {
        unsafe {
            core::ptr::copy_nonoverlapping(
                buf,
                memwrite_ctx.write_ptr.add(memwrite_ctx.write_ptr_curpos as usize),
                size as usize,
            );
        }
    } else {
        unsafe {
            core::ptr::write_bytes(
                memwrite_ctx.write_ptr.add(memwrite_ctx.write_ptr_curpos as usize),
                0,
                size as usize,
            );
        }
    }
    memwrite_ctx.write_ptr_curpos += size;
    size as i32
}

/// `ioprpgen_setup_membuf`: initialise `ctx` for output into
/// `buf` (or size-measuring discarding mode when `buf` is
/// `None`/empty, upstream's NULL/0 case). `memwrite_ctx`
/// must outlive `ctx` (upstream lifetime contract).
pub fn ioprpgen_setup_membuf(
    ctx: &mut IoprpgenCtx,
    memwrite_ctx: &mut IoprpgenMemwriteCtx,
    buf: Option<&mut [u8]>,
) {
    match buf {
        Some(b) if !b.is_empty() => {
            memwrite_ctx.write_ptr = b.as_mut_ptr();
            memwrite_ctx.write_ptr_size = b.len() as u32;
            memwrite_ctx.write_ptr_curpos = 0;
            ctx.write_cb = membuf_write_cb;
            ctx.write_cb_userdata = memwrite_ctx as *mut _ as *mut core::ffi::c_void;
        }
        _ => {
            ctx.write_cb = dummy_write_cb;
            ctx.write_cb_userdata = core::ptr::null_mut();
        }
    }
}

#[repr(C)]
struct RomdirEntryWire {
    name: [u8; 10],
    extinfo_size: u16,
    data_size: u32,
}

#[repr(C)]
struct ExtinfoEntryWire {
    value: u16,
    extlen: u8,
    typ: u8,
}

fn write_all_cb(ctx: &IoprpgenCtx, buf: *const u8, size: u32) -> bool {
    (ctx.write_cb)(ctx.write_cb_userdata, ctx, buf, size) == size as i32
}

fn write_romdir_entry(ctx: &IoprpgenCtx, name: &str, extinfo_size: u16, data_size: u32) -> bool {
    let mut ent = RomdirEntryWire {
        name: [0; 10],
        extinfo_size,
        data_size,
    };
    // strlcpy(ent, name, 10): at most 9 chars + NUL.
    let bytes = name.as_bytes();
    let n = core::cmp::min(bytes.len(), 9);
    ent.name[..n].copy_from_slice(&bytes[..n]);
    write_all_cb(ctx, &ent as *const RomdirEntryWire as *const u8, core::mem::size_of_val(&ent) as u32)
}

fn padding_size(cur_entry_size: u32) -> u32 {
    // Upstream: ((((cur - 1) >> 4) + 1) << 4) - cur, unsigned;
    // a zero-size entry wraps to 0 padding. Preserved.
    ((((cur_entry_size.wrapping_sub(1)) >> 4).wrapping_add(1)) << 4).wrapping_sub(cur_entry_size)
}

/// `ioprpgen_write_ioprp`: generate the image into `ctx`'s
/// sink. Returns the total image size, or 0 on failure
/// (reserved entry name, or a short write).
pub fn ioprpgen_write_ioprp(ctx: &IoprpgenCtx, entries: &[IoprpgenEntry]) -> u32 {
    let mut entry_count: u32 = 0;
    for e in entries.iter() {
        if e.name == "RESET" || e.name == "ROMDIR" || e.name == "EXTINFO" {
            return 0;
        }
        entry_count += 1;
    }
    if !write_romdir_entry(ctx, "RESET", 0, 0) {
        return 0;
    }
    let romdir_size = 16 * (entry_count + 4);
    if !write_romdir_entry(ctx, "ROMDIR", 0, romdir_size) {
        return 0;
    }
    let mut total_size = romdir_size;
    let extinfo_size = 4 * entry_count;
    if !write_romdir_entry(ctx, "EXTINFO", 0, extinfo_size) {
        return 0;
    }
    for e in entries.iter() {
        if !write_romdir_entry(ctx, e.name, 4, e.data.len() as u32) {
            return 0;
        }
    }
    if !write_romdir_entry(ctx, "", 0, 0) {
        return 0;
    }
    {
        // These values are needed in order for UDNL to select
        // the module (upstream comment).
        let extinfo_entry = ExtinfoEntryWire {
            value: 0xFFFF,
            extlen: 0,
            typ: 2,
        };
        let mut cur_entry_size: u32 = 0;
        for _ in 0..entry_count {
            let cur_value_size =
                (ctx.write_cb)(ctx.write_cb_userdata, ctx, &extinfo_entry as *const _ as *const u8, core::mem::size_of_val(&extinfo_entry) as u32);
            if cur_value_size as u32 != core::mem::size_of_val(&extinfo_entry) as u32 {
                return 0;
            }
            cur_entry_size += cur_value_size as u32;
        }
        if cur_entry_size != extinfo_size {
            return 0;
        }
        total_size += cur_entry_size;
        let pad = padding_size(cur_entry_size);
        if !write_all_cb(ctx, core::ptr::null(), pad) {
            return 0;
        }
        total_size += pad;
    }
    for e in entries.iter() {
        let cur_entry_size = e.data.len() as u32;
        if !write_all_cb(ctx, e.data.as_ptr(), cur_entry_size) {
            return 0;
        }
        total_size += cur_entry_size;
        let pad = padding_size(cur_entry_size);
        if !write_all_cb(ctx, core::ptr::null(), pad) {
            return 0;
        }
        total_size += pad;
    }
    total_size
}
