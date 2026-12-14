//! Picture/sequence decoding state machine (port of ps2sdk
//! `libmpeg.c`, Academic Free License 2.0).
//!
//! The translation is deliberately close to the C: same header
//! parsers, same motion-vector arithmetic, same frame rotation
//! (forward/backward/aux) and display lag. Deviations are the
//! typed guards: output-buffer size and dimension caps are
//! checked before allocating/decoding, and the current-PTS
//! indirection is a plain zero (the ps2sdk sample never updates
//! it either).

use crate::ipu::*;
use crate::{BlockFn, Context, DecodeStatus, Inner, MpegError, MotionFn, Result};
use core::ptr;

const PT_I: i32 = 1;
const PT_P: i32 = 2;
const PT_B: i32 = 3;

const PS_TOP_FIELD: i32 = 1;
const PS_BOTTOM_FIELD: i32 = 2;
const PS_FRAME: i32 = 3;

const MBT_INTRA: i32 = 1;
const MBT_PATTERN: i32 = 2;
const MBT_MOTION_BACKWARD: i32 = 4;
const MBT_MOTION_FORWARD: i32 = 8;
const MBT_QUANT: i32 = 16;

const MC_FIELD: i32 = 1;
const MC_FRAME: i32 = 2;
const MC_16X8: i32 = 2;
const MC_DMV: i32 = 3;

const MV_FIELD: i32 = 0;
const MV_FRAME: i32 = 1;

const CODE_PIC_START: u32 = 0x0000_0100;
const CODE_SLICE_MIN: u32 = 0x0000_0101;
const CODE_SLICE_MAX: u32 = 0x0000_01af;
const CODE_USER_DATA: u32 = 0x0000_01b2;
const CODE_SEQ_HDR: u32 = 0x0000_01b3;
const CODE_EXTENSION: u32 = 0x0000_01b5;
const CODE_SEQ_END: u32 = 0x0000_01b7;
const CODE_GRP_START: u32 = 0x0000_01b8;

const XID_SEQUENCE: i32 = 1;
const XID_DISPLAY: i32 = 2;
const XID_QMATRIX: i32 = 3;
const XID_COPYRIGHT: i32 = 4;
const XID_PIC_DSP: i32 = 7;
const XID_PIC_COD: i32 = 8;

// Exact fractions as in libmpeg.c (including its 23*1000/1001).
const FRAME_RATE: [f32; 16] = [
    0.0,
    (23.0 * 1000.0) / 1001.0,
    24.0,
    25.0,
    (30.0 * 1000.0) / 1001.0,
    30.0,
    50.0,
    (60.0 * 1000.0) / 1001.0,
    60.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
];

type Pmv = [[[i32; 2]; 2]; 2];
type MvFs = [[i32; 2]; 2];

fn luma_op(i: usize) -> MotionFn {
    const TABLE: [MotionFn; 8] = [
        crate::_MPEG_put_luma,
        crate::_MPEG_put_luma_X,
        crate::_MPEG_put_luma_Y,
        crate::_MPEG_put_luma_XY,
        crate::_MPEG_avg_luma,
        crate::_MPEG_avg_luma_X,
        crate::_MPEG_avg_luma_Y,
        crate::_MPEG_avg_luma_XY,
    ];
    TABLE[i]
}

fn chroma_op(i: usize) -> MotionFn {
    const TABLE: [MotionFn; 8] = [
        crate::_MPEG_put_chroma,
        crate::_MPEG_put_chroma_X,
        crate::_MPEG_put_chroma_Y,
        crate::_MPEG_put_chroma_XY,
        crate::_MPEG_avg_chroma,
        crate::_MPEG_avg_chroma_X,
        crate::_MPEG_avg_chroma_Y,
        crate::_MPEG_avg_chroma_XY,
    ];
    TABLE[i]
}

fn put_block_op(i: usize) -> BlockFn {
    const TABLE: [BlockFn; 3] = [
        crate::_MPEG_put_block_il,
        crate::_MPEG_put_block_fr,
        crate::_MPEG_put_block_fl,
    ];
    TABLE[i]
}

fn add_block_op(field: i32, filed: i32) -> BlockFn {
    match (field, filed) {
        (0, 0) => crate::_MPEG_add_block_frfr,
        (0, _) => crate::_MPEG_add_block_frfl,
        _ => crate::_MPEG_add_block_ilfl,
    }
}

fn uncached_mut<T>(p: *mut T) -> *mut T {
    (p as usize | 0x2000_0000) as *mut T
}

/// `MPEG_Initialize` state reset (without the core init).
pub(crate) fn reset_context(ctx: &mut Context) {
    let si_default = crate::SequenceInfoRepr::default();
    *ctx = Context::default();
    ctx.si = si_default;
    ctx.si.profile = -1;
    ctx.si.level = -1;
    ctx.si.chroma_format = 1;
    ctx.si.video_format = 5;
    ctx.mc[0].p_spr_blk = 0x7000_0000 as *mut u8;
    ctx.mc[0].p_spr_res = 0x7000_0300 as *mut u8;
    ctx.mc[0].p_spr_mc = 0x7000_0600 as *mut u8;
    ctx.mc[1].p_spr_blk = 0x7000_1e00 as *mut u8;
    ctx.mc[1].p_spr_res = 0x7000_2100 as *mut u8;
    ctx.mc[1].p_spr_mc = 0x7000_2400 as *mut u8;
}

fn free_arena(inner: &mut Inner) {
    let ctx = &mut inner.ctx;
    if !ctx.frame_arena.is_null() {
        if let Ok(layout) = core::alloc::Layout::from_size_align(inner.arena_size, 64) {
            unsafe { alloc::alloc::dealloc(ctx.frame_arena, layout) };
        }
        ctx.frame_arena = ptr::null_mut();
        ctx.fwd_frame = ptr::null_mut();
        ctx.bck_frame = ptr::null_mut();
        ctx.aux_frame = ptr::null_mut();
        ctx.cur_frame = ptr::null_mut();
        ctx.mbxy = ptr::null_mut();
        inner.arena_size = 0;
    }
}

/// `_destroy_seq`.
pub(crate) fn destroy_seq(inner: &mut Inner) {
    inner.first_picture = true;
    free_arena(inner);
    inner.ctx.mb_width = 0;
    inner.ctx.mb_height = 0;
}

fn init_seq(inner: &mut Inner, out_len: usize) -> Result<()> {
    let ctx = &mut inner.ctx;
    if ctx.f_mpeg2 == 0 {
        ctx.f_prog_seq = 1;
        ctx.pict_struct = PS_FRAME;
        ctx.f_fp_frm_dct = 1;
    }
    let (w, h) = (ctx.si.width, ctx.si.height);
    if w <= 0 || h <= 0 || w > 2048 || h > 2048 {
        return Err(MpegError::InvalidStream);
    }
    let mb_width = (w + 15) / 16;
    let mb_height = if ctx.f_mpeg2 != 0 && ctx.f_prog_seq == 0 {
        2 * ((h + 31) / 32)
    } else {
        (h + 15) / 16
    };
    let mb_count = mb_width * mb_height;
    if (mb_count as usize) * 1024 > out_len {
        return Err(MpegError::OutputTooSmall);
    }

    if mb_width != ctx.mb_width || mb_height != ctx.mb_height {
        if !ctx.fwd_frame.is_null() {
            destroy_seq(inner);
        }
        let ctx = &mut inner.ctx;
        ctx.mb_width = mb_width;
        ctx.mb_height = mb_height;
        ctx.si.width = mb_width << 4;
        ctx.si.height = mb_height << 4;
        ctx.mb_stride = mb_width * (core::mem::size_of::<MacroBlock8>() as i32);
        let l_size =
            mb_width * (mb_height + 1) * (core::mem::size_of::<MacroBlock8>() as i32)
                + (core::mem::size_of::<MacroBlock8>() as i32);
        ctx.mb_count = mb_count;
        let alloc_size = (l_size as usize)
            .checked_mul(3)
            .and_then(|v| v.checked_add((mb_count as usize) * core::mem::size_of::<MbXy>()))
            .ok_or(MpegError::InvalidStream)?;
        let layout =
            core::alloc::Layout::from_size_align(alloc_size, 64).map_err(|_| MpegError::NoMemory)?;
        let arena = unsafe { alloc::alloc::alloc_zeroed(layout) };
        if arena.is_null() {
            return Err(MpegError::NoMemory);
        }
        inner.arena_size = alloc_size;
        ctx.frame_arena = arena;
        ctx.fwd_frame = arena as *mut MacroBlock8;
        let mut p = unsafe { arena.add(l_size as usize) };
        ctx.bck_frame = p as *mut MacroBlock8;
        p = unsafe { p.add(l_size as usize) };
        ctx.aux_frame = p as *mut MacroBlock8;
        p = unsafe { p.add(l_size as usize) };
        ctx.mbxy = p as *mut MbXy;
        for i in 0..mb_count {
            unsafe {
                let slot = ctx.mbxy.add(i as usize);
                (*slot).x = (i % mb_width) as u8;
                (*slot).y = (i / mb_width) as u8;
            }
        }
    }
    Ok(())
}

// ---- header parsing ----

fn get_hdr(ctx: &mut Context) -> i32 {
    loop {
        let code = next_start_code();
        get_bits(32);
        match code {
            CODE_SEQ_HDR => {
                seq_header(ctx);
            }
            CODE_GRP_START => gop_header(ctx),
            CODE_PIC_START => {
                pic_header(ctx);
                return 1;
            }
            CODE_SEQ_END => return 0,
            _ => {}
        }
    }
}

fn seq_header(ctx: &mut Context) {
    ctx.si.width = get_bits(12) as i32;
    ctx.si.height = get_bits(12) as i32;
    get_bits(4);
    ctx.fr_code = get_bits(4) as i32;
    ctx.si.ms_per_frame = (1000.0 / FRAME_RATE[(ctx.fr_code as usize) & 0xf] + 0.5) as i32;
    get_bits(18);
    get_bits(1);
    get_bits(10);
    get_bits(1);
    if get_bits(1) != 0 {
        set_qm(0);
    } else {
        set_def_qm();
    }
    if get_bits(1) != 0 {
        set_qm(1);
    } else {
        set_def_qm();
    }
    ext_and_ud(ctx);
}

fn gop_header(ctx: &mut Context) {
    get_bits(27);
    ext_and_ud(ctx);
}

fn pic_header(ctx: &mut Context) {
    get_bits(10);
    let pic_ct = get_bits(3) as i32;
    get_bits(16);
    if pic_ct == PT_P || pic_ct == PT_B {
        ctx.fpf_vector = get_bits(1) as i32;
        ctx.fwd_f_code = get_bits(3) as i32;
    }
    if pic_ct == PT_B {
        ctx.fpb_vector = get_bits(1) as i32;
        ctx.bck_f_code = get_bits(3) as i32;
    }
    xtra_bitinf();
    ext_and_ud(ctx);
    ctx.pict_coding_type = pic_ct;
    set_pct(pic_ct as u32);
}

fn xtra_bitinf() {
    while get_bits(1) != 0 {
        get_bits(8);
    }
}

fn ext_and_ud(ctx: &mut Context) {
    let mut code = next_start_code();
    while code == CODE_EXTENSION || code == CODE_USER_DATA {
        if code == CODE_EXTENSION {
            get_bits(32);
            let xid = get_bits(4) as i32;
            match xid {
                XID_SEQUENCE => ext_seq(ctx),
                XID_DISPLAY => ext_seq_dsp(ctx),
                XID_QMATRIX => ext_qnt_mtx(ctx),
                XID_COPYRIGHT => ext_cpy_rgt(ctx),
                XID_PIC_DSP => ext_pic_dsp(ctx),
                XID_PIC_COD => ext_pic_cod(ctx),
                _ => {}
            }
            code = next_start_code();
        } else {
            get_bits(32);
            code = next_start_code();
        }
    }
}

fn ext_seq(ctx: &mut Context) {
    ctx.f_mpeg2 = 1;
    // *R_EE_IPU_CTRL &= 0xFF7FFFFF (MPEG2 mode bit).
    let ctrl = unsafe { ptr::read_volatile(crate::ipu::IPU_CTRL_ADDR as *const u32) };
    unsafe { ptr::write_volatile(crate::ipu::IPU_CTRL_ADDR as *mut u32, ctrl & 0xff7f_ffff) };

    let prof_level = get_bits(8) as i32;
    ctx.f_prog_seq = get_bits(1) as i32;
    ctx.si.chroma_format = get_bits(2) as i32;
    let h_sz_x = get_bits(2) as i32;
    let v_sz_x = get_bits(2) as i32;
    get_bits(22);
    let fr_n = get_bits(2) as i32;
    let fr_d = get_bits(5) as i32;
    ctx.si.ms_per_frame = (1000.0
        / (FRAME_RATE[(ctx.fr_code as usize) & 0xf]
            * ((fr_n as f32 + 1.0) / (fr_d as f32 + 1.0)))
        + 0.5) as i32;

    if (prof_level >> 7) & 1 != 0 {
        if prof_level & 15 == 5 {
            ctx.si.profile = 133;
            ctx.si.level = 8;
        } else {
            ctx.si.profile = -1;
            ctx.si.level = -1;
        }
    } else {
        ctx.si.profile = prof_level >> 4;
        ctx.si.level = prof_level & 0xf;
    }
    ctx.si.width = (h_sz_x << 12) | (ctx.si.width & 0x0fff);
    ctx.si.height = (v_sz_x << 12) | (ctx.si.height & 0x0fff);
}

fn ext_seq_dsp(ctx: &mut Context) {
    ctx.si.video_format = get_bits(3) as i32;
    if get_bits(1) != 0 {
        get_bits(24);
    }
    get_bits(29);
}

fn ext_qnt_mtx(_ctx: &mut Context) {
    if get_bits(1) != 0 {
        set_qm(0);
    }
    if get_bits(1) != 0 {
        set_qm(1);
    }
    if get_bits(1) != 0 {
        for _ in 0..16 {
            get_bits(32);
        }
    }
    if get_bits(1) != 0 {
        for _ in 0..16 {
            get_bits(32);
        }
    }
}

fn ext_cpy_rgt(_ctx: &mut Context) {
    get_bits(32);
    get_bits(32);
    get_bits(20);
}

fn ext_pic_dsp(ctx: &mut Context) {
    let n_fco = if ctx.f_prog_seq != 0 {
        if ctx.f_rep_ff != 0 {
            if ctx.f_top_ff != 0 {
                3
            } else {
                2
            }
        } else {
            1
        }
    } else if ctx.pict_struct != PS_FRAME {
        1
    } else if ctx.f_rep_ff != 0 {
        3
    } else {
        2
    };
    for _ in 0..n_fco {
        get_bits(16);
        get_bits(1);
        get_bits(16);
        get_bits(1);
    }
}

fn ext_pic_cod(ctx: &mut Context) {
    ctx.f_code[0][0] = get_bits(4) as i32;
    ctx.f_code[0][1] = get_bits(4) as i32;
    ctx.f_code[1][0] = get_bits(4) as i32;
    ctx.f_code[1][1] = get_bits(4) as i32;
    set_idcp();
    ctx.pict_struct = get_bits(2) as i32;
    ctx.f_top_ff = get_bits(1) as i32;
    ctx.f_fp_frm_dct = get_bits(1) as i32;
    ctx.f_cons_mv = get_bits(1) as i32;
    set_qstivfas();
    ctx.f_rep_ff = get_bits(1) as i32;
    get_bits(2);
    if get_bits(1) != 0 {
        get_bits(20);
    }
}

// ---- picture decode driver ----

pub(crate) fn decode_next(inner: &mut Inner, out: &mut [u8]) -> Result<DecodeStatus> {
    if inner.first_picture {
        get_first_picture(inner, out)
    } else {
        get_next_picture(inner, out)
    }
}

fn get_first_picture(inner: &mut Inner, out: &mut [u8]) -> Result<DecodeStatus> {
    if get_hdr(&mut inner.ctx) == 0 {
        return Ok(DecodeStatus::EndOfStream);
    }
    inner.ctx.si.frame_count = 0;
    init_seq(inner, out.len())?;
    picture_data(inner);
    if inner.ctx.pict_struct != PS_FRAME {
        inner.ctx.f_sec_field ^= 1;
    }
    inner.first_picture = false;
    if inner.ctx.f_sec_field == 0 {
        inner.ctx.si.frame_count += 1;
    }
    get_next_picture(inner, out)
}

fn get_next_picture(inner: &mut Inner, out: &mut [u8]) -> Result<DecodeStatus> {
    loop {
        if get_hdr(&mut inner.ctx) == 0 {
            inner.first_picture = true;
            return Ok(DecodeStatus::EndOfStream);
        }
        picture_data(inner);
        let ctx = &mut inner.ctx;
        let mut lf_pic = 0;
        if (ctx.pict_struct == PS_FRAME || ctx.f_sec_field != 0) && ctx.si.frame_count != 0 {
            let src = if ctx.pict_coding_type == PT_B {
                ctx.aux_frame
            } else {
                ctx.fwd_frame
            };
            lf_pic = csc_image(src as *const u8, out.as_mut_ptr(), ctx.mb_count);
        }
        if ctx.pict_struct != PS_FRAME {
            ctx.f_sec_field ^= 1;
        }
        if ctx.f_sec_field == 0 {
            ctx.si.frame_count += 1;
        }
        if lf_pic != 0 {
            return Ok(DecodeStatus::Frame {
                width: ctx.si.width.max(0) as u32,
                height: ctx.si.height.max(0) as u32,
            });
        }
    }
}

fn do_next_mc_impl(ctx: &mut Context) {
    let idx = (ctx.cur_mc ^ 1) as usize;
    let motions_ptr = &mut ctx.mc[idx] as *mut crate::ipu::Motions;
    let mut i = 0usize;
    loop {
        let motion = unsafe { &mut (*motions_ptr).motion[i] };
        if motion.mc_luma.is_none() {
            break;
        }
        unsafe { crate::_MPEG_do_mc(motion as *mut crate::ipu::Motion) };
        i += 1;
    }
    let op = unsafe { (*motions_ptr).block_op.unwrap() };
    unsafe { op(motions_ptr) };
}

fn do_mc(inner: &mut Inner) {
    if inner.do_mc_first {
        inner.do_mc_first = false;
        return;
    }
    do_next_mc_impl(&mut inner.ctx);
}

fn picture_data(inner: &mut Inner) {
    let ctx = &mut inner.ctx;
    let mut mb_max = ctx.mb_width * ctx.mb_height;
    if ctx.pict_struct == PS_FRAME && ctx.f_sec_field != 0 {
        ctx.f_sec_field = 0;
    }
    if ctx.pict_coding_type == PT_B {
        ctx.cur_frame = ctx.aux_frame;
        ctx.aux_pts = 0;
    } else {
        if ctx.f_sec_field == 0 {
            let fwd = ctx.fwd_frame;
            let fwd_pts = ctx.fwd_pts;
            ctx.fwd_frame = ctx.bck_frame;
            ctx.fwd_pts = ctx.bck_pts;
            ctx.bck_frame = fwd;
            ctx.bck_pts = fwd_pts;
        }
        ctx.cur_frame = ctx.bck_frame;
        ctx.bck_pts = 0;
    }
    ctx.cur_frame_y = ctx.cur_frame as *mut u8;
    ctx.cur_frame_cbcr = unsafe { (ctx.cur_frame as *mut u8).add(256) };
    if ctx.pict_struct == PS_BOTTOM_FIELD {
        ctx.cur_frame_y = unsafe { ctx.cur_frame_y.add(16) };
        ctx.cur_frame_cbcr = unsafe { ctx.cur_frame_cbcr.add(8) };
    }
    if ctx.pict_struct != PS_FRAME {
        mb_max >>= 1;
    }
    ctx.cur_mc = 0;
    inner.do_mc_first = true;

    while slice(inner, mb_max) >= 0 {}

    wait_bdec();
    do_mc(inner);
}

// ---- motion vectors ----

fn decode_motion_vector(pred: &mut i32, r_size: i32, motion_code: i32, residual: i32, full_pel: i32) {
    let lim = 16 << r_size;
    let mut vec = if full_pel != 0 { *pred >> 1 } else { *pred };
    if motion_code > 0 {
        vec += ((motion_code - 1) << r_size) + residual + 1;
        if vec >= lim {
            vec -= lim + lim;
        }
    } else if motion_code < 0 {
        vec -= ((-motion_code - 1) << r_size) + residual + 1;
        if vec < -lim {
            vec += lim + lim;
        }
    }
    *pred = if full_pel != 0 { vec << 1 } else { vec };
}

fn dual_prime_vector(ctx: &Context, dmv: &mut [[i32; 2]; 2], dm_vector: &[i32; 2], mvx: i32, mvy: i32) {
    if ctx.pict_struct == PS_FRAME {
        if ctx.f_top_ff != 0 {
            dmv[0][0] = ((mvx + (mvx > 0) as i32) >> 1) + dm_vector[0];
            dmv[0][1] = ((mvy + (mvy > 0) as i32) >> 1) + dm_vector[1] - 1;
            dmv[1][0] = ((3 * mvx + (mvx > 0) as i32) >> 1) + dm_vector[0];
            dmv[1][1] = ((3 * mvy + (mvy > 0) as i32) >> 1) + dm_vector[1] + 1;
        } else {
            dmv[0][0] = ((3 * mvx + (mvx > 0) as i32) >> 1) + dm_vector[0];
            dmv[0][1] = ((3 * mvy + (mvy > 0) as i32) >> 1) + dm_vector[1] - 1;
            dmv[1][0] = ((mvx + (mvx > 0) as i32) >> 1) + dm_vector[0];
            dmv[1][1] = ((mvy + (mvy > 0) as i32) >> 1) + dm_vector[1] + 1;
        }
    } else {
        dmv[0][0] = ((mvx + (mvx > 0) as i32) >> 1) + dm_vector[0];
        dmv[0][1] = ((mvy + (mvy > 0) as i32) >> 1) + dm_vector[1];
        if ctx.pict_struct == PS_TOP_FIELD {
            dmv[0][1] -= 1;
        } else {
            dmv[0][1] += 1;
        }
    }
}

fn motion_vector(
    ctx: &mut Context,
    pmv: &mut [i32; 2],
    dm_vector: &mut [i32; 2],
    hr_size: i32,
    vr_size: i32,
    dmv: i32,
    mv_scale: i32,
    full_pel: i32,
) {
    let mut motion_code = get_motion_code();
    let residual = if hr_size != 0 && motion_code != 0 {
        get_bits(hr_size as u32) as i32
    } else {
        0
    };
    decode_motion_vector(&mut pmv[0], hr_size, motion_code, residual, full_pel);
    if dmv != 0 {
        dm_vector[0] = get_dm_vector();
    }
    ctx.f_error = (motion_code == -32768) as i32;

    motion_code = get_motion_code();
    let residual = if vr_size != 0 && motion_code != 0 {
        get_bits(vr_size as u32) as i32
    } else {
        0
    };
    if mv_scale != 0 {
        pmv[1] >>= 1;
    }
    decode_motion_vector(&mut pmv[1], vr_size, motion_code, residual, full_pel);
    if mv_scale != 0 {
        pmv[1] <<= 1;
    }
    if dmv != 0 {
        dm_vector[1] = get_dm_vector();
    }
    ctx.f_error = (motion_code == -32768) as i32;
}

#[allow(clippy::too_many_arguments)]
fn motion_vectors(
    ctx: &mut Context,
    pmv: &mut Pmv,
    dm_vector: &mut [i32; 2],
    mvfs: &mut MvFs,
    s: usize,
    n_mv: i32,
    mv_fmt: i32,
    hr_size: i32,
    vr_size: i32,
    dmv: i32,
    mv_scale: i32,
) {
    if n_mv == 1 {
        if mv_fmt == MV_FIELD && dmv == 0 {
            let v = get_bits(1) as i32;
            mvfs[1][s] = v;
            mvfs[0][s] = v;
        }
        let p = &mut pmv[0][s];
        motion_vector(ctx, p, dm_vector, hr_size, vr_size, dmv, mv_scale, 0);
        pmv[1][s] = pmv[0][s];
    } else {
        mvfs[0][s] = get_bits(1) as i32;
        let p = &mut pmv[0][s];
        motion_vector(ctx, p, dm_vector, hr_size, vr_size, dmv, mv_scale, 0);
        mvfs[1][s] = get_bits(1) as i32;
        let p = &mut pmv[1][s];
        motion_vector(ctx, p, dm_vector, hr_size, vr_size, dmv, mv_scale, 0);
    }
}

fn dec_mb(
    ctx: &mut Context,
    pmv: &mut Pmv,
    mvfs: &mut MvFs,
    dm_vector: &mut [i32; 2],
) -> Option<(i32, i32)> {
    let mut motion_type = 0i32;
    let mb_type = get_mb_type();
    if mb_type == 0 {
        return None;
    }
    let intra = mb_type & MBT_INTRA;
    if mb_type & (MBT_MOTION_FORWARD | MBT_MOTION_BACKWARD) != 0 {
        if ctx.pict_struct == PS_FRAME {
            motion_type = if ctx.f_fp_frm_dct != 0 {
                MC_FRAME
            } else {
                get_bits(2) as i32
            };
        } else {
            motion_type = get_bits(2) as i32;
        }
    } else if intra != 0 && ctx.f_cons_mv != 0 {
        motion_type = if ctx.pict_struct == PS_FRAME {
            MC_FRAME
        } else {
            MC_FIELD
        };
    }

    let (n_mv, mv_fmt) = if ctx.pict_struct == PS_FRAME {
        (
            if motion_type == MC_FIELD { 2 } else { 1 },
            if motion_type == MC_FRAME { MV_FRAME } else { MV_FIELD },
        )
    } else {
        (if motion_type == MC_16X8 { 2 } else { 1 }, MV_FIELD)
    };
    let dmv = (motion_type == MC_DMV) as i32;
    let mv_scale = (mv_fmt == MV_FIELD && ctx.pict_struct == PS_FRAME) as i32;
    let dc_type = if ctx.pict_struct == PS_FRAME
        && ctx.f_fp_frm_dct == 0
        && (mb_type & (MBT_PATTERN | MBT_INTRA)) != 0
    {
        get_bits(1) as i32
    } else {
        0
    };

    if mb_type & MBT_QUANT != 0 {
        ctx.q_scale = get_bits(5) as i32;
    }
    if mb_type & MBT_MOTION_FORWARD != 0 || (intra != 0 && ctx.f_cons_mv != 0) {
        if ctx.f_mpeg2 != 0 {
            let (a, b) = (ctx.f_code[0][0] - 1, ctx.f_code[0][1] - 1);
            motion_vectors(ctx, pmv, dm_vector, mvfs, 0, n_mv, mv_fmt, a, b, dmv, mv_scale);
        } else {
            let sz = ctx.fwd_f_code - 1;
            let fpv = ctx.fpf_vector;
            let p = &mut pmv[0][0];
            motion_vector(ctx, p, dm_vector, sz, sz, 0, 0, fpv);
        }
    }
    if ctx.f_error != 0 {
        return None;
    }
    if mb_type & MBT_MOTION_BACKWARD != 0 {
        if ctx.f_mpeg2 != 0 {
            let (a, b) = (ctx.f_code[1][0] - 1, ctx.f_code[1][1] - 1);
            motion_vectors(ctx, pmv, dm_vector, mvfs, 1, n_mv, mv_fmt, a, b, 0, mv_scale);
        } else {
            let sz = ctx.bck_f_code - 1;
            let fpv = ctx.fpb_vector;
            let p = &mut pmv[0][1];
            motion_vector(ctx, p, dm_vector, sz, sz, 0, 0, fpv);
        }
    }
    if ctx.f_error != 0 {
        return None;
    }
    if intra != 0 && ctx.f_cons_mv != 0 {
        get_bits(1);
    }
    if mb_type & (MBT_INTRA | MBT_PATTERN) != 0 {
        let spr = unsafe { (*ctx.cur_motions).p_spr_blk };
        bdec(intra, ctx.f_dc_rst, dc_type, ctx.q_scale, spr);
    }
    ctx.f_dc_rst = (intra == 0) as i32;

    if intra != 0 && ctx.f_cons_mv == 0 {
        pmv[0][0] = [0, 0];
        pmv[1][0] = [0, 0];
        pmv[0][1] = [0, 0];
        pmv[1][1] = [0, 0];
    }
    if ctx.pict_coding_type == PT_P && mb_type & (MBT_MOTION_FORWARD | MBT_INTRA) == 0 {
        pmv[0][0] = [0, 0];
        pmv[1][0] = [0, 0];
        if ctx.pict_struct == PS_FRAME {
            motion_type = MC_FRAME;
        } else {
            motion_type = MC_FIELD;
            mvfs[0][0] = (ctx.pict_struct == PS_BOTTOM_FIELD) as i32;
        }
    }
    Some((mb_type, motion_type))
}

fn get_ref(
    ctx: &mut Context,
    mb_src: *mut MacroBlock8,
    x: i32,
    ny: i32,
    dx: i32,
    dy: i32,
    h: i32,
    f_src: i32,
    f_dst: i32,
    af_avg: i32,
) {
    let f_int = (h & 8) >> 3;
    let dxy = ((dy & 1) << 1) | (dx & 1);
    let uvxy = ((dx & 2) >> 1) | (dy & 2);
    let src_x = x + (dx >> 1);
    let src_y = ((ny + (dy >> 1)) << f_int) + f_src;
    let mut mbx = src_x >> 4;
    let mut mby = src_y >> 4;
    let af_avg = af_avg << 2;

    // EE asm clamp (see libmpeg.c): both axes clamped to their
    // own macroblock-range bounds.
    mbx = mbx.clamp(0, ctx.mb_width - 1);
    mby = mby.clamp(0, ctx.mb_height - 1);

    let motions = unsafe { &mut *ctx.cur_motions };
    let idx = motions.n_motions as usize;
    if idx >= 7 {
        return;
    }
    motions.n_motions += 1;
    let motion = &mut motions.motion[idx];
    motion.p_src = unsafe { mb_src.add((mbx + mby * ctx.mb_width) as usize).cast::<u8>() };
    motion.p_dst_y =
        unsafe { (motions.p_spr_res as *mut u8).add((f_dst << 5) as usize) as *mut i16 };
    motion.p_dst_cbcr =
        unsafe { (motions.p_spr_res as *mut u8).add(512 + (f_dst << 3) as usize) as *mut i16 };
    motion.x = src_x & 0xf;
    motion.y = src_y & 0xf;
    motion.h = h;
    motion.f_int = f_int;
    motion.field = f_src;
    motion.mc_luma = Some(luma_op((dxy + af_avg) as usize));
    motion.mc_chroma = Some(chroma_op((uvxy + af_avg) as usize));
}

fn get_refs(
    ctx: &mut Context,
    bx: i32,
    by: i32,
    mb_type: i32,
    motion_type: i32,
    pmv: &Pmv,
    mvfs: &MvFs,
    dm_vector: &[i32; 2],
) {
    let mut lf_add = 0;
    unsafe {
        (*ctx.cur_motions).n_motions = 0;
    }

    if mb_type & MBT_MOTION_FORWARD != 0 || ctx.pict_coding_type == PT_P {
        if ctx.pict_struct == PS_FRAME {
            if motion_type == MC_FRAME || mb_type & MBT_MOTION_FORWARD == 0 {
                get_ref(ctx, ctx.fwd_frame, bx, by, pmv[0][0][0], pmv[0][0][1], 16, 0, 0, 0);
            } else if motion_type == MC_FIELD {
                get_ref(ctx, ctx.fwd_frame, bx, by >> 1, pmv[0][0][0], pmv[0][0][1] >> 1, 8, mvfs[0][0], 0, 0);
                get_ref(ctx, ctx.fwd_frame, bx, by >> 1, pmv[1][0][0], pmv[1][0][1] >> 1, 8, mvfs[1][0], 8, 0);
            } else if motion_type == MC_DMV {
                let mut ldmv = [[0i32; 2]; 2];
                dual_prime_vector(ctx, &mut ldmv, dm_vector, pmv[0][0][0], pmv[0][0][1] >> 1);
                get_ref(ctx, ctx.fwd_frame, bx, by >> 1, pmv[0][0][0], pmv[0][0][1] >> 1, 8, 0, 0, 0);
                get_ref(ctx, ctx.fwd_frame, bx, by >> 1, ldmv[0][0], ldmv[0][1], 8, 1, 0, 1);
                get_ref(ctx, ctx.fwd_frame, bx, by >> 1, pmv[0][0][0], pmv[0][0][1] >> 1, 8, 1, 8, 0);
                get_ref(ctx, ctx.fwd_frame, bx, by >> 1, ldmv[1][0], ldmv[1][1], 8, 0, 8, 1);
            }
        } else {
            let cur_field = (ctx.pict_struct == PS_BOTTOM_FIELD) as i32;
            let mut src = ctx.fwd_frame;
            if ctx.pict_coding_type == PT_P && ctx.f_sec_field != 0 && cur_field != mvfs[0][0] {
                src = ctx.bck_frame;
            }
            if motion_type == MC_FIELD || mb_type & MBT_MOTION_FORWARD == 0 {
                get_ref(ctx, src, bx, by, pmv[0][0][0], pmv[0][0][1], 8, mvfs[0][0], 0, 0);
                get_ref(ctx, src, bx, by + 8, pmv[0][0][0], pmv[0][0][1], 8, mvfs[0][0], 8, 0);
            } else if motion_type == MC_16X8 {
                get_ref(ctx, src, bx, by, pmv[0][0][0], pmv[0][0][1], 8, mvfs[0][0], 0, 0);
                let mut src2 = ctx.fwd_frame;
                if ctx.pict_coding_type == PT_P && ctx.f_sec_field != 0 && cur_field != mvfs[1][0] {
                    src2 = ctx.bck_frame;
                }
                get_ref(ctx, src2, bx, by + 8, pmv[1][0][0], pmv[1][0][1], 8, mvfs[1][0], 8, 0);
            } else if motion_type == MC_DMV {
                let src2 = if ctx.f_sec_field != 0 { ctx.bck_frame } else { ctx.fwd_frame };
                let mut ldmv = [[0i32; 2]; 2];
                dual_prime_vector(ctx, &mut ldmv, dm_vector, pmv[0][0][0], pmv[0][0][1]);
                get_ref(ctx, ctx.fwd_frame, bx, by, pmv[0][0][0], pmv[0][0][1], 16, cur_field, 0, 0);
                get_ref(ctx, src2, bx, by, ldmv[0][0], ldmv[0][1], 16, 1 - cur_field, 1, 1);
            }
        }
        lf_add = 1;
    }

    if mb_type & MBT_MOTION_BACKWARD != 0 {
        if ctx.pict_struct == PS_FRAME {
            if motion_type == MC_FRAME {
                get_ref(ctx, ctx.bck_frame, bx, by, pmv[0][1][0], pmv[0][1][1], 16, 0, 0, lf_add);
            } else {
                get_ref(ctx, ctx.bck_frame, bx, by >> 1, pmv[0][1][0], pmv[0][1][1] >> 1, 8, mvfs[0][1], 0, lf_add);
                get_ref(ctx, ctx.bck_frame, bx, by >> 1, pmv[1][1][0], pmv[1][1][1] >> 1, 8, mvfs[1][1], 8, lf_add);
            }
        } else if motion_type == MC_FIELD {
            get_ref(ctx, ctx.bck_frame, bx, by, pmv[0][1][0], pmv[0][1][1], 8, mvfs[0][1], 0, lf_add);
            get_ref(ctx, ctx.bck_frame, bx, by + 8, pmv[0][1][0], pmv[0][1][1], 8, mvfs[0][1], 8, lf_add);
        } else if motion_type == MC_16X8 {
            get_ref(ctx, ctx.bck_frame, bx, by, pmv[0][1][0], pmv[0][1][1], 8, mvfs[0][1], 0, lf_add);
            get_ref(ctx, ctx.bck_frame, bx, by + 8, pmv[1][1][0], pmv[1][1][1], 8, mvfs[1][1], 8, lf_add);
        }
    }

    let (spr_mc, n_motions, width) = unsafe {
        let m = &*ctx.cur_motions;
        (m.p_spr_mc as *mut MacroBlock8, m.n_motions as i64, ctx.mb_width)
    };
    let motions_ptr = unsafe { &mut (*ctx.cur_motions).motion[0] as *mut Motion };
    dma_ref_image(spr_mc, motions_ptr, n_motions, width);
}

fn mpeg2_mc(
    ctx: &mut Context,
    mba: i32,
    mb_type: i32,
    motion_type: i32,
    pmv: &Pmv,
    mvfs: &MvFs,
    dm_vector: &[i32; 2],
    mbai: i32,
) {
    let (bx0, by0) = unsafe {
        let s = ctx.mbxy.add(mba as usize);
        ((*s).x as i32, (*s).y as i32)
    };
    let field = (ctx.pict_struct != PS_FRAME) as i32;
    let offset =
        (by0 * (ctx.mb_width << field) + bx0) * (core::mem::size_of::<MacroBlock8>() as i32);
    let intra = mb_type & MBT_INTRA;
    let no_skip = mbai == 1;
    let filed_mv = (motion_type & MC_FIELD) != 0;

    {
        let motions = unsafe { &mut *ctx.cur_motions };
        motions.stride = ctx.mb_stride;
        motions.p_mb_dst_y = uncached_mut(unsafe { ctx.cur_frame_y.add(offset as usize) });
        motions.p_mb_dst_cbcr = uncached_mut(unsafe { ctx.cur_frame_cbcr.add(offset as usize) });
    }
    let bx = bx0 << 4;
    let by = by0 << 4;

    if intra == 0 {
        get_refs(ctx, bx, by, mb_type, motion_type, pmv, mvfs, dm_vector);
        let motions = unsafe { &mut *ctx.cur_motions };
        if no_skip && mb_type & MBT_PATTERN != 0 {
            motions.block_op = Some(add_block_op(field, filed_mv as i32));
        } else {
            motions.p_src = motions.p_spr_res;
            let idx = if field == 0 {
                if no_skip && filed_mv {
                    2
                } else {
                    1
                }
            } else {
                0
            };
            motions.block_op = Some(put_block_op(idx));
        }
    } else {
        let motions = unsafe { &mut *ctx.cur_motions };
        motions.motion[0].mc_luma = None;
        motions.p_src = motions.p_spr_blk;
        let idx = if field != 0 { 0 } else { 1 };
        motions.block_op = Some(put_block_op(idx));
    }
}

fn slice(inner: &mut Inner, mba_max: i32) -> i32 {
    let mut pmv: Pmv = [[[0; 2]; 2]; 2];
    let mut mvfs: MvFs = [[0; 2]; 2];
    let mut dm_vector = [0i32; 2];

    let ctx = &mut inner.ctx;
    ctx.f_error = 0;
    let code = next_start_code();
    if code < CODE_SLICE_MIN || code > CODE_SLICE_MAX {
        return -1;
    }
    get_bits(32);
    ctx.q_scale = get_bits(5) as i32;
    if get_bits(1) != 0 {
        get_bits(8);
        xtra_bitinf();
    }
    let mut last_mb_type = 0i32;
    let mut mbai = get_mbai();
    if mbai == 0 {
        return 0;
    }
    let mut mba = ((code & 0xff) as i32 - 1) * ctx.mb_width + mbai - 1;
    ctx.f_dc_rst = 1;
    mbai = ctx.f_dc_rst;
    pmv = [[[0; 2]; 2]; 2];

    'outer: loop {
        let ctx = &mut inner.ctx;
        ctx.cur_motions = &mut ctx.mc[ctx.cur_mc as usize] as *mut crate::ipu::Motions;

        if mba >= mba_max || wait_bdec() == 0 {
            return -1;
        }

        if mbai == 0 {
            if show_bits(23) == 0 || ctx.f_error != 0 {
                break 'outer;
            }
            mbai = get_mbai();
            if mbai == 0 {
                break 'outer;
            }
        }

        if mba >= mba_max {
            return -1;
        }

        let (mb_type, motion_type) = if mbai == 1 {
            match dec_mb(ctx, &mut pmv, &mut mvfs, &mut dm_vector) {
                Some(v) => {
                    last_mb_type = v.0;
                    v
                }
                None => break 'outer,
            }
        } else {
            ctx.f_dc_rst = 1;
            if ctx.pict_coding_type == PT_P {
                pmv[0][0] = [0, 0];
                pmv[1][0] = [0, 0];
            }
            let mt = if ctx.pict_struct == PS_FRAME {
                MC_FRAME
            } else {
                mvfs[0][0] = (ctx.pict_struct == PS_BOTTOM_FIELD) as i32;
                mvfs[0][1] = (ctx.pict_struct == PS_BOTTOM_FIELD) as i32;
                MC_FIELD
            };
            // skipped macroblock: C keeps the previous macroblock
            // type with INTRA cleared.
            (last_mb_type & !MBT_INTRA, mt)
        };

        mpeg2_mc(ctx, mba, mb_type, motion_type, &pmv, &mvfs, &dm_vector, mbai);
        do_mc(inner);

        mba += 1;
        mbai -= 1;
        inner.ctx.cur_mc ^= 1;
        if mba >= mba_max {
            return -1;
        }
    }
    inner.ctx.f_error = 0;
    0
}
