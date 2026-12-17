//! Voice-manager API surface: VAB access, reverb helpers, damper and
//! the small `Ss*`/`SsUt*` wrappers (`src/vm/ut_*.c`, `vs_*.c`,
//! `vm_vsu.c`, `vm_doff.c`, `vm_don.c`, `vm_g.c`, `vm_noff.c`).

use prussia_iop_libspu2::consts::*;
use prussia_iop_libspu2::misc::{_spu_getInTransfer, _spu_setInTransfer, SpuIsTransferCompleted};
use prussia_iop_libspu2::reverb::{
    SpuSetReverbModeParam, SPU_REV_DELAYTIME, SPU_REV_DEPTHL, SPU_REV_DEPTHR, SPU_REV_FEEDBACK,
};
use prussia_iop_libspu2::voice_set::{
    SpuSetReverb, SpuSetTransferMode, SpuSetTransferStartAddr,
};
use prussia_iop_libspu2::memory::SpuFree;
use prussia_iop_libspu2::misc::SpuWrite;

use crate::state::st;
use crate::types::{ProgAtr, VabHdr};

/// `SsUtReverbOff` (`ut_roff.c`).
pub unsafe fn SsUtReverbOff() {
    SpuSetReverb(SPU_OFF);
}

/// `SsUtReverbOn` (`ut_ron.c`).
pub unsafe fn SsUtReverbOn() {
    SpuSetReverb(SPU_ON);
}

/// `_SsVmDamperOff` (`vm_doff.c`).
pub fn _SsVmDamperOff() {
    st()._svm_damper = 0;
}

/// `_SsVmDamperOn` (`vm_don.c`).
pub fn _SsVmDamperOn() {
    st()._svm_damper = 2;
}

/// `SsSetAutoKeyOffMode` (`vs_auto.c`).
pub fn SsSetAutoKeyOffMode(mode: i16) {
    st()._svm_auto_kof_mode = mode as u8;
}

/// `SsVabTransCompleted` (`vs_vtc.c`).
pub unsafe fn SsVabTransCompleted(immediate_flag: i16) -> i16 {
    SpuIsTransferCompleted(immediate_flag as i32) as i16
}

/// `SsUtSetReverbDelay` (`ut_rdel.c`).
pub unsafe fn SsUtSetReverbDelay(delay: i16) {
    st()._svm_rattr.delay = delay as i32;
    st()._svm_rattr.mask = SPU_REV_DELAYTIME;
    let attr = core::ptr::addr_of_mut!(st()._svm_rattr);
    SpuSetReverbModeParam(attr);
}

/// `SsUtSetReverbFeedback` (`ut_rfb.c`).
pub unsafe fn SsUtSetReverbFeedback(feedback: i16) {
    st()._svm_rattr.feedback = feedback as i32;
    st()._svm_rattr.mask = SPU_REV_FEEDBACK;
    let attr = core::ptr::addr_of_mut!(st()._svm_rattr);
    SpuSetReverbModeParam(attr);
}

/// `SsUtSetReverbDepth` (`ut_rdep.c`).
pub unsafe fn SsUtSetReverbDepth(ldepth: i16, rdepth: i16) {
    st()._svm_rattr.mask = SPU_REV_DEPTHL | SPU_REV_DEPTHR;
    st()._svm_rattr.depth.left = ((0x7FFFi32 * ldepth as i32) as i16 as i32 / 127) as i16;
    st()._svm_rattr.depth.right = ((0x7FFFi32 * rdepth as i32) as i16 as i32 / 127) as i16;
    let attr = core::ptr::addr_of_mut!(st()._svm_rattr);
    SpuSetReverbModeParam(attr);
}

/// `SsSetReservedVoice` (`vs_srv.c`).
pub fn SsSetReservedVoice(voices: i8) -> i8 {
    if (voices as u8).wrapping_sub(1) >= 0x18 {
        return -1;
    }
    st()._SsVmMaxVoice = voices as u8;
    voices
}

/// `SsUtGetVBaddrInSB` (`ut_gvba.c`).
pub unsafe fn SsUtGetVBaddrInSB(vab_id: i16) -> u32 {
    if vab_id as u16 >= 0x11 {
        return 0xFFFF_FFFF;
    }
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return 0xFFFF_FFFF;
    }
    *st()._svm_vab_start.as_ptr().add(vab_id as u16 as usize) as u32
}

/// `SsUtFlush` (`ut_f.c`).
pub unsafe fn SsUtFlush() {
    if st()._snd_ev_flag != 1 {
        st()._snd_ev_flag = 1;
        crate::vm::_SsVmFlush();
        st()._snd_ev_flag = 0;
    }
}

/// `vmNoiseOff` (`vm_noff.c`).
pub unsafe fn vmNoiseOff(vc: u8) {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    voice_struct.m_unk1d = 0;
    voice_struct.m_vag_idx = 0;
    voice_struct.m_pitch = 0;
}

/// `SsSetMono` (`vs_mono.c`).
pub fn SsSetMono() {
    st()._svm_stereo_mono = 1;
}

/// `SsSetStereo` (`vs_mono.c`).
pub fn SsSetStereo() {
    st()._svm_stereo_mono = 0;
}

/// `SsVabFakeBody` (`vs_vfb.c`).
pub unsafe fn SsVabFakeBody(vab_id: i16) -> i16 {
    if vab_id as u16 >= 0x11 {
        return -1;
    }
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 2 {
        return -1;
    }
    _spu_setInTransfer(0);
    *st()._svm_vab_used.as_mut_ptr().add(vab_id as u16 as usize) = 1;
    vab_id
}

/// `SsUtSetVabHdr` (`ut_svh.c`).
pub unsafe fn SsUtSetVabHdr(vab_id: i16, vab_hdr_ptr: *const VabHdr) -> i16 {
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return -1;
    }
    st()._svm_vh = *st()._svm_vab_vh.as_ptr().add(vab_id as u16 as usize);
    let vh = st()._svm_vh;
    (*vh).mvol = (*vab_hdr_ptr).mvol;
    (*vh).pan = (*vab_hdr_ptr).pan;
    // Upstream bug preserved: attr1 is written from attr2.
    (*vh).attr1 = (*vab_hdr_ptr).attr2;
    (*vh).attr2 = (*vab_hdr_ptr).attr2;
    0
}

/// `SsUtSetProgAtr` (`ut_spa.c`).
pub unsafe fn SsUtSetProgAtr(vab_id: i16, prog: i16, prog_attr_ptr: *const ProgAtr) -> i16 {
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return -1;
    }
    if _SsVmVSetUp(vab_id, prog) == -1 {
        return -1;
    }
    let pProg = st()._svm_pg.offset(prog as isize);
    (*pProg).mvol = (*prog_attr_ptr).mvol;
    (*pProg).prior = (*prog_attr_ptr).prior;
    (*pProg).mode = (*prog_attr_ptr).mode;
    (*pProg).mpan = (*prog_attr_ptr).mpan;
    (*pProg).attr = (*prog_attr_ptr).attr;
    0
}

/// `SsUtChangeADSR` (`ut_cadsr.c`).
pub unsafe fn SsUtChangeADSR(
    vc: i16,
    vab_id: i16,
    prog: i16,
    old_note: i16,
    adsr1: u16,
    adsr2: u16,
) -> i16 {
    if vc as u16 >= 24 {
        return -1;
    }
    let voice_struct = &*st()._svm_voice.as_ptr().add(vc as usize);

    if voice_struct.m_vab_id != vab_id
        || voice_struct.m_prog != prog
        || voice_struct.m_note != old_note
    {
        return -1;
    }
    st()._svm_sreg_buf[vc as usize].m_adsr1 = adsr1;
    st()._svm_sreg_buf[vc as usize].m_adsr2 = adsr2;
    st()._svm_sreg_dirty[vc as usize] |= 0x30;
    0
}

/// `SsUtGetProgAtr` (`ut_gpa.c`).
pub unsafe fn SsUtGetProgAtr(vab_id: i16, prog: i16, prog_attr_ptr: *mut ProgAtr) -> i16 {
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return -1;
    }
    if _SsVmVSetUp(vab_id, prog) == -1 {
        return -1;
    }
    let pProg = st()._svm_pg.offset(prog as isize);
    (*prog_attr_ptr).tones = (*pProg).tones;
    (*prog_attr_ptr).mvol = (*pProg).mvol;
    (*prog_attr_ptr).prior = (*pProg).prior;
    (*prog_attr_ptr).mode = (*pProg).mode;
    (*prog_attr_ptr).mpan = (*pProg).mpan;
    (*prog_attr_ptr).attr = (*pProg).attr;
    0
}

/// `SsUtGetVagAddr` (`ut_gvad.c`).
pub unsafe fn SsUtGetVagAddr(vab_id: i16, vag_id: i16) -> i32 {
    if _SsVmVSetUp(vab_id, 0) == -1 {
        return -1;
    }
    let m_vag_spu_addr = if (vag_id & 1) != 0 {
        (*st()._svm_pg.offset(((vag_id - 1) / 2) as isize)).m_vag_spu_addr_hi
    } else {
        (*st()._svm_pg.offset(((vag_id - 1) / 2) as isize)).m_vag_spu_addr_lo
    } as i32;
    let vab_id = st()._svm_cur.m_vab_id as usize;
    (m_vag_spu_addr << 4) | ((st().gVabOffet[vab_id] as i32) << 20)
}

/// `_SsVmVSetUp` (`vm_vsu.c`): select the VAB/program context.
pub unsafe fn _SsVmVSetUp(vab_id: i16, prog: i16) -> i32 {
    if vab_id as u16 >= 0x10 {
        return -1;
    }
    if *st()._svm_vab_used.as_ptr().add(vab_id as usize) != 1 {
        return -1;
    }
    if prog >= st().kMaxPrograms {
        return -1;
    }
    st()._svm_cur.m_vab_id = vab_id as u8;
    st()._svm_cur.m_program = prog as i8;
    st()._svm_tn = *st()._svm_vab_tn.as_ptr().add(vab_id as usize);
    st()._svm_vh = *st()._svm_vab_vh.as_ptr().add(vab_id as usize);
    st()._svm_pg = *st()._svm_vab_pg.as_ptr().add(vab_id as usize);
    st()._svm_cur.m_fake_program = (*st()._svm_pg.offset(prog as isize)).m_fake_prog_idx as i8;
    0
}

/// `SsVabTransBody` (`vs_vtb.c`).
pub unsafe fn SsVabTransBody(addr: *mut u8, vab_id: i16) -> i16 {
    if vab_id as u16 >= 0x11 || *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 2 {
        _spu_setInTransfer(0);
        return -1;
    }
    SpuSetTransferMode(SPU_TRANSFER_BY_DMA as i32);
    if SpuSetTransferStartAddr(*st()._svm_vab_start.as_ptr().add(vab_id as u16 as usize) as u32) == 0 {
        _spu_setInTransfer(0);
        return -1;
    }
    SpuWrite(
        addr,
        *st()._svm_vab_total.as_ptr().add(vab_id as u16 as usize) as u32,
    );
    *st()._svm_vab_used.as_mut_ptr().add(vab_id as u16 as usize) = 1;
    vab_id
}

/// `SsUtGetVagAddrFromTone` (`ut_gvaft.c`).
pub unsafe fn SsUtGetVagAddrFromTone(vab_id: i16, prog: i16, tone: i16) -> u32 {
    if _SsVmVSetUp(vab_id, prog) == -1 {
        return 0xFFFF_FFFF;
    }
    let vag = (*st()
        ._svm_tn
        .offset((16 * st()._svm_cur.m_fake_program as i32 + tone as i32) as isize))
    .vag;
    let m_vag_spu_addr = if (vag & 1) != 0 {
        (*st()._svm_pg.offset(((vag - 1) / 2) as isize)).m_vag_spu_addr_hi
    } else {
        (*st()._svm_pg.offset(((vag - 1) / 2) as isize)).m_vag_spu_addr_lo
    } as i32;
    let id = st()._svm_cur.m_vab_id as usize;
    ((m_vag_spu_addr << 4) | ((st().gVabOffet[id] as i32) << 20)) as u32
}

/// `SsVabTransfer` (`vs_vt.c`).
pub unsafe fn SsVabTransfer(vh_addr: *mut u8, vb_addr: *mut u8, vab_id: i16, i_flag: i16) -> i16 {
    let v6 = crate::vab::SsVabOpenHead(vh_addr, vab_id);
    if v6 < 0 {
        return -1;
    }
    let v8 = SsVabTransBody(vb_addr, v6);
    if v8 < 0 {
        return -2;
    }
    if i_flag != 0 {
        // SS_IMMEDIATE == 0
        SsVabTransCompleted(1);
    }
    v8
}

/// `SsUtGetVabHdr` (`ut_gvh.c`).
pub unsafe fn SsUtGetVabHdr(vab_id: i16, vab_hdr_ptr: *mut VabHdr) -> i16 {
    if *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 1 {
        return -1;
    }
    let vab_hdr_temp = *st()._svm_vab_vh.as_ptr().add(vab_id as u16 as usize);
    (*vab_hdr_ptr).form = (*vab_hdr_temp).form;
    (*vab_hdr_ptr).id = (*vab_hdr_temp).id;
    (*vab_hdr_ptr).ver = (*vab_hdr_temp).ver;
    (*vab_hdr_ptr).ps = (*vab_hdr_temp).ps;
    (*vab_hdr_ptr).ts = (*vab_hdr_temp).ts;
    (*vab_hdr_ptr).vs = (*vab_hdr_temp).vs;
    (*vab_hdr_ptr).mvol = (*vab_hdr_temp).mvol;
    (*vab_hdr_ptr).pan = (*vab_hdr_temp).pan;
    (*vab_hdr_ptr).attr1 = (*vab_hdr_temp).attr1;
    (*vab_hdr_ptr).attr2 = (*vab_hdr_temp).attr2;
    st()._svm_vh = vab_hdr_temp;
    0
}

/// `SsVabClose` (`vs_vab.c`).
pub unsafe fn SsVabClose(vab_id: i16) {
    if vab_id as u16 >= 0x10 {
        return;
    }
    if *st()._svm_vab_used.as_ptr().add(vab_id as usize) >= 3 {
        return;
    }
    if *st()._svm_vab_used.as_ptr().add(vab_id as usize) == 0 {
        return;
    }
    SpuFree(*st()._svm_vab_start.as_ptr().add(vab_id as usize) as u32);
    *st()._svm_vab_used.as_mut_ptr().add(vab_id as usize) = 0;
    st()._svm_vab_count -= 1;
    if _spu_getInTransfer() == 1 {
        _spu_setInTransfer(0);
    }
}
