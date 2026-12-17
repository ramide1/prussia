//! Voice manager foundation: `_SsVmInit` (`vm_init.c`), `_SsVmFlush`
//! and the dumps (`vm_f.c`), `_SsVmKeyOffNow` (`vm_nowof.c`).

use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;
use prussia_iop_libspu2::attr_set::SpuSetVoiceAttr;
use prussia_iop_libspu2::consts::*;
use prussia_iop_libspu2::memory::SpuInitMalloc;
use prussia_iop_libspu2::misc::_spu_setInTransfer;
use prussia_iop_libspu2::regs::{r16, w16};
use prussia_iop_libspu2::s_i::SpuGetCore;
use prussia_iop_libspu2::s_sk::SpuSetKey;
use prussia_iop_libspu2::state::SpuVoiceAttr;
use prussia_iop_libspu2::voice_get::{SpuGetNoiseVoice, SpuGetReverbVoice, SpuGetVoiceEnvelope};
use prussia_iop_libspu2::voice_set::{SpuSetNoiseVoice, SpuSetReverbVoice};

use crate::state::st;

/// `_SsVmInit` (`vm_init.c`).
pub unsafe fn _SsVmInit(voice_count: i32) {
    _spu_setInTransfer(0);
    st()._svm_damper = 0;
    SpuInitMalloc(
        32,
        st()._ss_spu_vm_rec.as_mut_ptr() as *mut u8,
    );
    core::ptr::write_bytes(
        st()._svm_sreg_buf.as_mut_ptr(),
        0,
        st()._svm_sreg_buf.len(),
    );
    core::ptr::write_bytes(
        st()._svm_sreg_buf2.as_mut_ptr(),
        0,
        st()._svm_sreg_buf2.len(),
    );
    core::ptr::write_bytes(
        st()._svm_sreg_dirty.as_mut_ptr(),
        0,
        st()._svm_sreg_dirty.len(),
    );
    st()._svm_vab_count = 0;
    core::ptr::write_bytes(st()._svm_vab_used.as_mut_ptr(), 0, st()._svm_vab_used.len());
    if (voice_count & 0xFFFF) < 0x18 {
        st()._SsVmMaxVoice = voice_count as u8;
    } else {
        st()._SsVmMaxVoice = 24;
    }
    let mut voice_attr: SpuVoiceAttr = core::mem::zeroed();
    voice_attr.mask = SPU_VOICE_VOLL
        | SPU_VOICE_VOLR
        | SPU_VOICE_PITCH
        | SPU_VOICE_WDSA
        | SPU_VOICE_ADSR_ADSR1
        | SPU_VOICE_ADSR_ADSR2;
    voice_attr.pitch = 0x1000;
    voice_attr.addr = 0x5000;
    voice_attr.adsr1 = 0x80FF;
    voice_attr.volume.left = 0;
    voice_attr.volume.right = 0;
    voice_attr.adsr2 = 0x4000;
    let mut v8: u16 = 0;
    while v8 < st()._SsVmMaxVoice as u16 {
        let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v8 as usize);

        voice_struct.m_unk02 = 24;
        voice_struct.m_vag_idx = 255;
        voice_struct.m_unk1d = 0;
        voice_struct.m_pitch = 0;
        voice_struct.m_key_stat = 0;
        voice_struct.m_seq_sep_no = -1;
        voice_struct.m_fake_program = 0;
        voice_struct.m_prog = 0;
        voice_struct.m_tone = 255;
        voice_struct.m_voll1 = 0;
        voice_struct.m_channel_idx = 0;
        voice_struct.m_pan = 64;
        voice_struct.m_voll2 = 0;
        voice_struct.m_b_auto_vol = 0;
        voice_struct.m_auto_vol_amount = 0;
        voice_struct.m_auto_vol_dt1 = 0;
        voice_struct.m_auto_vol_dt2 = 0;
        voice_struct.m_b_auto_pan = 0;
        voice_struct.m_auto_pan_amount = 0;
        voice_struct.m_auto_pan_dt1 = 0;
        voice_struct.m_auto_pan_dt2 = 0;
        voice_struct.m_auto_pan_start = 0;
        voice_struct.m_auto_vol_start = 0;
        voice_attr.voice = 1 << v8;
        SpuSetVoiceAttr(&mut voice_attr);
        st()._svm_cur.m_voice_idx = v8 as i16;
        _SsVmKeyOffNow();
        v8 += 1;
    }
    st()._svm_rattr.mask = 0;
    st()._svm_rattr.depth.left = 0x3FFF;
    st()._svm_rattr.depth.right = 0x3FFF;
    st()._svm_rattr.mode = 0;
    st()._svm_okon1 = 0;
    st()._svm_okon2 = 0;
    st()._svm_okof1 = 0;
    st()._svm_orev1 = 0;
    st()._svm_orev2 = 0;
    st()._svm_onos1 = 0;
    st()._svm_onos2 = 0;
    st()._svm_auto_kof_mode = 0;
    st()._svm_stereo_mono = 0;
    st()._svm_vab_not_send_size = 0;
    st().kMaxPrograms = 128;
    _SsVmFlush();
}

/// `_SsVmKeyOffNow` (`vm_nowof.c`).
pub unsafe fn _SsVmKeyOffNow() {
    let m_voice_idx = st()._svm_cur.m_voice_idx as u16;
    let (bits_upper, bits_lower) = if m_voice_idx >= 0x10 {
        (0u32, 1u32 << ((m_voice_idx & 0xFF) as u32 - 16))
    } else {
        (1u32 << (m_voice_idx & 0xFF) as u32, 0u32)
    };
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(m_voice_idx as usize);

    voice_struct.m_unk1d = 0;
    let okof1_tmp = st()._svm_okof1;
    let okof2_tmp = st()._svm_okof2;
    voice_struct.m_pitch = 0;
    voice_struct.m_vag_idx = 0;
    st()._svm_okof1 = okof1_tmp | bits_upper as u16;
    st()._svm_okon1 &= !(okof1_tmp | bits_upper as u16);
    st()._svm_okof2 = okof2_tmp | bits_lower as u16;
    st()._svm_okon2 &= !(okof2_tmp | bits_lower as u16);
}

/// `wait1fsa` (`vm_f.c`): busy wait.
pub fn wait1fsa() {
    let mut curdum: i32 = 13;

    let mut i = 0;
    while i < 1000 {
        curdum = curdum.wrapping_mul(3);
        curdum = core::hint::black_box(curdum);
        i += 1;
    }
}

/// `DumpSpu` (`vm_f.c`): dump the SPU2 register window.
pub unsafe fn DumpSpu() {
    let mut c = IopConsole::new();

    let mut cur_i_1: i32 = 0;
    while (cur_i_1 as u16) < 0x1A2 {
        let curdata_1 = r16(
            2 * (cur_i_1 as u16) as u32 + (SpuGetCore() << 10) + 0xBF90_0000,
        ) as i32;
        let _ = write!(c, "  0x{:3x}  0x{:4x} \n", cur_i_1 as u16, curdata_1 as u16);
        cur_i_1 += 1;
    }
    let mut cur_i_2: i32 = 944;
    while (cur_i_2 as u16) < 0x3C4 {
        let curdata_2 = r16(
            2 * (cur_i_2 as u16) as u32 + 40 * SpuGetCore() + 0xBF90_0000,
        ) as i32;
        let _ = write!(c, "  0x{:3x}  0x{:4x} \n", cur_i_2 as u16, curdata_2 as u16);
        cur_i_2 += 1;
    }
    let _ = write!(c, " ------------------------------------\n");
}

/// `DumpVoice` (`vm_f.c`): dump active voices.
pub unsafe fn DumpVoice() {
    let mut c = IopConsole::new();

    let mut i: u16 = 0;
    while i < 0x10 {
        if (((r16(0xBF90_01A0) as i32) >> i) & 1) != 0 {
            let _ = writeln!(c, "voice = {}", i);
            let mut cur_i_1: u16 = 0;
            while cur_i_1 < 8 {
                let v = r16(2 * cur_i_1 as u32 + 16 * i as u32 + 0xBF90_0000);
                let _ = write!(c, "  0x{:3x}  0x{:4x} \n", cur_i_1, v);
                cur_i_1 += 1;
            }
            let mut cur_j_1: u16 = 224;
            while cur_j_1 < 0xE6 {
                let v = r16(2 * cur_j_1 as u32 + 12 * i as u32 + 0xBF90_0000);
                let _ = write!(c, "  0x{:3x}  0x{:4x} \n", cur_j_1, v);
                cur_j_1 += 1;
            }
            let _ = write!(c, " ------------------------------------\n");
        }
        i += 1;
    }
}

/// `DumpVoice2` (`vm_f.c`): dump keyed-on voices, zeroing the first
/// registers of voices >= 5 first.
pub unsafe fn DumpVoice2() {
    let mut c = IopConsole::new();

    let mut i: u16 = 0;
    while i < 0x10 {
        if (((st()._svm_okon1 as i32) >> i) & 1) != 0 {
            if i >= 5 {
                w16(16 * i as u32 + 0xBF90_0000, 0);
                w16(16 * i as u32 + 0xBF90_0002, 0);
            }
            let _ = writeln!(c, "voice = {}", i);
            let mut cur_i_1: u16 = 0;
            while cur_i_1 < 8 {
                let v = r16(2 * cur_i_1 as u32 + 16 * i as u32 + 0xBF90_0000);
                let _ = write!(c, "  0x{:3x}  0x{:4x} \n", cur_i_1, v);
                cur_i_1 += 1;
            }
            let mut cur_j_1: u16 = 224;
            while cur_j_1 < 0xE6 {
                let v = r16(2 * cur_j_1 as u32 + 12 * i as u32 + 0xBF90_0000);
                let _ = write!(c, "  0x{:3x}  0x{:4x} \n", cur_j_1, v);
                cur_j_1 += 1;
            }
            let _ = write!(c, " ------------------------------------\n");
        }
        i += 1;
    }
}

/// `_SsVmFlush` (`vm_f.c`): push the shadow registers to the SPU2.
pub unsafe fn _SsVmFlush() {
    st()._svm_envx_ptr = ((st()._svm_envx_ptr as u8 as i32) + 1) & 0xF;
    let idx = st()._svm_envx_ptr as usize;
    st()._svm_envx_hist[idx] = 0;
    let mut v1 = 0;
    while v1 < st()._SsVmMaxVoice as i32 {
        let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v1 as usize);

        SpuGetVoiceEnvelope(v1, &mut voice_struct.m_key_stat);
        if voice_struct.m_key_stat == 0 {
            st()._svm_envx_hist[idx] |= 1 << v1;
        }
        v1 += 1;
    }
    if st()._svm_auto_kof_mode == 0 {
        let mut voice_bits: i32 = -1;
        let mut v4 = 0;
        while v4 < 15 {
            voice_bits &= st()._svm_envx_hist[v4 as usize] as i32;
            v4 += 1;
        }
        let mut v7 = 0;
        while v7 < st()._SsVmMaxVoice as i32 {
            let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v7 as usize);

            if (voice_bits & (1 << v7)) != 0 {
                if voice_struct.m_unk1d == 2 {
                    let mut mask_1: i32 = 1 << v7;
                    let mut mask2: i32 = 0;
                    if v7 >= 16 {
                        mask_1 = 0;
                        mask2 = 1 << (v7 - 16);
                    }
                    SpuSetNoiseVoice(
                        SPU_OFF,
                        (((mask2 as u8 as u32) << 16) | (mask_1 as u16 as u32)) as u32,
                    );
                }
                voice_struct.m_unk1d = 0;
            }
            v7 += 1;
        }
    }
    st()._svm_okon1 &= !st()._svm_okof1;
    st()._svm_okon2 &= !st()._svm_okof2;
    let mut v4 = 0;
    while v4 < 24 {
        let voice_struct = &*st()._svm_voice.as_ptr().add(v4 as usize);

        if voice_struct.m_b_auto_vol != 0 {
            if let Some(cb) = st()._autovol {
                cb(v4 as u32);
            }
        }
        if voice_struct.m_b_auto_pan != 0 {
            if let Some(cb) = st()._autopan {
                cb(v4 as u32);
            }
        }
        v4 += 1;
    }
    let mut v12 = 0;
    while v12 < 24 {
        let mut voice_attr: SpuVoiceAttr = core::mem::zeroed();

        voice_attr.mask = 0;
        voice_attr.voice = 1 << v12;
        if (st()._svm_sreg_dirty[v12 as usize] & 1) != 0 {
            voice_attr.mask |= SPU_VOICE_VOLL | SPU_VOICE_VOLR;
            voice_attr.volume.left = st()._svm_sreg_buf[v12 as usize].m_vol_left;
            voice_attr.volume.right = st()._svm_sreg_buf[v12 as usize].m_vol_right;
            if voice_attr.volume.left == 614 {
                voice_attr.volume.left = 615;
            }
            if voice_attr.volume.right == 614 {
                voice_attr.volume.right = 615;
            }
        }
        if (st()._svm_sreg_dirty[v12 as usize] & 4) != 0 {
            voice_attr.mask |= SPU_VOICE_PITCH;
            voice_attr.pitch = st()._svm_sreg_buf[v12 as usize].m_pitch as u16;
        }
        if (st()._svm_sreg_dirty[v12 as usize] & 8) != 0 {
            voice_attr.mask |= SPU_VOICE_WDSA;
            voice_attr.addr = ((st()._svm_sreg_buf2[v12 as usize].m_vag_spu_addr as u32) << 4)
                + ((st()._svm_sreg_buf2[v12 as usize].m_vab_spu_offset as u32) << 20);
        }
        if (st()._svm_sreg_dirty[v12 as usize] & 0x10) != 0 {
            voice_attr.mask |= SPU_VOICE_ADSR_ADSR1 | SPU_VOICE_ADSR_ADSR2;
            voice_attr.adsr1 = st()._svm_sreg_buf[v12 as usize].m_adsr1;
            voice_attr.adsr2 = st()._svm_sreg_buf[v12 as usize].m_adsr2;
        }
        if voice_attr.mask != 0 {
            SpuSetVoiceAttr(&mut voice_attr);
        }
        st()._svm_sreg_dirty[v12 as usize] = 0;
        v12 += 1;
    }
    SpuSetKey(SPU_OFF, (((st()._svm_okof2 as u8 as u32) << 16) | st()._svm_okof1 as u32) as u32);
    SpuSetKey(SPU_ON, (((st()._svm_okon2 as u8 as u32) << 16) | st()._svm_okon1 as u32) as u32);
    let mask: u32 = 0xFFFFFF >> (24 - st()._SsVmMaxVoice as u32);
    SpuSetReverbVoice(
        SPU_BIT,
        ((((st()._svm_orev2 as u32) << 16) | st()._svm_orev1 as u32) & mask)
            | (SpuGetReverbVoice() & !mask),
    );
    SpuSetNoiseVoice(
        SPU_BIT,
        ((((st()._svm_onos2 as u32) << 16) | st()._svm_onos1 as u32) & mask)
            | (SpuGetNoiseVoice() & !mask),
    );
    st()._svm_okof1 = 0;
    st()._svm_okof2 = 0;
    st()._svm_okon1 = 0;
    st()._svm_okon2 = 0;
    st()._svm_onos1 = 0;
    st()._svm_onos2 = 0;
}

/// `_SsVmSeqKeyOff` (`vm_seq.c`): key off every voice of a
/// sequence/separator.
pub unsafe fn _SsVmSeqKeyOff(seq_sep_no: i16) {
    let mut cur_voice_tmp: u8 = 0;
    while cur_voice_tmp < st()._SsVmMaxVoice {
        let voice_struct = &*st()._svm_voice.as_ptr().add(cur_voice_tmp as usize);

        if (st()._snd_vmask & (1 << cur_voice_tmp)) == 0
            && voice_struct.m_seq_sep_no == seq_sep_no
        {
            st()._svm_cur.m_voice_idx = cur_voice_tmp as i16;
            _SsVmKeyOffNow();
        }
        cur_voice_tmp += 1;
    }
}

/// `_SsVmAlloc` (`vm_aloc1.c`): pick a voice to allocate.
pub unsafe fn _SsVmAlloc() -> i16 {
    let mut voice_to_alloc_idx: u8 = 99;
    let mut lowest_key_stat: u16 = 0xFFFF;
    let mut match_counter: i8 = 0;
    let mut lowest_unk02: i32 = 0;
    let mut lowest_match: i8 = 99;
    let mut lowest_prior: u16 = st()._svm_cur.m_prior as u16;

    let mut i_cur_1: u8 = 0;
    while i_cur_1 < st()._SsVmMaxVoice {
        let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(i_cur_1 as usize);

        if (st()._snd_vmask & (1 << i_cur_1)) == 0 {
            if voice_struct.m_unk1d == 0 && voice_struct.m_key_stat == 0 {
                voice_to_alloc_idx = i_cur_1;
                break;
            }
            let m_priority = voice_struct.m_priority;
            if (m_priority as i32) >= lowest_prior as i32 {
                if m_priority as u16 == lowest_prior {
                    let m_key_stat = voice_struct.m_key_stat as u16;
                    match_counter = match_counter.wrapping_add(1);
                    if m_key_stat >= lowest_key_stat {
                        if m_key_stat == lowest_key_stat {
                            let m_unk02 = voice_struct.m_unk02 as i32;
                            if lowest_unk02 < m_unk02 {
                                lowest_unk02 = voice_struct.m_unk02 as u16 as i32;
                                lowest_match = i_cur_1 as i8;
                            }
                        }
                    } else {
                        lowest_unk02 = voice_struct.m_unk02 as u16 as i32;
                        lowest_key_stat = voice_struct.m_key_stat as u16;
                        lowest_match = i_cur_1 as i8;
                    }
                }
            } else {
                lowest_prior = voice_struct.m_priority as u16;
                lowest_match = i_cur_1 as i8;
                lowest_key_stat = voice_struct.m_key_stat as u16;
                lowest_unk02 = voice_struct.m_unk02 as u16 as i32;
                match_counter = 1;
            }
        }
        i_cur_1 += 1;
    }
    if voice_to_alloc_idx == 99 {
        voice_to_alloc_idx = lowest_match as u8;
        if match_counter == 0 {
            voice_to_alloc_idx = st()._SsVmMaxVoice;
        }
    }
    if voice_to_alloc_idx < st()._SsVmMaxVoice {
        let mut v16: i32 = 0;
        while (v16 as u8) < st()._SsVmMaxVoice {
            let voice_struct_1 = &mut *st()._svm_voice.as_mut_ptr().add(v16 as u8 as usize);

            if (st()._snd_vmask & (1 << v16 as u8)) == 0 {
                voice_struct_1.m_unk02 = voice_struct_1.m_unk02.wrapping_add(1);
            }
            v16 += 1;
        }
        let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(voice_to_alloc_idx as usize);
        voice_struct.m_unk02 = 0;
        voice_struct.m_b_auto_pan = 0;
        voice_struct.m_b_auto_vol = 0;
        voice_struct.m_priority = st()._svm_cur.m_prior as i16;
    }
    voice_to_alloc_idx as i16
}

/// `_SsVmDoAllocate` (`vm_aloc2.c`): program the allocated voice.
pub unsafe fn _SsVmDoAllocate() {
    let voice_idx = st()._svm_cur.m_voice_idx;
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().offset(voice_idx as isize);

    voice_struct.m_key_stat = 0x7FFF;
    let mut v0 = 0;
    while v0 < 16 {
        st()._svm_envx_hist[v0 as usize] &= !(1u32 << (voice_idx & 0xFF));
        v0 += 1;
    }
    let vag_idx2 = st()._svm_cur.m_vag_idx2 as i32;
    let vag_spu_addr = if (vag_idx2 & 1) != 0 {
        (*st()._svm_pg.offset(((vag_idx2 - 1) / 2) as isize)).m_vag_spu_addr_hi
    } else {
        (*st()._svm_pg.offset(((vag_idx2 - 1) / 2) as isize)).m_vag_spu_addr_lo
    };
    st()._svm_sreg_buf2.as_mut_ptr().offset(voice_idx as isize).as_mut().unwrap().m_vag_spu_addr = vag_spu_addr;
    st()._svm_sreg_dirty[voice_idx as usize] |= 8;
    st()._svm_sreg_buf2.as_mut_ptr().offset(voice_idx as isize).as_mut().unwrap().m_vab_spu_offset =
        st().gVabOffet[st()._svm_cur.m_vab_id as usize] as u16;
    let v6 = &*st()
        ._svm_tn
        .offset((16 * st()._svm_cur.m_fake_program as i32 + st()._svm_cur.m_tone as i32) as isize);
    st()._svm_sreg_buf.as_mut_ptr().offset(voice_idx as isize).as_mut().unwrap().m_adsr1 = v6.adsr1;
    let mut damper: i16 = (st()._svm_damper as i32 + (v6.adsr2 & 0x1F) as i32) as i16;
    if damper >= 32 {
        damper = 31;
    }
    let adsr2 = (damper as u16) | (v6.adsr2 & !0x1F);
    st()._svm_sreg_buf.as_mut_ptr().offset(voice_idx as isize).as_mut().unwrap().m_adsr2 = adsr2;
    st()._svm_sreg_dirty[voice_idx as usize] |= 0x30;
}

/// `SsBlockVoiceAllocation` (`vm_aloc3.c`).
pub fn SsBlockVoiceAllocation() -> i8 {
    if st()._snd_ev_flag == 1 {
        return -1;
    }
    st()._snd_ev_flag = 1;
    1
}

/// `SsUnBlockVoiceAllocation` (`vm_aloc3.c`).
pub fn SsUnBlockVoiceAllocation() -> i8 {
    if st()._snd_ev_flag == 0 {
        return -1;
    }
    st()._snd_ev_flag = 0;
    1
}

/// `SsAllocateVoices` (`vm_aloc3.c`): reserve `voices` voices at
/// `priority`, returning the voice bitmask.
pub unsafe fn SsAllocateVoices(voices: u8, priority: u8) -> i32 {
    let mut v3: i32 = 0;

    let mut v2: i32 = 0;
    while (v2 as u8) < voices {
        let mut v4: u16 = 0xFFFF;
        let mut v5: u16 = priority as u16;
        let mut m_unk02: i32 = 0;
        let mut v7: i8 = 99;
        let mut v8: i8 = 99;
        let mut v9: u8 = 0;
        while v9 < st()._SsVmMaxVoice {
            if ((1 << v9) & v3) == 0 {
                let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v9 as usize);

                if voice_struct.m_unk1d == 0 && voice_struct.m_key_stat == 0 {
                    v8 = v9 as i8;
                    break;
                }
                let m_priority = voice_struct.m_priority;
                if (m_priority as i32) >= v5 as i32 {
                    if m_priority as u16 == v5 {
                        let m_key_stat = voice_struct.m_key_stat as u16;
                        if m_key_stat >= v4 {
                            if m_key_stat != v4 || m_unk02 >= voice_struct.m_unk02 as i32 {
                                v9 += 1;
                                continue;
                            }
                            m_unk02 = voice_struct.m_unk02 as u16 as i32;
                        } else {
                            m_unk02 = voice_struct.m_unk02 as u16 as i32;
                            v4 = voice_struct.m_key_stat as u16;
                        }
                        v7 = v9 as i8;
                    }
                } else {
                    v5 = voice_struct.m_priority as u16;
                    v4 = voice_struct.m_key_stat as u16;
                    m_unk02 = voice_struct.m_unk02 as u16 as i32;
                    v7 = v9 as i8;
                }
            }
            v9 += 1;
        }
        if v7 != 99 {
            v3 |= 1 << v7;
        } else if v8 != 99 {
            v3 |= 1 << v8;
        } else {
            return -1;
        }
        v2 += 1;
    }
    let mut v16: i32 = voices as i32;
    let mut v17: i32 = 0;
    while (v17 as u8) < st()._SsVmMaxVoice {
        let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(v17 as u8 as usize);

        if ((1 << v17) & v3) != 0 {
            v16 -= 1;
            voice_struct.m_unk02 = v16 as u8 as i16;
            voice_struct.m_priority = priority as i16;
            voice_struct.m_b_auto_vol = 0;
            voice_struct.m_b_auto_pan = 0;
            if voice_struct.m_unk1d == 2 {
                SpuSetNoiseVoice(SPU_OFF, 1 << v17 as u32);
            }
            voice_struct.m_unk1d = 1;
        } else {
            voice_struct.m_unk02 = voice_struct.m_unk02.wrapping_add(voices as i16);
        }
        v17 += 1;
    }
    v3
}
