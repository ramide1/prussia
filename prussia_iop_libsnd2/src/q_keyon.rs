//! Voice/reverb queues and register accessors (`q_keyon.c`):
//! `SsQueueKeyOn`, `SsQueueReverb`, `SsQueueRegisters`,
//! `SsGetActualProgFromProg`, `SsSetVoiceSettings`, `SsVoiceCheck`.

use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;

use crate::state::st;
use crate::types::{SndRegisterAttr, SndVoiceStats, SND_ADDR, SND_ADSR1, SND_ADSR2, SND_PITCH, SND_VOLL, SND_VOLR};

/// `SsQueueKeyOn` (`q_keyon.c`): queue a key-on mask for the next tick.
pub fn SsQueueKeyOn(voices: i32) {
    let mut v1: i32 = 0;

    while (v1 as i8) < st()._SsVmMaxVoice as i8 {
        let v4 = 1i32 << v1;

        if (v4 & voices) != 0 {
            if v1 >= 16 {
                let v7 = 1i32 << (v1 - 16);

                st()._svm_okon2 |= v7 as u16;
                st()._svm_okof2 &= !(v7 as u16);
            } else {
                st()._svm_okon1 |= v4 as u16;
                st()._svm_okof1 &= !(v4 as u16);
            }
        }
        v1 += 1;
    }
}

/// `SsQueueReverb` (`q_keyon.c`): queue a reverb-voice mask.
pub fn SsQueueReverb(voices: i32, reverb: i32) {
    let mut v2: i32 = 0;

    while (v2 as i8) < 24 {
        let v5 = 1i32 << v2;

        if (v5 & voices) != 0 {
            let v8 = v5 & reverb;

            if v2 >= 16 {
                let v9 = v2 - 16;
                let v10: i32 = if v8 == 0 {
                    st()._svm_orev2 as i32 & !(1i32 << v9)
                } else {
                    st()._svm_orev2 as i32 | (1i32 << v9)
                };

                st()._svm_orev2 = v10 as u16;
            } else if v8 != 0 {
                st()._svm_orev1 |= v5 as u16;
            } else {
                st()._svm_orev1 &= !(v5 as u16);
            }
        }
        v2 += 1;
    }
}

/// `SsQueueRegisters` (`q_keyon.c`): queue per-voice register writes.
pub fn SsQueueRegisters(vc: i32, sra: &SndRegisterAttr) {
    let mut c = IopConsole::new();

    let mut mask = sra.mask as i32 as u32;

    let _ = write!(c, "SsQueueRegisters \n");
    if mask == 0 {
        mask = 0xFFFF_FFFF;
    }
    let idx = vc as usize;

    if (mask & SND_VOLL as u32) != 0 {
        st()._svm_sreg_buf[idx].m_vol_left = (sra.volume.left as i32 & !0x8000) as i16;
        st()._svm_sreg_dirty[idx] |= 1;
    }
    if (mask & SND_VOLR as u32) != 0 {
        st()._svm_sreg_buf[idx].m_vol_right = (sra.volume.right as i32 & !0x8000) as i16;
        st()._svm_sreg_dirty[idx] |= 2;
    }
    if (mask & SND_ADSR1 as u32) != 0 {
        st()._svm_sreg_buf[idx].m_adsr1 = sra.adsr1 as u16;
        st()._svm_sreg_dirty[idx] |= 0x10;
    }
    if (mask & SND_ADSR2 as u32) != 0 {
        st()._svm_sreg_buf[idx].m_adsr2 = sra.adsr2 as u16;
        st()._svm_sreg_dirty[idx] |= 0x20;
    }
    if (mask & SND_PITCH as u32) != 0 {
        st()._svm_sreg_buf[idx].m_pitch = sra.pitch;
        st()._svm_sreg_dirty[idx] |= 4;
    }
    if (mask & SND_ADDR as u32) != 0 {
        st()._svm_sreg_buf2[idx].m_vag_spu_addr = sra.addr as u16;
        st()._svm_sreg_dirty[idx] |= 8;
    }
}

/// `SsGetActualProgFromProg` (`q_keyon.c`): map a program number to its
/// fake program index.
pub unsafe fn SsGetActualProgFromProg(vab_id: i16, prog: i16) -> i16 {
    if !((vab_id as u16) < 0x11 && prog >= 0 && st().kMaxPrograms >= prog) {
        return -1;
    }
    (*st()._svm_vab_pg[vab_id as u16 as usize].add(prog as usize)).m_fake_prog_idx as i16
}

/// `SsSetVoiceSettings` (`q_keyon.c`): copy voice statistics back into a
/// voice slot.
pub unsafe fn SsSetVoiceSettings(vc: i32, snd_v_attr: &SndVoiceStats) {
    let voice_struct = &mut *st()._svm_voice.as_mut_ptr().add(vc as usize);

    voice_struct.m_vag_idx = snd_v_attr.vagId;
    voice_struct.m_pitch = snd_v_attr.pitch as i16;
    voice_struct.m_voll1 = snd_v_attr.vol;
    voice_struct.m_pan = snd_v_attr.pan as i8;
    voice_struct.m_seq_sep_no = 33;
    voice_struct.m_note = snd_v_attr.note;
    voice_struct.m_fake_program = snd_v_attr.prog_actual;
    voice_struct.m_prog = snd_v_attr.prog_num;
    voice_struct.m_tone = snd_v_attr.tone;
    voice_struct.m_vab_id = snd_v_attr.vabId;
    voice_struct.m_voll2 = snd_v_attr.vol;
}

/// `SsVoiceCheck` (`q_keyon.c`): check that a voice matches a VAB
/// (packed id) and note.
pub unsafe fn SsVoiceCheck(vc: i32, vab_id: i32, note: i16) -> i16 {
    if vc as u32 >= 0x18 {
        return -1;
    }
    let voice_struct = &*st()._svm_voice.as_ptr().add(vc as usize);

    if voice_struct.m_vab_id != (vab_id >> 8) as i16 {
        return -1;
    }
    if voice_struct.m_prog != (vab_id as u8) as i16 {
        return -1;
    }
    if voice_struct.m_note != note {
        return -1;
    }
    0
}
