//! SPU streaming engine (`st.c`): prepare/transfer/final state machine
//! driven by the SPU DMA and IRQ callbacks.

use prussia_iop_kernel::mem::flush_dcache;

use crate::s_f::{SpuFlush, SPU_EVENT_KEY};
use crate::s_i::SpuSetCore;
use crate::s_si::{SpuSetIRQ, SPU_OFF, SPU_ON};
use crate::s_sia::SpuSetIRQAddr;
use crate::s_sic::SpuSetIRQCallback;
use crate::s_sk::SpuSetKey;
use crate::s_stc::SpuSetTransferCallback;
use crate::spu::{_spu_FsetPCR, _spu_FsetRXX, _spu_t};
use crate::state::{st, SpuStCallbackProc, SpuStEnv, SpuStVoiceAttr};

/// `SPU_ST_ACCEPT`.
pub const SPU_ST_ACCEPT: i32 = 1;
/// `SPU_ST_ERROR`.
pub const SPU_ST_ERROR: i32 = -1;
/// `SPU_ST_INVALID_ARGUMENT`.
pub const SPU_ST_INVALID_ARGUMENT: i32 = -2;
/// `SPU_ST_WRONG_STATUS`.
pub const SPU_ST_WRONG_STATUS: i32 = -3;
/// `SPU_ST_IDLE`.
pub const SPU_ST_IDLE: i32 = 3;
/// `SPU_ST_PREPARE`.
pub const SPU_ST_PREPARE: i32 = 4;
/// `SPU_ST_PLAY`.
pub const SPU_ST_PLAY: i32 = 6;
/// `SPU_ST_TRANSFER`.
pub const SPU_ST_TRANSFER: i32 = 7;
/// `SPU_ST_FINAL`.
pub const SPU_ST_FINAL: i32 = 8;

/// Raw access to one streaming voice slot (upstream indexes without
/// bounds checks; a Rust index panic would also break srxfixup).
#[inline(always)]
fn voice_ptr(voice: i32) -> *mut SpuStVoiceAttr {
    unsafe {
        (core::ptr::addr_of_mut!(st()._spu_st_Info.voice) as *mut SpuStVoiceAttr).add(voice as usize)
    }
}

/// `_SpuStSetMarkSTART` (`st.c`).
unsafe fn _SpuStSetMarkSTART(voice: i32) {
    let v1 = ((*voice_ptr(voice)).data_addr + 1) as *mut u8;

    *v1 = 6;
    *v1.add(16) = 2;
    let half = st()._spu_st_buf_sizeSBhalf as usize;
    *v1.add(half.wrapping_sub(16)) = 2;
    flush_dcache();
}

/// `_SpuStSetMarkEND` (`st.c`).
unsafe fn _SpuStSetMarkEND(voice: i32) {
    let v1 = ((*voice_ptr(voice)).data_addr + 1) as *mut u8;

    *v1 = 2;
    *v1.add(16) = 2;
    let half = st()._spu_st_buf_sizeSBhalf as usize;
    *v1.add(half.wrapping_sub(16)) = 3;
    flush_dcache();
}

/// `_SpuStSetMarkFINAL` (`st.c`).
unsafe fn _SpuStSetMarkFINAL(voice: i32) {
    let v1 = 16 * voice;
    let mut v2 = (st()._spu_st_save_final_block.as_mut_ptr() as *mut u8).add((v1 / 4) as usize);
    let vp = voice_ptr(v1 / 0x10);
    let mut v3 = ((*vp).data_addr as usize)
        .wrapping_add((*vp).last_size as usize)
        .wrapping_sub(16) as *mut u8;

    *v2 = *v3;
    *v3 = 0;
    v3 = v3.add(1);
    v2 = v2.add(1);
    *v2 = *v3;
    let v5 = v2.add(1);
    *v3 = 7;
    let v6 = v3.add(1);
    let mut v4 = 0;
    while v4 < 14 {
        *v5.add(v4 as usize) = *v6.add(v4 as usize);
        *v6.add(v4 as usize) = 0;
        v4 += 1;
    }
    flush_dcache();
}

/// `_SpuStSetMarkFINALrecover` (`st.c`).
unsafe fn _SpuStSetMarkFINALrecover(voice: i32) {
    let v1 = 16 * voice;
    let v2 = (st()._spu_st_save_final_block.as_mut_ptr() as *mut u8).add((v1 / 4) as usize);
    let vp = voice_ptr(v1 / 0x10);
    let v4 = ((*vp).data_addr as usize)
        .wrapping_add((*vp).last_size as usize)
        .wrapping_sub(16) as *mut u8;

    let mut v3 = 0;
    while v3 < 16 {
        *v4.add(v3) = *v2.add(v3);
        v3 += 1;
    }
    flush_dcache();
}

/// `_SpuStSetPrepareEnv` (`st.c`).
unsafe fn _SpuStSetPrepareEnv(voice: i32) -> *mut SpuStVoiceAttr {
    let v2 = voice_ptr(voice);

    _spu_t(2, 8 * ((*v2).buf_addr >> 4), 0);
    _SpuStSetMarkSTART(voice);
    _spu_t(1, 0, 0);
    v2
}

/// `_SpuStCBPrepare` (`st.c`): transfer callback while preparing.
pub extern "C" fn _SpuStCBPrepare() {
    unsafe {
        let current = st()._spu_st_start_prepare_voice_current;
        let v0 = st()._spu_st_start_prepare_voice_bit & !(1 << current);
        st()._spu_st_start_prepare_voice_bit = v0;
        if v0 != 0 {
            let mut v1 = current + 1;
            while v1 < 24 {
                if (v0 & (1 << v1)) != 0 {
                    break;
                }
                v1 += 1;
            }
            st()._spu_st_start_prepare_voice_current = v1;
            if v1 < 24 {
                let da = (*_SpuStSetPrepareEnv(v1)).data_addr;
                _spu_t(3, da, st()._spu_st_buf_sizeSBhalf);
            }
        } else {
            let saved = st()._spu_st_cb_transfer_saved;
            SpuSetTransferCallback(saved);
            if st()._spu_st_Info.low_priority == SPU_ON {
                _spu_FsetPCR(1);
            }
            st()._spu_st_stat_int = 34;
            if let Some(cb) = st()._spu_st_cb_prepare_finished {
                let tmp = st()._spu_st_start_prepare_tmp_voice_bit as u32;
                cb(tmp, SPU_ST_PREPARE);
                st()._spu_st_start_prepare_tmp_voice_bit = 0;
            }
        }
        flush_dcache();
    }
}

/// `_SpuStStartPrepare` (`st.c`).
unsafe fn _SpuStStartPrepare(voice_bit: i32) -> i32 {
    let mut v1 = 0;
    while v1 < 24 {
        if (voice_bit & (1 << v1)) != 0 {
            break;
        }
        v1 += 1;
    }
    let v3 = st()._spu_st_stat_int & 0xF0;
    if v3 == 32 {
        return SPU_ST_WRONG_STATUS;
    }
    if (st()._spu_st_stat_int & 0xF0u32 as i32) >= 0x21 {
        if v3 == 48 {
            st()._spu_st_start_prepare_tmp_voice_bit = voice_bit;
            st()._spu_st_start_prepare_voice_bit = voice_bit;
            st()._spu_st_start_prepare_voice_current = v1;
            st()._spu_st_start_prepare_lock = 0;
            return SPU_ST_ACCEPT;
        }
    } else if v3 == 16 {
        st()._spu_st_stat_int = 32;
        st()._spu_st_start_prepare_tmp_voice_bit = voice_bit;
        st()._spu_st_start_prepare_voice_bit = voice_bit;
        st()._spu_st_buf_sizeSBhalf = (st()._spu_st_Info.size >> 1) as u32;
        let saved = SpuSetTransferCallback(Some(_SpuStCBPrepare));
        st()._spu_st_cb_transfer_saved = saved;
        if st()._spu_st_Info.low_priority == SPU_ON {
            _spu_FsetPCR(0);
        }
        st()._spu_st_bufferP = 0;
        st()._spu_st_start_prepare_voice_current = v1;
        let data_addr = (*_SpuStSetPrepareEnv(v1)).data_addr;
        st()._spu_st_stat_int = 33;
        _spu_t(3, data_addr, st()._spu_st_buf_sizeSBhalf);
        return SPU_ST_ACCEPT;
    }
    SPU_ST_WRONG_STATUS
}

/// `IntFunc` (`st.c`): debug helper.
pub extern "C" fn IntFunc() -> i32 {
    use prussia_iop_kernel::imports::Kprintf;

    unsafe {
        let _ = Kprintf(b"*********------------\n\0".as_ptr());
        let _ = Kprintf(b"*********------------\n\0".as_ptr());
        let _ = Kprintf(b"*********------------\n\0".as_ptr());
        let _ = Kprintf(b"*********------------\n\0".as_ptr());
        let _ = Kprintf(b"*********------------\n\0".as_ptr());
    }
    flush_dcache();
    1
}

/// `_SpuStSetTransferEnv` (`st.c`).
unsafe fn _SpuStSetTransferEnv(voice: i32) -> *mut SpuStVoiceAttr {
    let v2 = voice_ptr(voice);
    let mut v3 = ((*v2).buf_addr >> 4) << 4;

    if st()._spu_st_bufferP != 0 {
        v3 = v3.wrapping_add(st()._spu_st_buf_sizeSBhalf);
        _SpuStSetMarkEND(voice);
    } else {
        _SpuStSetMarkSTART(voice);
    }
    _spu_t(2, v3 >> 1, 0);
    if (*v2).status == 2 {
        st()._spu_st_start_voice_bit &= !(1 << voice);
        st()._spu_st_stop_voice_bit |= 1 << voice;
        _SpuStSetMarkFINAL(voice);
        let mut v4 = 0;
        if st()._spu_st_start_voice_bit != 0 {
            while v4 < 24 {
                if (st()._spu_st_start_voice_bit & (1 << v4)) != 0 {
                    break;
                }
                v4 += 1;
            }
            st()._spu_st_start_voice_smallest = v4;
        } else {
            st()._spu_st_start_voice_smallest = 24;
            v4 = 0;
            while v4 < 24 {
                if (st()._spu_st_stop_voice_bit & (1 << v4)) != 0 {
                    break;
                }
                v4 += 1;
            }
            st()._spu_st_stop_voice_smallest = v4;
        }
    }
    _spu_t(1, 0, 0);
    v2
}

/// `_SpuStCB_IRQfinal` (`st.c`): IRQ callback once the stream ends.
pub extern "C" fn _SpuStCB_IRQfinal() {
    unsafe {
        let v0 = SpuSetCore(st()._st_core);
        SpuSetIRQ(SPU_OFF);
        SpuSetCore(v0);
        st()._spu_st_stat_int = 67;
        let irq_saved = st()._spu_st_cb_IRQ_saved;
        SpuSetIRQCallback(irq_saved);
        let transfer_saved = st()._spu_st_cb_transfer_saved;
        SpuSetTransferCallback(transfer_saved);
        if st()._spu_st_Info.low_priority == SPU_ON {
            _spu_FsetPCR(1);
        }
        if st()._spu_st_cb_stream_finished.is_some() && st()._spu_st_stop_voice_bit != 0 {
            if let Some(cb) = st()._spu_st_cb_stream_finished {
                cb(st()._spu_st_stop_voice_bit as u32, SPU_ST_FINAL);
            }
        }
        st()._spu_st_stop_voice_bit = 0;
        st()._spu_st_stop_saved_voice_bit = 0;
        st()._spu_st_stat_int = 16;
    }
}

/// `_SpuStCB_IRQ` (`st.c`): IRQ callback while streaming.
pub extern "C" fn _SpuStCB_IRQ() {
    unsafe {
        flush_dcache();
        let mut v0: i32 = -1;
        let v1 = SpuSetCore(st()._st_core);
        SpuSetIRQ(SPU_OFF);
        SpuSetCore(v1);
        let mut v2: i32 = 0;
        let v3 = if (st()._spu_st_stat_int & 0xF0) == 64 {
            66
        } else {
            51
        };
        st()._spu_st_stat_int = v3;
        if st()._spu_st_stop_voice_bit != 0 {
            let mut v4 = 0;
            while v4 < 24 {
                if (st()._spu_st_stop_voice_bit & (1 << v4)) != 0 {
                    let last_size = (*voice_ptr(v4)).last_size;
                    // Added in OSDSND 110U (default build).
                    let mut v8: u32 = (((*voice_ptr(v4)).buf_addr >> 4) << 4)
                        .wrapping_add(last_size as u32)
                        .wrapping_sub(16);
                    if st()._spu_st_bufferP == 0 {
                        v8 = v8.wrapping_add(st()._spu_st_buf_sizeSBhalf);
                    }
                    let v9 = SpuSetCore(st()._st_core);
                    _spu_FsetRXX(226 + (v4 * 6), (v8 >> 4) << 4, 1);
                    st()._spu_core = v9 as i32;
                    if v2 < last_size {
                        v2 = last_size;
                        v0 = v4;
                    }
                }
                v4 += 1;
            }
        }
        if st()._spu_st_start_voice_bit == 0 {
            // Added in OSDSND 110U (default build).
            if v2 < 17 {
                _SpuStCB_IRQfinal();
                return;
            }
            SpuSetIRQCallback(Some(_SpuStCB_IRQfinal));
            let mut v10: u32 = (((*voice_ptr(v0)).buf_addr >> 4) << 4)
                .wrapping_add(v2 as u32)
                .wrapping_sub(16);
            st()._spu_st_addrIRQ = v10;
            if st()._spu_st_bufferP == 0 {
                st()._spu_st_addrIRQ = v10.wrapping_add(st()._spu_st_buf_sizeSBhalf);
            }
            let v11 = SpuSetCore(st()._st_core);
            SpuSetIRQAddr(st()._spu_st_addrIRQ);
            SpuSetCore(v11);
            v10 = 0;
            let _ = v10;
        }
        if st()._spu_st_cb_stream_finished.is_some() && st()._spu_st_stop_saved_voice_bit != 0 {
            if let Some(cb) = st()._spu_st_cb_stream_finished {
                cb(st()._spu_st_stop_saved_voice_bit as u32, SPU_ST_PLAY);
            }
        }
        if st()._spu_st_start_voice_bit != 0 {
            st()._spu_st_start_tmp_voice_bit = st()._spu_st_start_voice_bit;
            st()._spu_st_stop_saved_voice_bit = st()._spu_st_stop_voice_bit;
            st()._spu_st_start_tmp_voice_current = st()._spu_st_start_voice_smallest;
            if st()._spu_st_bufferP != 0 {
                if st()._spu_st_start_add_voice_bit != 0
                    && st()._spu_st_start_prepared_voice_bit != 0
                    && st()._spu_st_start_add_lock == 0
                {
                    let v16 = st()._spu_st_start_add_voice_bit & st()._spu_st_start_prepared_voice_bit;
                    let v17 = SpuSetCore(st()._st_core);
                    SpuSetKey(SPU_ON, v16 as u32);
                    SpuSetCore(v17);
                    if (st()._spu_env & 1) != 0 {
                        let v19 = SpuSetCore(st()._st_core);
                        SpuFlush(SPU_EVENT_KEY);
                        SpuSetCore(v19);
                    }
                    st()._spu_st_start_prepared_voice_bit = 0;
                    st()._spu_st_start_add_voice_bit = 0;
                    let v20 = st()._spu_st_start_voice_bit | v16;
                    st()._spu_st_start_voice_bit = v20;
                    st()._spu_st_start_tmp_voice_bit = v20;
                    let mut v18 = 0;
                    while v18 < 24 {
                        if (v20 & (1 << v18)) != 0 {
                            break;
                        }
                        v18 += 1;
                    }
                    st()._spu_st_start_tmp_voice_current = v18;
                    st()._spu_st_start_voice_smallest = v18;
                }
            } else {
                let v13 = st()._spu_st_start_prepare_voice_bit;
                if st()._spu_st_start_prepare_voice_bit != 0 && st()._spu_st_start_prepare_lock == 0 {
                    st()._spu_st_start_tmp_voice_bit =
                        st()._spu_st_start_voice_bit | st()._spu_st_start_prepare_voice_bit;
                    st()._spu_st_start_prepared_voice_bit = st()._spu_st_start_prepare_voice_bit;
                    st()._spu_st_start_prepare_tmp_voice_bit = st()._spu_st_start_prepare_voice_bit;
                    st()._spu_st_start_prepare_voice_bit = 0;
                    let mut v14 = 0;
                    while v14 < 24 {
                        if ((st()._spu_st_start_voice_bit | v13) & (1 << v14)) != 0 {
                            break;
                        }
                        v14 += 1;
                    }
                    st()._spu_st_start_tmp_voice_current = v14;
                }
            }
            st()._spu_st_stop_voice_bit = 0;
            st()._spu_st_stat_int = 49;
            let current = st()._spu_st_start_tmp_voice_current;
            let da = (*_SpuStSetTransferEnv(current)).data_addr;
            _spu_t(3, da, st()._spu_st_buf_sizeSBhalf);
        } else {
            st()._spu_st_stat_int = 65;
            let v12 = SpuSetCore(st()._st_core);
            SpuSetIRQ(SPU_ON);
            SpuSetCore(v12);
        }
        flush_dcache();
    }
}

/// `_SpuStCB_Transfer` (`st.c`): transfer callback while playing.
pub extern "C" fn _SpuStCB_Transfer() {
    unsafe {
        flush_dcache();
        let current = st()._spu_st_start_tmp_voice_current;
        st()._spu_st_start_tmp_voice_bit &= !(1 << current);
        let v0 = voice_ptr(current);
        if (*v0).status == 2 {
            _SpuStSetMarkFINALrecover(current);
            (*v0).status = 6;
        }
        let v1 = SpuSetCore(st()._st_core);
        _spu_FsetRXX(6 * current + 226, ((*v0).buf_addr >> 4) << 4, 1);
        SpuSetCore(v1);
        if st()._spu_st_start_tmp_voice_bit != 0 {
            let mut v6 = current + 1;
            while v6 < 24 {
                if (st()._spu_st_start_tmp_voice_bit & (1 << v6)) != 0 {
                    break;
                }
                v6 += 1;
            }
            st()._spu_st_start_tmp_voice_current = v6;
            let da = (*_SpuStSetTransferEnv(v6)).data_addr;
            _spu_t(3, da, st()._spu_st_buf_sizeSBhalf);
        } else {
            if st()._spu_st_bufferP == 0
                && st()._spu_st_cb_prepare_finished.is_some()
                && st()._spu_st_start_prepare_tmp_voice_bit != 0
            {
                if let Some(cb) = st()._spu_st_cb_prepare_finished {
                    cb(st()._spu_st_start_prepare_tmp_voice_bit as u32, SPU_ST_PLAY);
                }
                st()._spu_st_start_prepare_tmp_voice_bit = 0;
            }
            if st()._spu_st_cb_transfer_finished.is_some() && st()._spu_st_start_voice_bit != 0 {
                if let Some(cb) = st()._spu_st_cb_transfer_finished {
                    cb(st()._spu_st_start_voice_bit as u32, SPU_ST_PLAY);
                }
            }
            let mut v2 = st()._spu_st_stop_voice_smallest;
            if st()._spu_st_start_voice_smallest < 24 {
                v2 = st()._spu_st_start_voice_smallest;
            }
            let v3 = ((*voice_ptr(v2)).buf_addr >> 4) << 4;
            st()._spu_st_addrIRQ = v3;
            st()._spu_st_bufferP = (st()._spu_st_bufferP != 1) as i32;
            if st()._spu_st_bufferP != 1 {
                st()._spu_st_addrIRQ = v3.wrapping_add(st()._spu_st_buf_sizeSBhalf);
            }
            let v4 = SpuSetCore(st()._st_core);
            SpuSetIRQAddr(st()._spu_st_addrIRQ);
            SpuSetCore(v4);
            let v5 = SpuSetCore(st()._st_core);
            SpuSetIRQ(SPU_ON);
            SpuSetCore(v5);
            st()._spu_st_stat_int = 64;
            if st()._spu_st_start_voice_smallest < 24 {
                st()._spu_st_stat_int = 50;
            }
        }
        flush_dcache();
    }
}

/// `_SpuStStart` (`st.c`).
unsafe fn _SpuStStart(voice_bit: u32) -> i32 {
    flush_dcache();
    if (st()._spu_st_stat_int & 0xF0) == 32 {
        if st()._spu_st_stat_int == 34 {
            st()._spu_st_stat_int = 48;
            let mut v3 = 0;
            while v3 < 24 {
                if (voice_bit & (1 << v3)) != 0 {
                    break;
                }
                v3 += 1;
            }
            let v5 = SpuSetCore(st()._st_core);
            SpuSetKey(SPU_ON, voice_bit);
            SpuSetCore(v5);
            if (st()._spu_env & 1) != 0 {
                SpuFlush(SPU_EVENT_KEY);
            }
            st()._spu_st_start_voice_bit = voice_bit as i32;
            st()._spu_st_start_tmp_voice_bit = voice_bit as i32;
            st()._spu_st_stop_saved_voice_bit = 0;
            st()._spu_st_stop_voice_bit = 0;
            let saved = SpuSetTransferCallback(Some(_SpuStCB_Transfer));
            st()._spu_st_cb_transfer_saved = saved;
            if st()._spu_st_Info.low_priority == SPU_ON {
                _spu_FsetPCR(0);
            }
            let irq_saved = SpuSetIRQCallback(Some(_SpuStCB_IRQ));
            st()._spu_st_cb_IRQ_saved = irq_saved;
            st()._spu_st_bufferP = 1;
            st()._spu_st_start_tmp_voice_current = v3;
            st()._spu_st_start_voice_smallest = v3;
            let v6 = _SpuStSetTransferEnv(v3);
            let v7 = SpuSetCore(st()._st_core);
            SpuSetIRQ(SPU_OFF);
            SpuSetCore(v7);
            st()._spu_st_stat_int = 49;
            _spu_t(3, (*v6).data_addr, st()._spu_st_buf_sizeSBhalf);
            flush_dcache();
            return SPU_ST_ACCEPT;
        }
    } else if (st()._spu_st_stat_int & 0xF0u32 as i32) >= 0x21 {
        if (st()._spu_st_stat_int & 0xF0) == 48 {
            st()._spu_st_start_add_voice_bit = voice_bit as i32;
            st()._spu_st_start_add_lock = 0;
            return SPU_ST_ACCEPT;
        }
    }
    SPU_ST_WRONG_STATUS
}

/// `SpuStTransfer` (`st.c`).
pub unsafe fn SpuStTransfer(flag: i32, voice_bit: u32) -> i32 {
    if st()._spu_st_stat_int == 0 {
        return 0;
    }
    let v4 = voice_bit & 0xFFFFFF;
    if (voice_bit & 0xFFFFFF) == 0 {
        return SPU_ST_INVALID_ARGUMENT;
    }
    if flag == SPU_ST_PREPARE {
        return _SpuStStartPrepare(v4 as i32);
    }
    if flag >= SPU_ST_PREPARE && flag <= SPU_ST_PLAY {
        return _SpuStStart(v4);
    }
    SPU_ST_INVALID_ARGUMENT
}

/// `_SpuStReset` (`st.c`).
unsafe fn _SpuStReset() {
    st()._spu_st_cb_transfer_finished = None;
    st()._spu_st_cb_prepare_finished = None;
    st()._spu_st_cb_stream_finished = None;
    st()._spu_st_cb_transfer_saved = None;
    st()._spu_st_cb_IRQ_saved = None;
    st()._spu_st_start_voice_bit = 0;
    st()._spu_st_start_tmp_voice_bit = 0;
    st()._spu_st_start_add_voice_bit = 0;
    st()._spu_st_start_prepare_voice_bit = 0;
    st()._spu_st_start_prepare_tmp_voice_bit = 0;
    st()._spu_st_start_prepared_voice_bit = 0;
    st()._spu_st_stop_voice_bit = 0;
    st()._spu_st_stop_saved_voice_bit = 0;
    st()._spu_st_tmp_voice_bit = 0;
    st()._spu_st_start_voice_smallest = 24;
    st()._spu_st_start_tmp_voice_current = 24;
    st()._spu_st_start_prepare_voice_current = 24;
    st()._spu_st_start_prepare_voice_smallest = 24;
    st()._spu_st_stop_voice_smallest = 24;
    let mut v0 = 0;
    while v0 < 24 {
        let v = voice_ptr(v0);
        (*v).status = 6;
        (*v).last_size = 0;
        (*v).buf_addr = 0;
        (*v).data_addr = 0;
        v0 += 1;
    }
    st()._spu_st_Info.size = 0;
    st()._spu_st_Info.low_priority = SPU_OFF;
    st()._spu_st_buf_sizeSBhalf = 0;
    st()._spu_st_bufferP = 0;
    st()._spu_st_start_prepare_lock = 0;
    st()._spu_st_start_add_lock = 0;
}

/// `SpuStInit` (`st.c`).
pub unsafe fn SpuStInit(mode: i32) -> *mut SpuStEnv {
    let _ = mode;

    st()._spu_st_stat_int = 16;
    _SpuStReset();
    core::ptr::addr_of_mut!(st()._spu_st_Info)
}

/// `SpuStQuit` (`st.c`).
pub unsafe fn SpuStQuit() -> i32 {
    if st()._spu_st_stat_int != 16 {
        return SPU_ST_WRONG_STATUS;
    }
    st()._spu_st_stat_int = 0;
    _SpuStReset();
    SPU_ST_ACCEPT
}

/// `SpuStGetStatus` (`st.c`).
pub fn SpuStGetStatus() -> i32 {
    match st()._spu_st_stat_int & 0xF0 {
        0 => 0,
        16 => SPU_ST_IDLE,
        32 => SPU_ST_PREPARE,
        48 => SPU_ST_TRANSFER,
        64 => SPU_ST_FINAL,
        _ => SPU_ST_WRONG_STATUS,
    }
}

/// `SpuStGetVoiceStatus` (`st.c`).
pub fn SpuStGetVoiceStatus() -> u32 {
    st()._spu_st_start_voice_bit as u32
}

/// `SpuStSetPreparationFinishedCallback` (`st.c`).
pub fn SpuStSetPreparationFinishedCallback(
    func: Option<SpuStCallbackProc>,
) -> Option<SpuStCallbackProc> {
    let result = st()._spu_st_cb_prepare_finished;

    if func != st()._spu_st_cb_prepare_finished {
        st()._spu_st_cb_prepare_finished = func;
    }
    result
}

/// `SpuStSetTransferFinishedCallback` (`st.c`).
pub fn SpuStSetTransferFinishedCallback(
    func: Option<SpuStCallbackProc>,
) -> Option<SpuStCallbackProc> {
    let result = st()._spu_st_cb_transfer_finished;

    if func != st()._spu_st_cb_transfer_finished {
        st()._spu_st_cb_transfer_finished = func;
    }
    result
}

/// `SpuStSetStreamFinishedCallback` (`st.c`).
pub fn SpuStSetStreamFinishedCallback(
    func: Option<SpuStCallbackProc>,
) -> Option<SpuStCallbackProc> {
    let result = st()._spu_st_cb_stream_finished;

    if func != st()._spu_st_cb_stream_finished {
        st()._spu_st_cb_stream_finished = func;
    }
    result
}

/// `SpuStSetCore` (`st.c`).
pub fn SpuStSetCore(core: u32) -> u32 {
    let result = st()._st_core;

    st()._st_core = core & 1;
    result
}
