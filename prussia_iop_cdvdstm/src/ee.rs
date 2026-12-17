//! EE-side CD streaming engine (`cdvdstm.c`): `ee_stream_handler_normal`,
//! `ee_stream_intr_cb_normal`, `ee_stream_handler_cdda`,
//! `ee_stream_intr_cb_cdda` and their alarm/thunk helpers.

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    CancelAlarm, CpuResumeIntr, CpuSuspendIntr, SysClock, iCancelAlarm, iSetAlarm,
};
use prussia_iop_rt::imports::{
    sceCdBreak, sceCdGetDiskType, sceCdNop, sceCdRE, sceCdReadCDDA, sceCdSC, sceCdSync,
    sceCdstm1Cb, sceSifDmaStat, sceSifSetDma,
};

use crate::iop::verbose_kprintf;
use crate::state::{st, CdromStmDevctl};

const SCECdErABRT: i32 = 1;
const SCECdErREAD: i32 = 0x30;
const SCECdErREADCF: i32 = 0xFD;
const SCECdPSCDDA: i32 = 0x11;
const SCECdPS2CDDA: i32 = 0x13;
const SCECdCDDA: i32 = 0xFD;
const SCECdSecS2368: u8 = 1;
const SCECdSecS2448: u8 = 2;

/// `vsceSifDmaStat` (`cdvdstm.c`, non-XOSD build).
unsafe fn vsceSifDmaStat(dmat: i32) -> i32 {
    sceSifDmaStat(dmat)
}

/// `stm_ee_read_timeout_alarm_cb` (`cdvdstm.c`).
extern "C" fn stm_ee_read_timeout_alarm_cb(userdata: *mut c_void) -> u32 {
    unsafe {
        let sys_clock = userdata as *const SysClock;
        let mut read_timeout = ((*sys_clock).lo / 0x9000) as i32;

        verbose_kprintf(
            0,
            format_args!("Stm EE Read Time Out {}(msec)\n", read_timeout),
        );
        sceCdSC(-18, &mut read_timeout);
        (sceCdBreak() == 0) as u32
    }
}

/// `ee_stream_intr_cb_normal_thunk` (`cdvdstm.c`).
extern "C" fn ee_stream_intr_cb_normal_thunk(userdata: i32) {
    unsafe {
        ee_stream_intr_cb_normal(userdata as *mut c_void);
    }
}

/// `ee_stream_intr_cb_cdda_thunk` (`cdvdstm.c`).
extern "C" fn ee_stream_intr_cb_cdda_thunk(userdata: i32) {
    unsafe {
        ee_stream_intr_cb_cdda(userdata as *mut c_void);
    }
}

/// `ee_stream_handler_normal` (`cdvdstm.c`).
#[inline(never)]
pub(crate) unsafe fn ee_stream_handler_normal(
    instruct: *mut CdromStmDevctl,
    _inbuf_len: i32,
    outres_ptr: *mut i32,
) {
    let mut retryflag: i32 = 0;
    let mut cmdid: u32 = (*instruct).m_cmdid;
    let mut posszarg2_bytes: u32 = (*instruct).m_posszarg2 << 11;
    let mut bankcur_tmp: i32;
    let mut chunks_sectors: u32;
    let mut bankcur_next_tmp1: i32;
    let mut posszarg2_bytes_clamped: i32 = 0;
    let mut dmat1: i32;
    let mut bankcur_next_tmp2: i32;
    let mut posszarg2_bytes_overrun: i32;
    let mut outres_tmp2: i32;
    let mut state: i32 = 0;
    let mut i: u32;

    if st().g_cdvdstm_stmstart_ee == 2 && cmdid != 9 && cmdid != 3 {
        *outres_ptr = 0;
        return;
    }
    match cmdid {
        8 => {
            sceCdSC(2, &mut st().g_cdvdstm_last_error_for_ee);
            if sceCdNop() == 0 {
                sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                *outres_ptr = 0;
                return;
            }
            *outres_ptr = 1;
            return;
        }
        7 => {
            CpuSuspendIntr(&mut state);
            CancelAlarm(
                ee_stream_intr_cb_normal,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            CpuResumeIntr(state);
            sceCdSync(0);
            *outres_ptr = 1;
            CancelAlarm(
                stm_ee_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            return;
        }
        6 => {
            bankcur_tmp = st().g_cdvdstm_bankcur_ee;
            if st().g_cdvdstm_usedmap_ee[bankcur_tmp as usize] == 0 {
                bankcur_tmp += 1;
                if bankcur_tmp as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                    bankcur_tmp = 0;
                }
                if st().g_cdvdstm_usedmap_ee[bankcur_tmp as usize] == 0 {
                    bankcur_tmp = st().g_cdvdstm_bankcur_ee;
                }
            }
            i = 0;
            while i < st().g_cdvdstm_bankcnt2 as u32
                && st().g_cdvdstm_usedmap_ee[bankcur_tmp as usize] != 0
                && st().g_cdvdstm_bankgp_ee != bankcur_tmp
            {
                bankcur_tmp += 1;
                if bankcur_tmp as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                    bankcur_tmp = 0;
                }
                i += 1;
            }
            *outres_ptr = i.wrapping_mul(st().g_cdvdstm_chunksz2 as u32 >> 11) as i32;
            return;
        }
        5 => {
            sceCdstm1Cb(Some(ee_stream_intr_cb_normal_thunk));
            if (*instruct).m_posszarg2 == 0 {
                // Upstream __builtin_trap().
                *outres_ptr = 0;
                return;
            }
            chunks_sectors = (*instruct).m_posszarg1 / (*instruct).m_posszarg2;
            st().g_cdvdstm_bufsz2 = (*instruct).m_posszarg1 as i32;
            st().g_cdvdstm_sectorcount2 = chunks_sectors;
            st().g_cdvdstm_chunksz2 = (chunks_sectors << 11) as i32;
            st().g_cdvdstm_buffer2 = (*instruct).m_buffer;
            st().g_cdvdstm_bankcnt2 = (*instruct).m_posszarg2 as i32;
            verbose_kprintf(
                0,
                format_args!(
                    "Stream Buffer 1Bank {}byte {}banks {}byte used\n",
                    chunks_sectors << 11,
                    (*instruct).m_posszarg2,
                    (chunks_sectors << 11).wrapping_mul((*instruct).m_posszarg2)
                ),
            );
            *outres_ptr = 1;
            return;
        }
        3 => {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_stmstart_ee = 0;
            CancelAlarm(
                ee_stream_intr_cb_normal,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            CpuResumeIntr(state);
            sceCdBreak();
            i = 0;
            while i < st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_usedmap_ee[i as usize] = 0;
                i += 1;
            }
            st().g_cdvdstm_bankoffs_ee = 0;
            st().g_cdvdstm_bankcur_ee = 0;
            st().g_cdvdstm_bankgp_ee = 0;
            *outres_ptr = 1;
            sceCdSync(0);
            st().g_cdvdstm_last_error_for_ee = 0;
            sceCdSC(-2, &mut st().g_cdvdstm_last_error_for_ee);
            CancelAlarm(
                stm_ee_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            return;
        }
        1 => {
            st().g_cdvdstm_mode_ee.datapattern = (*instruct).m_rmode.datapattern;
            st().g_cdvdstm_mode_ee.trycount = (*instruct).m_rmode.trycount;
            st().g_cdvdstm_mode_ee.spindlctrl = (*instruct).m_rmode.spindlctrl;
            st().g_cdvdstm_retryerr_ee = 0;
        }
        _ => {}
    }
    if cmdid == 9 {
        if sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee) != 0 {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_lsn_ee = (*instruct).m_posszarg1;
            i = 0;
            while i < st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_usedmap_ee[i as usize] = 0;
                i += 1;
            }
            st().g_cdvdstm_stmstart_ee = 2;
            CpuResumeIntr(state);
            *outres_ptr = 1;
            return;
        }
        *outres_ptr = 0;
        return;
    }
    if cmdid == 4 {
        retryflag = 1;
        CpuSuspendIntr(&mut state);
        CancelAlarm(
            ee_stream_intr_cb_normal,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
        posszarg2_bytes = 0;
        cmdid = 1;
        CpuResumeIntr(state);
        st().g_cdvdstm_lsn_ee = (*instruct).m_posszarg1;
        st().g_cdvdstm_bankoffs_ee = 0;
        st().g_cdvdstm_bankcur_ee = 0;
        st().g_cdvdstm_bankgp_ee = 0;
        sceCdSync(0);
        CancelAlarm(
            stm_ee_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
    }
    if cmdid == 1 {
        CpuSuspendIntr(&mut state);
        CancelAlarm(
            ee_stream_intr_cb_normal,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
        CpuResumeIntr(state);
        retryflag = 1;
        i = 0;
        while i < st().g_cdvdstm_bankcnt2 as u32 {
            st().g_cdvdstm_usedmap_ee[i as usize] = 0;
            i += 1;
        }
        st().g_cdvdstm_lsn_ee = (*instruct).m_posszarg1;
        sceCdSC(
            -23,
            &mut st().g_cdvdstm_lsn_ee as *mut u32 as *mut i32,
        );
        st().g_cdvdstm_bankoffs_ee = 0;
        st().g_cdvdstm_bankcur_ee = 0;
        sceCdSync(0);
        CancelAlarm(
            stm_ee_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        st().g_cdvdstm_stmstart_ee = 1;
        sceCdSC(2, &mut st().g_cdvdstm_last_error_for_ee);
        if sceCdNop() == 0 {
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            *outres_ptr = 0;
            return;
        }
    }
    posszarg2_bytes_overrun = -1;
    i = 0;
    while i < posszarg2_bytes {
        let posszarg2_bytes_remain = posszarg2_bytes - i;

        if st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] == 0 {
            verbose_kprintf(
                1,
                format_args!(
                    "CD read buffer over run {} {} {} {} {} gp {} pp {}\n",
                    st().g_cdvdstm_usedmap_ee[0],
                    st().g_cdvdstm_usedmap_ee[1],
                    st().g_cdvdstm_usedmap_ee[2],
                    st().g_cdvdstm_usedmap_ee[3],
                    st().g_cdvdstm_usedmap_ee[4],
                    st().g_cdvdstm_bankgp_ee,
                    st().g_cdvdstm_bankcur_ee
                ),
            );
            CpuSuspendIntr(&mut state);
            bankcur_next_tmp1 = st().g_cdvdstm_bankcur_ee;
            st().g_cdvdstm_bankcur_ee += 1;
            if st().g_cdvdstm_bankcur_ee as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_bankcur_ee = 0;
            }
            if st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] == 0 {
                st().g_cdvdstm_bankcur_ee = bankcur_next_tmp1;
            }
            posszarg2_bytes_overrun = (posszarg2_bytes - posszarg2_bytes_remain) as i32;
            CpuResumeIntr(state);
            break;
        }
        posszarg2_bytes_clamped = if ((st().g_cdvdstm_chunksz2 - st().g_cdvdstm_bankoffs_ee) as u32)
            < posszarg2_bytes_remain
        {
            st().g_cdvdstm_chunksz2 - st().g_cdvdstm_bankoffs_ee
        } else {
            posszarg2_bytes_remain as i32
        };
        st().g_cdvdstm_dmat.dest =
            ((*instruct).m_buffer as *mut u8).add(i as usize);
        st().g_cdvdstm_dmat.size = posszarg2_bytes_clamped;
        st().g_cdvdstm_dmat.attr = 0;
        st().g_cdvdstm_dmat.src = (st().g_cdvdstm_buffer2 as *mut u8).add(
            (st().g_cdvdstm_bankcur_ee * st().g_cdvdstm_chunksz2
                + st().g_cdvdstm_bankoffs_ee) as usize,
        );
        if posszarg2_bytes_clamped != 0 {
            loop {
                CpuSuspendIntr(&mut state);
                dmat1 = sceSifSetDma(core::ptr::addr_of!(st().g_cdvdstm_dmat), 1);
                CpuResumeIntr(state);
                if dmat1 != 0 {
                    break;
                }
                prussia_iop_kernel::imports::DelayThread(500);
            }
            st().g_cdvdstm_bankoffs_ee += posszarg2_bytes_clamped;
            while vsceSifDmaStat(dmat1) >= 0 {}
        }
        if st().g_cdvdstm_bankoffs_ee as u32 >= st().g_cdvdstm_chunksz2 as u32 {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_bankoffs_ee = 0;
            st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] = 0;
            bankcur_next_tmp2 = st().g_cdvdstm_bankcur_ee;
            st().g_cdvdstm_bankcur_ee += 1;
            if st().g_cdvdstm_bankcur_ee as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_bankcur_ee = 0;
            }
            if st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] != 0
                && st().g_cdvdstm_bankgp_ee != st().g_cdvdstm_bankcur_ee
            {
                CpuResumeIntr(state);
            } else {
                st().g_cdvdstm_bankcur_ee = bankcur_next_tmp2;
                CpuResumeIntr(state);
                verbose_kprintf(
                    1,
                    format_args!(
                        "CD read buffer over run {} {} {} {} {} gp {} pp {}\n",
                        st().g_cdvdstm_usedmap_ee[0],
                        st().g_cdvdstm_usedmap_ee[1],
                        st().g_cdvdstm_usedmap_ee[2],
                        st().g_cdvdstm_usedmap_ee[3],
                        st().g_cdvdstm_usedmap_ee[4],
                        st().g_cdvdstm_bankgp_ee,
                        st().g_cdvdstm_bankcur_ee
                    ),
                );
                posszarg2_bytes_overrun =
                    (posszarg2_bytes - (posszarg2_bytes_remain - posszarg2_bytes_clamped as u32))
                        as i32;
                break;
            }
        }
        i = i.wrapping_add(posszarg2_bytes_clamped as u32);
    }
    if posszarg2_bytes_overrun == -1 {
        posszarg2_bytes_overrun = posszarg2_bytes as i32;
    }
    outres_tmp2 = if retryflag != 0 {
        1
    } else {
        posszarg2_bytes_overrun / 0x800
    };
    if retryflag == 0 {
        if sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee) != 2
            && outres_tmp2 == 0
            && st().g_cdvdstm_retryerr_ee == 0
        {
            st().g_cdvdstm_retryerr_ee = 273;
        }
        if st().g_cdvdstm_retryerr_ee != 0 {
            outres_tmp2 = (outres_tmp2 as u16 as i32) | (st().g_cdvdstm_retryerr_ee << 16);
            st().g_cdvdstm_retryerr_ee = 0;
        }
    }
    *outres_ptr = outres_tmp2;
}

/// `ee_stream_intr_cb_normal` (`cdvdstm.c`).
pub(crate) extern "C" fn ee_stream_intr_cb_normal(_userdata: *mut c_void) -> u32 {
    unsafe {
        let mut scres_unused: i32 = 0;

        verbose_kprintf(1, format_args!("Intr EE Stm Read call\n"));
        iCancelAlarm(
            stm_ee_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        iCancelAlarm(
            ee_stream_intr_cb_normal,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee);
        if st().g_cdvdstm_last_error_for_ee == 0 {
            match sceCdGetDiskType() {
                0x10 | 0x11 | 0x12 | 0x13 | 0x14 => {}
                _ => st().g_cdvdstm_last_error_for_ee = SCECdErREADCF,
            }
        }
        st().g_cdvdstm_curclk_ee.hi = 0;
        if st().g_cdvdstm_stmstart_ee != 0 {
            st().g_cdvdstm_retrycnt_ee_normal = 0;
        }
        st().g_cdvdstm_curclk_ee.lo = if st().g_cdvdstm_stmstart_ee != 0
            || st().g_cdvdstm_last_error_for_ee != 0
            || st().g_cdvdstm_retrycnt_ee_normal != 0
        {
            0x20F5_8000
        } else {
            0x9000u32.wrapping_mul(sceCdSC(-17, &mut scres_unused) as u32)
        };
        if st().g_cdvdstm_last_error_for_ee != 0 {
            verbose_kprintf(
                1,
                format_args!(
                    "EE Stream read LBN= {} Error code= 0x{:02x} retry= {}\n",
                    st().g_cdvdstm_readlbn_ee_normal,
                    st().g_cdvdstm_last_error_for_ee,
                    st().g_cdvdstm_retrycnt_ee_normal
                ),
            );
            if st().g_cdvdstm_last_error_for_ee == SCECdErREAD
                || st().g_cdvdstm_last_error_for_ee == SCECdErABRT
            {
                if st().g_cdvdstm_retrycnt_ee_normal != 0 {
                    verbose_kprintf(
                        1,
                        format_args!(
                            "On Retry retry {} err {:08x}\n",
                            st().g_cdvdstm_retrycnt_ee_normal,
                            st().g_cdvdstm_last_error_for_ee
                        ),
                    );
                }
                st().g_cdvdstm_retrycnt_ee_normal = 3;
            } else {
                st().g_cdvdstm_retrycnt_ee_normal = 1;
            }
            st().g_cdvdstm_retryerr_ee = st().g_cdvdstm_last_error_for_ee;
        }
        if st().g_cdvdstm_retrycnt_ee_normal != 0 {
            st().g_cdvdstm_retrycnt_ee_normal -= 1;
            let lbn = st().g_cdvdstm_readlbn_ee_normal;
            let r = st().g_cdvdstm_retrycnt_ee_normal;

            if sceCdRE(
                if (lbn as u32) >= (0x10i32.wrapping_mul(r)) as u32 {
                    lbn.wrapping_sub(0x10 * r)
                } else {
                    lbn.wrapping_add(0x10 * r)
                } as u32,
                st().g_cdvdstm_sectorcount2,
                (st().g_cdvdstm_buffer2 as *mut u8)
                    .add((st().g_cdvdstm_bankgp_ee * st().g_cdvdstm_chunksz2) as usize)
                    as *mut c_void,
                core::ptr::addr_of_mut!(st().g_cdvdstm_mode_ee),
            ) != 0
            {
                iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                    stm_ee_read_timeout_alarm_cb,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                );
            } else {
                verbose_kprintf(1, format_args!("Stm Read Call fail\n"));
                st().g_cdvdstm_curclk_ee.lo = 0x708000;
                if iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                    ee_stream_intr_cb_normal,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                ) != 0
                    && sceCdNop() == 0
                {
                    sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                }
                st().g_cdvdstm_retrycnt_ee_normal += 1;
            }
        } else {
            let mut gptmp: i32 = 0;

            if st().g_cdvdstm_stmstart_ee == 0 {
                st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankgp_ee as usize] = 1;
                gptmp = st().g_cdvdstm_bankgp_ee;
                st().g_cdvdstm_bankgp_ee += 1;
                if st().g_cdvdstm_bankgp_ee as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                    st().g_cdvdstm_bankgp_ee = 0;
                }
            }
            if st().g_cdvdstm_stmstart_ee == 0
                && (st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankgp_ee as usize] != 0
                    || st().g_cdvdstm_bankcur_ee == st().g_cdvdstm_bankgp_ee)
            {
                st().g_cdvdstm_bankgp_ee = gptmp;
                st().g_cdvdstm_usedmap_ee[gptmp as usize] = 0;
                verbose_kprintf(
                    1,
                    format_args!(
                        "read Full {} {} {} {} {} gp {} pp {} spn {}\n",
                        st().g_cdvdstm_usedmap_ee[0],
                        st().g_cdvdstm_usedmap_ee[1],
                        st().g_cdvdstm_usedmap_ee[2],
                        st().g_cdvdstm_usedmap_ee[3],
                        st().g_cdvdstm_usedmap_ee[4],
                        st().g_cdvdstm_bankgp_ee,
                        st().g_cdvdstm_bankcur_ee,
                        st().g_cdvdstm_mode_ee.spindlctrl
                    ),
                );
                st().g_cdvdstm_curclk_ee.lo = 0x48000;
                if iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                    ee_stream_intr_cb_normal,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                ) != 0
                    && sceCdNop() == 0
                {
                    sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                }
            } else {
                if st().g_cdvdstm_stmstart_ee == 2 {
                    let mut i: u32 = 0;

                    st().g_cdvdstm_bankoffs_ee = 0;
                    st().g_cdvdstm_bankcur_ee = 0;
                    st().g_cdvdstm_bankgp_ee = 0;
                    while i < st().g_cdvdstm_bankcnt2 as u32 {
                        st().g_cdvdstm_usedmap_ee[i as usize] = 0;
                        i += 1;
                    }
                }
                st().g_cdvdstm_stmstart_ee = 0;
                st().g_cdvdstm_readlbn_ee_normal = st().g_cdvdstm_lsn_ee as i32;
                if sceCdRE(
                    st().g_cdvdstm_lsn_ee,
                    st().g_cdvdstm_sectorcount2,
                    (st().g_cdvdstm_buffer2 as *mut u8)
                        .add((st().g_cdvdstm_bankgp_ee * st().g_cdvdstm_chunksz2) as usize)
                        as *mut c_void,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_mode_ee),
                ) != 0
                {
                    iSetAlarm(
                        core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                        stm_ee_read_timeout_alarm_cb,
                        core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                    );
                } else {
                    verbose_kprintf(1, format_args!("Stm Read Call1 fail\n"));
                    st().g_cdvdstm_curclk_ee.lo = 0x708000;
                    if iSetAlarm(
                        core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                        ee_stream_intr_cb_normal,
                        core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                    ) != 0
                        && sceCdNop() == 0
                    {
                        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                    }
                    st().g_cdvdstm_retrycnt_ee_normal = 1;
                }
                st().g_cdvdstm_lsn_ee = st().g_cdvdstm_lsn_ee.wrapping_add(st().g_cdvdstm_sectorcount2);
            }
        }
        0
    }
}

/// `ee_stream_handler_cdda` (`cdvdstm.c`).
#[inline(never)]
pub(crate) unsafe fn ee_stream_handler_cdda(
    instruct: *mut CdromStmDevctl,
    _inbuf_len: i32,
    outres_ptr: *mut i32,
) {
    let mut cmdid: u32 = (*instruct).m_cmdid;
    let mut posszarg2_bytes: u32 = (*instruct).m_posszarg2.wrapping_mul(st().g_cdvdstm_usedchunksize2 as u32);
    let mut retryflag: i32 = 0;
    let mut bankcur_tmp: i32;
    let mut chunks_sectors: u32;
    let mut bankcur_next_tmp1: i32;
    let mut posszarg2_bytes_clamped: i32 = 0;
    let mut dmat2: i32;
    let mut bankcur_next_tmp2: i32;
    let mut posszarg2_overrun_chunks2: i32;
    let mut posszarg2_bytes_overrun: u32;
    let mut state: i32 = 0;
    let mut i: u32;

    if st().g_cdvdstm_stmstart_ee == 2 && cmdid != 9 && cmdid != 3 {
        *outres_ptr = 0;
        return;
    }
    match cmdid {
        8 => {
            sceCdSC(2, &mut st().g_cdvdstm_last_error_for_ee);
            if sceCdNop() != 0 {
                *outres_ptr = 1;
                return;
            }
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            *outres_ptr = 0;
            return;
        }
        7 => {
            CpuSuspendIntr(&mut state);
            CancelAlarm(
                ee_stream_intr_cb_cdda,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            CpuResumeIntr(state);
            sceCdSync(0);
            *outres_ptr = 1;
            CancelAlarm(
                stm_ee_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            return;
        }
        6 => {
            bankcur_tmp = st().g_cdvdstm_bankcur_ee;
            if st().g_cdvdstm_usedmap_ee[bankcur_tmp as usize] == 0 {
                bankcur_tmp += 1;
                if bankcur_tmp as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                    bankcur_tmp = 0;
                }
                if st().g_cdvdstm_usedmap_ee[bankcur_tmp as usize] == 0 {
                    bankcur_tmp = st().g_cdvdstm_bankcur_ee;
                }
            }
            i = 0;
            while i < st().g_cdvdstm_bankcnt2 as u32
                && st().g_cdvdstm_usedmap_ee[bankcur_tmp as usize] != 0
                && st().g_cdvdstm_bankgp_ee != bankcur_tmp
            {
                bankcur_tmp += 1;
                if bankcur_tmp as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                    bankcur_tmp = 0;
                }
                i += 1;
            }
            if st().g_cdvdstm_usedchunksize2 == 0 {
                // Upstream __builtin_trap().
                *outres_ptr = 0;
                return;
            }
            *outres_ptr =
                i.wrapping_mul((st().g_cdvdstm_chunksz2 / st().g_cdvdstm_usedchunksize2) as u32) as i32;
            return;
        }
        5 => {
            sceCdstm1Cb(Some(ee_stream_intr_cb_cdda_thunk));
            match (*instruct).m_rmode.datapattern {
                x if x == SCECdSecS2368 as u8 => st().g_cdvdstm_usedchunksize2 = 2368,
                x if x == SCECdSecS2448 as u8 => st().g_cdvdstm_usedchunksize2 = 2448,
                _ => st().g_cdvdstm_usedchunksize2 = 0x930,
            }
            if (*instruct).m_posszarg2 == 0 {
                // Upstream __builtin_trap().
                *outres_ptr = 0;
                return;
            }
            chunks_sectors = (*instruct).m_posszarg1 / (*instruct).m_posszarg2;
            st().g_cdvdstm_bufsz2 = (*instruct).m_posszarg1 as i32;
            st().g_cdvdstm_sectorcount2 = chunks_sectors;
            st().g_cdvdstm_chunksz2 = chunks_sectors.wrapping_mul(st().g_cdvdstm_usedchunksize2 as u32) as i32;
            st().g_cdvdstm_buffer2 = (*instruct).m_buffer;
            st().g_cdvdstm_bankcnt2 = (*instruct).m_posszarg2 as i32;
            verbose_kprintf(
                0,
                format_args!(
                    "DA Stream Buffer 1Bank {}byte {}banks {}byte used\n",
                    chunks_sectors.wrapping_mul(st().g_cdvdstm_usedchunksize2 as u32) as i32,
                    (*instruct).m_posszarg2,
                    chunks_sectors
                        .wrapping_mul(st().g_cdvdstm_usedchunksize2 as u32)
                        .wrapping_mul((*instruct).m_posszarg2) as i32
                ),
            );
            *outres_ptr = 1;
            return;
        }
        3 => {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_stmstart_ee = 0;
            CancelAlarm(
                ee_stream_intr_cb_cdda,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            CpuResumeIntr(state);
            sceCdBreak();
            i = 0;
            while i < st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_usedmap_ee[i as usize] = 0;
                i += 1;
            }
            st().g_cdvdstm_bankoffs_ee = 0;
            st().g_cdvdstm_bankcur_ee = 0;
            st().g_cdvdstm_bankgp_ee = 0;
            *outres_ptr = 1;
            sceCdSync(0);
            st().g_cdvdstm_last_error_for_ee = 0;
            sceCdSC(-2, &mut st().g_cdvdstm_last_error_for_ee);
            CancelAlarm(
                stm_ee_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
            );
            return;
        }
        1 => {
            st().g_cdvdstm_mode_ee.datapattern = (*instruct).m_rmode.datapattern;
            st().g_cdvdstm_mode_ee.trycount = (*instruct).m_rmode.trycount;
            st().g_cdvdstm_mode_ee.spindlctrl = (*instruct).m_rmode.spindlctrl;
            st().g_cdvdstm_retryerr_ee = 0;
        }
        _ => {}
    }
    if cmdid == 9 {
        if sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee) != 0 {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_lsn_ee = (*instruct).m_posszarg1;
            i = 0;
            while i < st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_usedmap_ee[i as usize] = 0;
                i += 1;
            }
            st().g_cdvdstm_stmstart_ee = 2;
            CpuResumeIntr(state);
            *outres_ptr = 1;
            return;
        }
        *outres_ptr = 0;
        return;
    }
    if cmdid == 4 {
        retryflag = 1;
        CpuSuspendIntr(&mut state);
        CancelAlarm(
            ee_stream_intr_cb_cdda,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
        posszarg2_bytes = 0;
        cmdid = 1;
        CpuResumeIntr(state);
        st().g_cdvdstm_lsn_ee = (*instruct).m_posszarg1;
        st().g_cdvdstm_bankoffs_ee = 0;
        st().g_cdvdstm_bankcur_ee = 0;
        st().g_cdvdstm_bankgp_ee = 0;
        sceCdSync(0);
        CancelAlarm(
            stm_ee_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
    }
    if cmdid == 1 {
        CpuSuspendIntr(&mut state);
        CancelAlarm(
            ee_stream_intr_cb_cdda,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
        CpuResumeIntr(state);
        retryflag = 1;
        i = 0;
        while i < st().g_cdvdstm_bankcnt2 as u32 {
            st().g_cdvdstm_usedmap_ee[i as usize] = 0;
            i += 1;
        }
        st().g_cdvdstm_lsn_ee = (*instruct).m_posszarg1;
        st().g_cdvdstm_bankoffs_ee = 0;
        st().g_cdvdstm_bankcur_ee = 0;
        sceCdSync(0);
        CancelAlarm(
            stm_ee_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        if st().g_cdvdstm_chunksz2 == 0 {
            // Upstream __builtin_trap().
            *outres_ptr = 0;
            return;
        }
        let posszarg2_chunks: i32 = ((posszarg2_bytes / st().g_cdvdstm_chunksz2 as u32)
            + if posszarg2_bytes % st().g_cdvdstm_chunksz2 as u32 != 0 {
                1
            } else {
                0
            }) as i32;

        st().g_cdvdstm_bankgp_ee = 0;
        while st().g_cdvdstm_bankgp_ee < posszarg2_chunks {
            let outres_tmp2 = sceCdReadCDDA(
                st().g_cdvdstm_lsn_ee,
                st().g_cdvdstm_sectorcount2,
                st().g_cdvdstm_buffer2,
                core::ptr::addr_of_mut!(st().g_cdvdstm_mode_ee),
            );

            sceCdSync(3);
            sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee);
            if st().g_cdvdstm_last_error_for_ee != 0 || outres_tmp2 == 0 {
                sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                *outres_ptr = 0;
                return;
            }
            st().g_cdvdstm_lsn_ee = st().g_cdvdstm_lsn_ee.wrapping_add(st().g_cdvdstm_sectorcount2);
            st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankgp_ee as usize] = 1;
            st().g_cdvdstm_bankgp_ee += 1;
        }
        st().g_cdvdstm_stmstart_ee = 1;
        sceCdSC(2, &mut st().g_cdvdstm_last_error_for_ee);
        if sceCdNop() == 0 {
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
            *outres_ptr = 0;
            return;
        }
    }
    posszarg2_bytes_overrun = 0xFFFF_FFFF;
    i = 0;
    while i < posszarg2_bytes {
        let posszarg2_bytes_remain = posszarg2_bytes - i;

        if st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] == 0 {
            verbose_kprintf(
                1,
                format_args!(
                    "CD read buffer over run {} {} {} {} {} gp {} pp {}\n",
                    st().g_cdvdstm_usedmap_ee[0],
                    st().g_cdvdstm_usedmap_ee[1],
                    st().g_cdvdstm_usedmap_ee[2],
                    st().g_cdvdstm_usedmap_ee[3],
                    st().g_cdvdstm_usedmap_ee[4],
                    st().g_cdvdstm_bankgp_ee,
                    st().g_cdvdstm_bankcur_ee
                ),
            );
            CpuSuspendIntr(&mut state);
            bankcur_next_tmp1 = st().g_cdvdstm_bankcur_ee;
            st().g_cdvdstm_bankcur_ee += 1;
            if st().g_cdvdstm_bankcur_ee as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_bankcur_ee = 0;
            }
            if st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] == 0 {
                st().g_cdvdstm_bankcur_ee = bankcur_next_tmp1;
            }
            posszarg2_bytes_overrun = posszarg2_bytes - posszarg2_bytes_remain;
            CpuResumeIntr(state);
            break;
        }
        posszarg2_bytes_clamped = if ((st().g_cdvdstm_chunksz2 - st().g_cdvdstm_bankoffs_ee) as u32)
            < posszarg2_bytes_remain
        {
            st().g_cdvdstm_chunksz2 - st().g_cdvdstm_bankoffs_ee
        } else {
            posszarg2_bytes_remain as i32
        };
        st().g_cdvdstm_dmat2.dest = ((*instruct).m_buffer as *mut u8).add(i as usize);
        st().g_cdvdstm_dmat2.size = posszarg2_bytes_clamped;
        st().g_cdvdstm_dmat2.attr = 0;
        st().g_cdvdstm_dmat2.src = (st().g_cdvdstm_buffer2 as *mut u8).add(
            (st().g_cdvdstm_bankcur_ee * st().g_cdvdstm_chunksz2
                + st().g_cdvdstm_bankoffs_ee) as usize,
        );
        if posszarg2_bytes_clamped != 0 {
            loop {
                CpuSuspendIntr(&mut state);
                dmat2 = sceSifSetDma(core::ptr::addr_of!(st().g_cdvdstm_dmat2), 1);
                CpuResumeIntr(state);
                if dmat2 != 0 {
                    break;
                }
                prussia_iop_kernel::imports::DelayThread(500);
            }
            st().g_cdvdstm_bankoffs_ee += posszarg2_bytes_clamped;
            while vsceSifDmaStat(dmat2) >= 0 {}
        }
        if st().g_cdvdstm_bankoffs_ee as u32 >= st().g_cdvdstm_chunksz2 as u32 {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_bankoffs_ee = 0;
            st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] = 0;
            bankcur_next_tmp2 = st().g_cdvdstm_bankcur_ee;
            st().g_cdvdstm_bankcur_ee += 1;
            if st().g_cdvdstm_bankcur_ee as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                st().g_cdvdstm_bankcur_ee = 0;
            }
            if st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankcur_ee as usize] != 0
                && st().g_cdvdstm_bankgp_ee != st().g_cdvdstm_bankcur_ee
            {
                CpuResumeIntr(state);
            } else {
                st().g_cdvdstm_bankcur_ee = bankcur_next_tmp2;
                CpuResumeIntr(state);
                verbose_kprintf(
                    1,
                    format_args!(
                        "CD read buffer over run {} {} {} {} {} gp {} pp {}\n",
                        st().g_cdvdstm_usedmap_ee[0],
                        st().g_cdvdstm_usedmap_ee[1],
                        st().g_cdvdstm_usedmap_ee[2],
                        st().g_cdvdstm_usedmap_ee[3],
                        st().g_cdvdstm_usedmap_ee[4],
                        st().g_cdvdstm_bankgp_ee,
                        st().g_cdvdstm_bankcur_ee
                    ),
                );
                posszarg2_bytes_overrun = posszarg2_bytes
                    .wrapping_sub(posszarg2_bytes_remain.wrapping_sub(posszarg2_bytes_clamped as u32));
                break;
            }
        }
        i = i.wrapping_add(posszarg2_bytes_clamped as u32);
    }
    if posszarg2_bytes_overrun == 0xFFFF_FFFF {
        posszarg2_bytes_overrun = posszarg2_bytes;
    }
    if st().g_cdvdstm_usedchunksize2 == 0 {
        // Upstream __builtin_trap().
        *outres_ptr = 0;
        return;
    }
    posszarg2_overrun_chunks2 =
        (posszarg2_bytes_overrun / st().g_cdvdstm_usedchunksize2 as u32) as i32;
    if retryflag != 0 {
        *outres_ptr = 1;
        return;
    }
    if sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee) != 2
        && posszarg2_overrun_chunks2 == 0
        && st().g_cdvdstm_retryerr_ee == 0
    {
        st().g_cdvdstm_retryerr_ee = 273;
    }
    if st().g_cdvdstm_retryerr_ee != 0 {
        posszarg2_overrun_chunks2 =
            (posszarg2_overrun_chunks2 as u16 as i32) | (st().g_cdvdstm_retryerr_ee << 16);
        st().g_cdvdstm_retryerr_ee = 0;
    }
    *outres_ptr = posszarg2_overrun_chunks2;
}

/// `ee_stream_intr_cb_cdda` (`cdvdstm.c`).
pub(crate) extern "C" fn ee_stream_intr_cb_cdda(_userdata: *mut c_void) -> u32 {
    unsafe {
        let mut scres_unused: i32 = 0;

        verbose_kprintf(1, format_args!("Intr EE DA Stm Read call\n"));
        iCancelAlarm(
            stm_ee_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        iCancelAlarm(
            ee_stream_intr_cb_cdda,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
        );
        sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_ee);
        if st().g_cdvdstm_last_error_for_ee == 0 {
            match sceCdGetDiskType() {
                SCECdPSCDDA | SCECdPS2CDDA | 0x21 | SCECdCDDA => {}
                _ => st().g_cdvdstm_last_error_for_ee = SCECdErREADCF,
            }
        }
        st().g_cdvdstm_curclk_ee.hi = 0;
        if st().g_cdvdstm_stmstart_ee != 0 {
            st().g_cdvdstm_retrycnt_ee_cdda = 0;
        }
        st().g_cdvdstm_curclk_ee.lo = if st().g_cdvdstm_stmstart_ee != 0
            || st().g_cdvdstm_last_error_for_ee != 0
            || st().g_cdvdstm_retrycnt_ee_cdda != 0
        {
            0x20F5_8000
        } else {
            0x9000u32.wrapping_mul(sceCdSC(-17, &mut scres_unused) as u32)
        };
        if st().g_cdvdstm_last_error_for_ee != 0 {
            verbose_kprintf(
                1,
                format_args!(
                    "EE Stream read LBN= {} Error code= 0x{:02x} retry= {}\n",
                    st().g_cdvdstm_readlbn_ee_cdda,
                    st().g_cdvdstm_last_error_for_ee,
                    st().g_cdvdstm_retrycnt_ee_cdda
                ),
            );
            if st().g_cdvdstm_last_error_for_ee == SCECdErREAD
                || st().g_cdvdstm_last_error_for_ee == SCECdErABRT
            {
                if st().g_cdvdstm_retrycnt_ee_cdda != 0 {
                    verbose_kprintf(
                        1,
                        format_args!(
                            "On Retry retry {} err {:08x}\n",
                            st().g_cdvdstm_retrycnt_ee_cdda,
                            st().g_cdvdstm_last_error_for_ee
                        ),
                    );
                }
                st().g_cdvdstm_retrycnt_ee_cdda = 4;
            } else {
                st().g_cdvdstm_retrycnt_ee_cdda = 1;
            }
            st().g_cdvdstm_retryerr_ee = st().g_cdvdstm_last_error_for_ee;
        } else {
            st().g_cdvdstm_retrycnt_ee_cdda = 0;
        }
        if st().g_cdvdstm_retrycnt_ee_cdda != 0 {
            st().g_cdvdstm_retrycnt_ee_cdda -= 1;
            if st().g_cdvdstm_retrycnt_ee_cdda == 0
                && (st().g_cdvdstm_last_error_for_ee == SCECdErREAD
                    || st().g_cdvdstm_last_error_for_ee == SCECdErABRT)
            {
                st().g_cdvdstm_readlbn_ee_cdda = st().g_cdvdstm_lsn_ee.wrapping_add(
                    (if st().g_cdvdstm_sectorcount2 < 0x1D {
                        0x1D - st().g_cdvdstm_sectorcount2
                    } else {
                        0
                    }) as u32,
                );
                st().g_cdvdstm_lsn_ee = st()
                    .g_cdvdstm_readlbn_ee_cdda
                    .wrapping_add(st().g_cdvdstm_sectorcount2);
            }
            if sceCdReadCDDA(
                st().g_cdvdstm_readlbn_ee_cdda,
                st().g_cdvdstm_sectorcount2,
                (st().g_cdvdstm_buffer2 as *mut u8)
                    .add((st().g_cdvdstm_bankgp_ee * st().g_cdvdstm_chunksz2) as usize)
                    as *mut c_void,
                core::ptr::addr_of_mut!(st().g_cdvdstm_mode_ee),
            ) != 0
            {
                iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                    stm_ee_read_timeout_alarm_cb,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                );
            } else {
                verbose_kprintf(1, format_args!("Stm Read Call fail\n"));
                st().g_cdvdstm_curclk_ee.lo = 0x708000;
                if iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                    ee_stream_intr_cb_cdda,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                ) != 0
                    && sceCdNop() == 0
                {
                    sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                }
                st().g_cdvdstm_retrycnt_ee_cdda += 1;
            }
        } else {
            let mut gptmp: i32 = 0;

            if st().g_cdvdstm_stmstart_ee == 0 {
                st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankgp_ee as usize] = 1;
                gptmp = st().g_cdvdstm_bankgp_ee;
                st().g_cdvdstm_bankgp_ee += 1;
                if st().g_cdvdstm_bankgp_ee as u32 >= st().g_cdvdstm_bankcnt2 as u32 {
                    st().g_cdvdstm_bankgp_ee = 0;
                }
            }
            if st().g_cdvdstm_stmstart_ee == 0
                && (st().g_cdvdstm_usedmap_ee[st().g_cdvdstm_bankgp_ee as usize] != 0
                    || st().g_cdvdstm_bankcur_ee == st().g_cdvdstm_bankgp_ee)
            {
                st().g_cdvdstm_bankgp_ee = gptmp;
                st().g_cdvdstm_usedmap_ee[gptmp as usize] = 0;
                verbose_kprintf(
                    1,
                    format_args!(
                        "read Full {} {} {} {} {} gp {} pp {} spn {}\n",
                        st().g_cdvdstm_usedmap_ee[0],
                        st().g_cdvdstm_usedmap_ee[1],
                        st().g_cdvdstm_usedmap_ee[2],
                        st().g_cdvdstm_usedmap_ee[3],
                        st().g_cdvdstm_usedmap_ee[4],
                        st().g_cdvdstm_bankgp_ee,
                        st().g_cdvdstm_bankcur_ee,
                        st().g_cdvdstm_mode_ee.spindlctrl
                    ),
                );
                st().g_cdvdstm_curclk_ee.lo = 0x48000;
                if iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                    ee_stream_intr_cb_cdda,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                ) != 0
                    && sceCdNop() == 0
                {
                    sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                }
            } else {
                if st().g_cdvdstm_stmstart_ee == 2 {
                    let mut i: u32 = 0;

                    st().g_cdvdstm_bankoffs_ee = 0;
                    st().g_cdvdstm_bankcur_ee = 0;
                    st().g_cdvdstm_bankgp_ee = 0;
                    while i < st().g_cdvdstm_bankcnt2 as u32 {
                        st().g_cdvdstm_usedmap_ee[i as usize] = 0;
                        i += 1;
                    }
                }
                st().g_cdvdstm_stmstart_ee = 0;
                st().g_cdvdstm_readlbn_ee_cdda = st().g_cdvdstm_lsn_ee;
                if sceCdReadCDDA(
                    st().g_cdvdstm_lsn_ee,
                    st().g_cdvdstm_sectorcount2,
                    (st().g_cdvdstm_buffer2 as *mut u8)
                        .add((st().g_cdvdstm_bankgp_ee * st().g_cdvdstm_chunksz2) as usize)
                        as *mut c_void,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_mode_ee),
                ) != 0
                {
                    iSetAlarm(
                        core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                        stm_ee_read_timeout_alarm_cb,
                        core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                    );
                } else {
                    verbose_kprintf(1, format_args!("Stm Read Call1 fail\n"));
                    st().g_cdvdstm_curclk_ee.lo = 0x708000;
                    if iSetAlarm(
                        core::ptr::addr_of!(st().g_cdvdstm_curclk_ee),
                        ee_stream_intr_cb_cdda,
                        core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_ee) as *mut c_void,
                    ) != 0
                        && sceCdNop() == 0
                    {
                        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_ee);
                    }
                    st().g_cdvdstm_retrycnt_ee_cdda = 1;
                }
                st().g_cdvdstm_lsn_ee = st().g_cdvdstm_lsn_ee.wrapping_add(st().g_cdvdstm_sectorcount2);
            }
        }
        0
    }
}
