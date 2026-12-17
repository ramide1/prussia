//! IOP-side CD streaming engine (`cdvdstm.c`): `iop_stream_handler`,
//! `iop_stream_intr_cb` and `sceCdStream0`.

use core::ffi::c_void;
use core::fmt::Write;

use prussia_iop_kernel::console::IopConsole;
use prussia_iop_kernel::eventflag::WEF_AND;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, SysClock, WaitEventFlag, iCancelAlarm, iSetAlarm,
};
use prussia_iop_rt::imports::{
    sceCdBreak, sceCdGetDiskType, sceCdNop, sceCdRE, sceCdSC, sceCdSync, sceCdstm0Cb, CdRMode,
};

use crate::state::st;
use crate::{vCancelAlarm, vClearEventFlag, vSetEventFlag};

const SCECdErABRT: i32 = 1;
const SCECdErREAD: i32 = 0x30;
const SCECdErREADCF: i32 = 0xFD;

/// `VERBOSE_KPRINTF` (`cdvdman.h`).
pub(crate) fn verbose_kprintf(level: i32, args: core::fmt::Arguments) {
    if st().g_verbose_level >= level {
        let mut c = IopConsole::new();

        let _ = c.write_fmt(args);
    }
}

/// `stm_iop_read_timeout_alarm_cb` (`cdvdstm.c`).
extern "C" fn stm_iop_read_timeout_alarm_cb(userdata: *mut c_void) -> u32 {
    unsafe {
        let sys_clock = userdata as *const SysClock;

        verbose_kprintf(
            1,
            format_args!(
                "Stm Iop Read Time Out {}(msec)\n",
                (*sys_clock).lo / 0x9000
            ),
        );
        (sceCdBreak() == 0) as u32
    }
}

/// `iop_stream_intr_cb_thunk` (`cdvdstm.c`).
extern "C" fn iop_stream_intr_cb_thunk(userdata: i32) {
    unsafe {
        iop_stream_intr_cb(userdata as *mut c_void);
    }
}

/// `sceCdStream0_inner` (`cdvdstm.c`).
unsafe fn sceCdStream0_inner(
    rdsize: u32,
    addrarg: *mut i8,
    modearg: i32,
    error_ptr: *mut i32,
) -> i32 {
    let mut cur_size: i32 = 0;
    let mut streamres: u32;
    let mut last_error: i32 = 0;
    let mut efbits: u32 = 0;
    let mut err: i32;

    verbose_kprintf(
        1,
        format_args!(
            "sceCdStream0 call read size= {} mode= {} addr= {:08x}\n",
            rdsize, modearg, addrarg as u32
        ),
    );
    if sceCdSC(-1, &mut last_error) == 0 {
        return 0;
    }
    *error_ptr = 0;
    if modearg == 0 {
        return iop_stream_handler(
            0,
            rdsize,
            addrarg as *mut c_void,
            2,
            core::ptr::addr_of!(st().g_rmode_for_stream0),
            error_ptr,
        ) as i32;
    }
    vSetEventFlag();
    err = 0;
    streamres = 0;
    while err == 0 || streamres != 0 {
        WaitEventFlag(st().g_cdvdman_intr_efid, 8, WEF_AND, &mut efbits);
        streamres = iop_stream_handler(
            0,
            rdsize.wrapping_sub(cur_size as u32),
            addrarg.add(cur_size as usize) as *mut c_void,
            2,
            core::ptr::addr_of!(st().g_rmode_for_stream0),
            &mut err,
        );
        if rdsize.wrapping_sub(cur_size as u32) != streamres {
            vClearEventFlag();
        }
        cur_size = cur_size.wrapping_add(streamres as i32);
        if err != 0 {
            *error_ptr = err;
        }
        verbose_kprintf(
            1,
            format_args!(
                "sceCdStream0 BLK cur_size= {} req_size= {} err 0x{:x}\n",
                cur_size, rdsize, err
            ),
        );
        if cur_size as u32 == rdsize {
            break;
        }
    }
    cur_size
}

/// `sceCdStream0` (`cdvdstm.c`).
pub(crate) unsafe fn sceCdStream0(
    rdsize_sectors: i32,
    addrarg: *mut i8,
    modearg: i32,
    error_ptr: *mut i32,
) -> i32 {
    sceCdStream0_inner(
        (rdsize_sectors << 11) as u32,
        addrarg,
        modearg,
        error_ptr,
    ) / 0x800
}

/// `iop_stream_handler` (`cdvdstm.c`).
#[inline(never)]
pub(crate) unsafe fn iop_stream_handler(
    posszarg1: u32,
    mut posszarg2: u32,
    buffer: *mut c_void,
    mut cmdid: i32,
    rmode: *const CdRMode,
    error_ptr: *mut i32,
) -> u32 {
    let mut retryflag: i32 = 0;
    let mut bankcur_tmp: i32;
    let mut i: u32;
    let mut written_chunk_size_tmp: u32;
    let mut bankcur_next_tmp1: i32;
    let mut chunk_size: i32 = 0;
    let mut bankcur_next_tmp2: i32;
    let mut state: i32 = 0;

    verbose_kprintf(1, format_args!("CD Stream Call mode= {}\n", cmdid));
    *error_ptr = 0;
    if st().g_cdvdstm_stmstart_iop == 2 && cmdid != 9 && cmdid != 3 {
        return 0;
    }
    match cmdid {
        8 => {
            sceCdSC(1, &mut st().g_cdvdstm_last_error_for_iop);
            if sceCdNop() != 0 {
                return 1;
            }
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_iop);
            return 0;
        }
        7 => {
            CpuSuspendIntr(&mut state);
            vCancelAlarm(
                iop_stream_intr_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_iop);
            CpuResumeIntr(state);
            sceCdSync(0);
            vCancelAlarm(
                stm_iop_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
            );
            return 1;
        }
        6 => {
            bankcur_tmp = st().g_cdvdstm_bankcur_iop;
            if st().g_cdvdstm_usedmap_iop[bankcur_tmp as usize] == 0 {
                bankcur_tmp += 1;
                if bankcur_tmp as u32 >= st().g_cdvdstm_bankmax as u32 {
                    bankcur_tmp = 0;
                }
                if st().g_cdvdstm_usedmap_iop[bankcur_tmp as usize] == 0 {
                    bankcur_tmp = st().g_cdvdstm_bankcur_iop;
                }
            }
            i = 0;
            while i < st().g_cdvdstm_bankmax as u32
                && st().g_cdvdstm_usedmap_iop[bankcur_tmp as usize] != 0
                && st().g_cdvdstm_bankgp_iop != bankcur_tmp
            {
                bankcur_tmp += 1;
                if bankcur_tmp as u32 >= st().g_cdvdstm_bankmax as u32 {
                    bankcur_tmp = 0;
                }
                i += 1;
            }
            return i.wrapping_mul(st().g_cdvdstm_numbytes as u32 >> 11);
        }
        5 => {
            sceCdstm0Cb(Some(iop_stream_intr_cb_thunk));
            st().g_cdvdstm_bufmax = posszarg1 as i32;
            st().g_cdvdstm_sectorcount = if posszarg2 != 0 { posszarg1 / posszarg2 } else { 0 };
            st().g_cdvdstm_numbytes = (st().g_cdvdstm_sectorcount << 11) as i32;
            st().g_cdvdstm_buffer = buffer;
            st().g_cdvdstm_bankmax = posszarg2 as i32;
            verbose_kprintf(
                0,
                format_args!(
                    "Stream Buffer 1Bank {}byte {}banks addr:{:08x} {}byte used.\n",
                    st().g_cdvdstm_numbytes,
                    posszarg2,
                    buffer as u32,
                    (st().g_cdvdstm_numbytes as u32).wrapping_mul(posszarg2)
                ),
            );
            return 1;
        }
        3 => {
            CpuSuspendIntr(&mut state);
            st().g_cdvdstm_stmstart_iop = 0;
            vCancelAlarm(
                iop_stream_intr_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_iop);
            CpuResumeIntr(state);
            sceCdBreak();
            i = 0;
            while i < st().g_cdvdstm_bankmax as u32 {
                st().g_cdvdstm_usedmap_iop[i as usize] = 0;
                i += 1;
            }
            st().g_cdvdstm_bankoffs_iop = 0;
            st().g_cdvdstm_bankcur_iop = 0;
            st().g_cdvdstm_bankgp_iop = 0;
            sceCdSync(0);
            st().g_cdvdstm_last_error_for_iop = 0;
            sceCdSC(-2, &mut st().g_cdvdstm_last_error_for_iop);
            vCancelAlarm(
                stm_iop_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
            );
            return 1;
        }
        9 => {
            if sceCdSC(-1, &mut st().g_cdvdstm_last_error_for_iop) != 0 {
                CpuSuspendIntr(&mut state);
                st().g_cdvdstm_lsn_iop = posszarg1;
                i = 0;
                while i < st().g_cdvdstm_bankmax as u32 {
                    st().g_cdvdstm_usedmap_iop[i as usize] = 0;
                    i += 1;
                }
                st().g_cdvdstm_stmstart_iop = 2;
                CpuResumeIntr(state);
                return 1;
            }
            return 0;
        }
        1 => {
            st().g_cdvdstm_mode_iop.datapattern = (*rmode).datapattern;
            st().g_cdvdstm_mode_iop.trycount = (*rmode).trycount;
            st().g_cdvdstm_mode_iop.spindlctrl = (*rmode).spindlctrl;
            st().g_cdvdstm_retryerr_iop = 0;
        }
        4 => {
            CpuSuspendIntr(&mut state);
            vCancelAlarm(
                iop_stream_intr_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
            );
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_iop);
            retryflag = 1;
            CpuResumeIntr(state);
            posszarg2 = 0;
            cmdid = 1;
            st().g_cdvdstm_lsn_iop = posszarg1;
            st().g_cdvdstm_bankoffs_iop = 0;
            st().g_cdvdstm_bankcur_iop = 0;
            st().g_cdvdstm_bankgp_iop = 0;
            sceCdSync(0);
            vCancelAlarm(
                stm_iop_read_timeout_alarm_cb,
                core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
            );
        }
        _ => {}
    }
    if cmdid == 1 {
        CpuSuspendIntr(&mut state);
        retryflag = 1;
        vCancelAlarm(
            iop_stream_intr_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
        );
        sceCdSC(0, &mut st().g_cdvdstm_last_error_for_iop);
        CpuResumeIntr(state);
        i = 0;
        while i < st().g_cdvdstm_bankmax as u32 {
            st().g_cdvdstm_usedmap_iop[i as usize] = 0;
            i += 1;
        }
        st().g_cdvdstm_lsn_iop = posszarg1;
        sceCdSC(-23, &mut st().g_cdvdstm_lsn_iop as *mut u32 as *mut i32);
        st().g_cdvdstm_bankoffs_iop = 0;
        st().g_cdvdstm_bankcur_iop = 0;
        st().g_cdvdstm_bankgp_iop = 0;
        sceCdSync(0);
        vCancelAlarm(
            stm_iop_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
        );
        st().g_cdvdstm_stmstart_iop = 1;
        sceCdSC(1, &mut st().g_cdvdstm_last_error_for_iop);
        if sceCdNop() == 0 {
            sceCdSC(0, &mut st().g_cdvdstm_last_error_for_iop);
            return 0;
        }
    }
    CpuSuspendIntr(&mut state);
    written_chunk_size_tmp = 0xFFFF_FFFF;
    i = 0;
    while i < posszarg2 {
        if st().g_cdvdstm_usedmap_iop[st().g_cdvdstm_bankcur_iop as usize] == 0 {
            verbose_kprintf(
                1,
                format_args!(
                    "CD read buffer over run {} {} {} {} {} gp {} pp {}\n",
                    st().g_cdvdstm_usedmap_iop[0],
                    st().g_cdvdstm_usedmap_iop[1],
                    st().g_cdvdstm_usedmap_iop[2],
                    st().g_cdvdstm_usedmap_iop[3],
                    st().g_cdvdstm_usedmap_iop[4],
                    st().g_cdvdstm_bankgp_iop,
                    st().g_cdvdstm_bankcur_iop
                ),
            );
            bankcur_next_tmp1 = st().g_cdvdstm_bankcur_iop;
            st().g_cdvdstm_bankcur_iop += 1;
            if st().g_cdvdstm_bankcur_iop as u32 >= st().g_cdvdstm_bankmax as u32 {
                st().g_cdvdstm_bankcur_iop = 0;
            }
            written_chunk_size_tmp = i;
            if st().g_cdvdstm_usedmap_iop[st().g_cdvdstm_bankcur_iop as usize] == 0 {
                st().g_cdvdstm_bankcur_iop = bankcur_next_tmp1;
            }
            break;
        }
        if st().g_cdvdstm_bankoffs_iop as u32 >= st().g_cdvdstm_numbytes as u32 {
            st().g_cdvdstm_bankoffs_iop = 0;
            st().g_cdvdstm_usedmap_iop[st().g_cdvdstm_bankcur_iop as usize] = 0;
            bankcur_next_tmp2 = st().g_cdvdstm_bankcur_iop;
            st().g_cdvdstm_bankcur_iop += 1;
            if st().g_cdvdstm_bankcur_iop as u32 >= st().g_cdvdstm_bankmax as u32 {
                st().g_cdvdstm_bankcur_iop = 0;
            }
            if st().g_cdvdstm_usedmap_iop[st().g_cdvdstm_bankcur_iop as usize] != 0
                || st().g_cdvdstm_bankgp_iop == st().g_cdvdstm_bankcur_iop
            {
                st().g_cdvdstm_bankcur_iop = bankcur_next_tmp2;
                written_chunk_size_tmp = i;
                verbose_kprintf(
                    1,
                    format_args!(
                        "CD read buffer over run {} {} {} {} {} gp {} pp {}\n",
                        st().g_cdvdstm_usedmap_iop[0],
                        st().g_cdvdstm_usedmap_iop[1],
                        st().g_cdvdstm_usedmap_iop[2],
                        st().g_cdvdstm_usedmap_iop[3],
                        st().g_cdvdstm_usedmap_iop[4],
                        st().g_cdvdstm_bankgp_iop,
                        st().g_cdvdstm_bankcur_iop
                    ),
                );
                break;
            }
        }
        core::ptr::copy_nonoverlapping(
            (st().g_cdvdstm_buffer as *mut u8)
                .add((st().g_cdvdstm_bankcur_iop * st().g_cdvdstm_numbytes + st().g_cdvdstm_bankoffs_iop) as usize),
            (buffer as *mut u8).add(i as usize),
            0x800,
        );
        chunk_size = if 0x800u32 > posszarg2 - i {
            (posszarg2 - i) as i32
        } else {
            0x800
        };
        st().g_cdvdstm_bankoffs_iop += chunk_size;
        i = i.wrapping_add(chunk_size as u32);
    }
    if written_chunk_size_tmp == 0xFFFF_FFFF {
        written_chunk_size_tmp = posszarg2;
    }
    CpuResumeIntr(state);
    if retryflag == 0 {
        let mut last_error: i32 = 0;

        if sceCdSC(-1, &mut last_error) != 1
            && written_chunk_size_tmp == 0
            && st().g_cdvdstm_retryerr_iop == 0
        {
            st().g_cdvdstm_retryerr_iop = 273;
        }
        *error_ptr = st().g_cdvdstm_retryerr_iop;
        st().g_cdvdstm_retryerr_iop = 0;
        return written_chunk_size_tmp;
    }
    1
}

/// `iop_stream_intr_cb` (`cdvdstm.c`).
pub(crate) extern "C" fn iop_stream_intr_cb(_userdata: *mut c_void) -> u32 {
    unsafe {
        let mut last_error: i32 = 0;
        let mut scres_unused: i32 = 0;

        verbose_kprintf(1, format_args!("Intr Read call\n"));
        iCancelAlarm(
            stm_iop_read_timeout_alarm_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
        );
        iCancelAlarm(
            iop_stream_intr_cb,
            core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
        );
        sceCdSC(-1, &mut last_error);
        if last_error == 0 {
            match sceCdGetDiskType() {
                0x10 | 0x11 | 0x12 | 0x13 | 0x14 => {}
                _ => last_error = SCECdErREADCF,
            }
        }
        st().g_cdvdstm_curclk_iop.hi = 0;
        if st().g_cdvdstm_stmstart_iop != 0 {
            st().g_cdvdstm_retrycnt_iop = 0;
        }
        if st().g_cdvdstm_stmstart_iop != 0
            || last_error != 0
            || st().g_cdvdstm_retrycnt_iop != 0
        {
            verbose_kprintf(
                1,
                format_args!(
                    "Stm Rtry stmstart:{} err:{:02x} retry:{}\n",
                    st().g_cdvdstm_stmstart_iop,
                    last_error,
                    st().g_cdvdstm_retrycnt_iop
                ),
            );
        }
        st().g_cdvdstm_curclk_iop.lo = if st().g_cdvdstm_stmstart_iop != 0
            || last_error != 0
            || st().g_cdvdstm_retrycnt_iop != 0
        {
            0x20F5_8000
        } else {
            0x9000u32.wrapping_mul(sceCdSC(-17, &mut scres_unused) as u32)
        };
        if last_error != 0 {
            verbose_kprintf(
                1,
                format_args!(
                    "IOP Stream read Error code= 0x{:02x} retry= {}\n",
                    last_error,
                    st().g_cdvdstm_retrycnt_iop
                ),
            );
            if last_error == SCECdErREAD || last_error == SCECdErABRT {
                verbose_kprintf(1, format_args!("On err {:08x}\n", last_error));
                if st().g_cdvdstm_retrycnt_iop != 0 {
                    st().g_cdvdstm_retryerr_iop = last_error;
                }
                st().g_cdvdstm_retrycnt_iop = 3;
            } else {
                st().g_cdvdstm_retryerr_iop = last_error;
                st().g_cdvdstm_retrycnt_iop = 1;
            }
        }
        if st().g_cdvdstm_retrycnt_iop != 0 {
            st().g_cdvdstm_retrycnt_iop -= 1;
            let tgt = st().g_cdvdstm_tgt;
            let r = st().g_cdvdstm_retrycnt_iop;

            let tgttmp = if tgt as u32 >= (0x10i32.wrapping_mul(r)) as u32 {
                tgt.wrapping_sub(0x10 * r)
            } else {
                tgt.wrapping_add(0x10 * r)
            };

            verbose_kprintf(
                1,
                format_args!("Stm Rtry Start Tgt={} Cur= {}\n", tgt, tgttmp),
            );
            if sceCdRE(
                tgttmp as u32,
                st().g_cdvdstm_sectorcount,
                (st().g_cdvdstm_buffer as *mut u8)
                    .add((st().g_cdvdstm_bankgp_iop * st().g_cdvdstm_numbytes) as usize)
                    as *mut c_void,
                core::ptr::addr_of_mut!(st().g_cdvdstm_mode_iop),
            ) != 0
            {
                iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_iop),
                    stm_iop_read_timeout_alarm_cb,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
                );
            } else {
                st().g_cdvdstm_curclk_iop.lo = 0x708000;
                if iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_iop),
                    iop_stream_intr_cb,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
                ) != 0
                    && sceCdNop() == 0
                {
                    sceCdSC(0, &mut last_error);
                }
                st().g_cdvdstm_retrycnt_iop += 1;
            }
            return 0;
        } else {
            let mut gptmp: i32 = 0;

            if st().g_cdvdstm_stmstart_iop == 0 {
                st().g_cdvdstm_usedmap_iop[st().g_cdvdstm_bankgp_iop as usize] = 1;
                gptmp = st().g_cdvdstm_bankgp_iop;
                st().g_cdvdstm_bankgp_iop += 1;
                if st().g_cdvdstm_bankgp_iop as u32 >= st().g_cdvdstm_bankmax as u32 {
                    st().g_cdvdstm_bankgp_iop = 0;
                }
            }
            if st().g_cdvdstm_stmstart_iop == 0
                && (st().g_cdvdstm_usedmap_iop[st().g_cdvdstm_bankgp_iop as usize] != 0
                    || st().g_cdvdstm_bankcur_iop == st().g_cdvdstm_bankgp_iop)
            {
                st().g_cdvdstm_bankgp_iop = gptmp;
                st().g_cdvdstm_usedmap_iop[gptmp as usize] = 0;
                verbose_kprintf(
                    1,
                    format_args!(
                        "read Full {} {} {} {} {} gp {} pp {} spn {}\n",
                        st().g_cdvdstm_usedmap_iop[0],
                        st().g_cdvdstm_usedmap_iop[1],
                        st().g_cdvdstm_usedmap_iop[2],
                        st().g_cdvdstm_usedmap_iop[3],
                        st().g_cdvdstm_usedmap_iop[4],
                        st().g_cdvdstm_bankgp_iop,
                        st().g_cdvdstm_bankcur_iop,
                        st().g_cdvdstm_mode_iop.spindlctrl
                    ),
                );
                st().g_cdvdstm_curclk_iop.lo = 0x48000;
                if iSetAlarm(
                    core::ptr::addr_of!(st().g_cdvdstm_curclk_iop),
                    iop_stream_intr_cb,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
                ) != 0
                    && sceCdNop() == 0
                {
                    sceCdSC(0, &mut last_error);
                }
            } else {
                if st().g_cdvdstm_stmstart_iop == 2 {
                    let mut i: u32 = 0;

                    st().g_cdvdstm_bankoffs_iop = 0;
                    st().g_cdvdstm_bankcur_iop = 0;
                    st().g_cdvdstm_bankgp_iop = 0;
                    while i < st().g_cdvdstm_bankmax as u32 {
                        st().g_cdvdstm_usedmap_iop[i as usize] = 0;
                        i += 1;
                    }
                }
                st().g_cdvdstm_stmstart_iop = 0;
                st().g_cdvdstm_tgt = st().g_cdvdstm_lsn_iop as i32;
                if sceCdRE(
                    st().g_cdvdstm_lsn_iop,
                    st().g_cdvdstm_sectorcount,
                    (st().g_cdvdstm_buffer as *mut u8)
                        .add((st().g_cdvdstm_bankgp_iop * st().g_cdvdstm_numbytes) as usize)
                        as *mut c_void,
                    core::ptr::addr_of_mut!(st().g_cdvdstm_mode_iop),
                ) != 0
                {
                    iSetAlarm(
                        core::ptr::addr_of!(st().g_cdvdstm_curclk_iop),
                        stm_iop_read_timeout_alarm_cb,
                        core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
                    );
                } else {
                    st().g_cdvdstm_curclk_iop.lo = 0x708000;
                    if iSetAlarm(
                        core::ptr::addr_of!(st().g_cdvdstm_curclk_iop),
                        iop_stream_intr_cb,
                        core::ptr::addr_of_mut!(st().g_cdvdstm_curclk_iop) as *mut c_void,
                    ) != 0
                        && sceCdNop() == 0
                    {
                        sceCdSC(0, &mut last_error);
                    }
                    st().g_cdvdstm_retrycnt_iop = 1;
                }
                st().g_cdvdstm_lsn_iop = st().g_cdvdstm_lsn_iop.wrapping_add(st().g_cdvdstm_sectorcount);
            }
        }
        0
    }
}
