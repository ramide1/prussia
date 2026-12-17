//! ATAPI engine (`xatapi.c`): command execution, DMA/PIO transfer
//! loops, drive-ready/BC/SC helpers, and the exported `xatapi_7`/
//! `xatapi_8`/`xatapi_15` entry points.

use core::ffi::c_void;

use prussia_iop_kernel::eventflag::{EA_MULTI, EA_SINGLE, WEF_AND, WEF_CLEAR, WEF_OR};
use prussia_iop_kernel::imports::{
    CancelAlarm, ClearEventFlag, CreateEventFlag, DelayThread, DeleteEventFlag,
    ReferEventFlagStatus, SetAlarm, SetEventFlag, USec2SysClock, SysClock, WaitEventFlag,
};
use prussia_iop_rt::imports::{
    cdvdman_167_atapi2dragon, cdvdman_169_dragon2atapi, sceCdSC,
};

use crate::ata::ata_wait_busy1_busy;
use crate::speed::{
    speedIntrEnable, speedLEDCtl, xatapi_10_sceCdSpdAtaDmaEnd, xatapi_9_sceCdSpdAtaDmaStart,
    AtaAlarmrHandle, IopEventInfo,
};
use crate::state::{st, AtaCmdState};
use crate::{do_hex_dump, expbay_get_has_power, memcpy, memset, strncmp};

/// `EA_SINGLE`/`EA_MULTI` are the kernel eventflag attributes.
const _: u32 = EA_SINGLE;
const _: u32 = EA_MULTI;

/// `do_atapi_cmd_inquiry_12h` (`xatapi.c`).
pub(crate) unsafe fn do_atapi_cmd_inquiry_12h(dev_nr: i16) -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut outbuf: [u8; 56] = [0; 56];
    let mut i: i32;
    let mut retres: i32;

    retres = 1;
    i = 0;
    while retres != 0 && i < 16 {
        memset(pkt.as_mut_ptr(), 0, pkt.len());
        pkt[0] = 0x12;
        pkt[4] = outbuf.len() as u8;
        retres = sceCdAtapiExecCmd_local(
            dev_nr,
            outbuf.as_mut_ptr() as *mut c_void,
            1,
            outbuf.len() as i32,
            pkt.as_mut_ptr() as *mut c_void,
            pkt.len() as i32,
            2,
        );
        if retres == 0 {
            retres = sceCdAtapiWaitResult_local();
            if retres != 0 {
                vkprint!(1, "Atapi Drive ATAPI_CMD_READ_EXT_INFO  NG\n");
                DelayThread(10000);
            }
        }
        i += 1;
    }
    if retres != 0 {
        return retres;
    }
    do_hex_dump(outbuf.as_mut_ptr() as *mut c_void, outbuf.len() as i32);
    if strncmp(outbuf.as_ptr().add(32), b"BOOT".as_ptr(), 4) != 0 {
        1
    } else {
        0
    }
}

/// `do_atapi_request_test_unit_ready` (`xatapi.c`).
unsafe fn do_atapi_request_test_unit_ready(
    dev_nr: i16,
    errptr: *mut i32,
    ctrlptr: *mut i32,
) -> i32 {
    let mut pkt: [u8; 12] = [0; 12];

    *errptr = 0;
    *ctrlptr = 0;
    memset(pkt.as_mut_ptr(), 0, pkt.len());
    pkt[0] = 0;
    let mut retres = xatapi_7_sceCdAtapiExecCmd(
        dev_nr,
        core::ptr::null_mut(),
        0,
        0,
        pkt.as_mut_ptr() as *mut c_void,
        pkt.len() as i32,
        1,
    );

    if retres != 0 {
        return retres;
    }
    retres = xatapi_8_sceCdAtapiWaitResult();
    *errptr = crate::speed::xatapi_11_sceAtaGetError() as u8 as i32;
    *ctrlptr = crate::speed::xatapi_12_get_ata_control() as u8 as i32;
    retres
}

/// `atapi_req_sense_get` (`xatapi.c`).
unsafe fn atapi_req_sense_get(dev_nr: i16, retptr: *mut i32) -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut outbuf: [u8; 18] = [0; 18];

    *retptr = 0;
    memset(pkt.as_mut_ptr(), 0, pkt.len());
    pkt[0] = 3;
    pkt[4] = outbuf.len() as u8;
    let mut result = xatapi_7_sceCdAtapiExecCmd(
        dev_nr,
        outbuf.as_mut_ptr() as *mut c_void,
        1,
        outbuf.len() as i32,
        pkt.as_mut_ptr() as *mut c_void,
        pkt.len() as i32,
        2,
    );

    if result != 0 {
        return result;
    }
    result = xatapi_8_sceCdAtapiWaitResult();
    if result != 0 {
        return result;
    }
    *retptr = (((outbuf[2] & 0xF) as i32) << 16)
        | ((outbuf[12] as i32) << 8)
        | (outbuf[13] as i32);
    0
}

/// `atapi_exec_cmd_request_sense_03h_unused` (`xatapi.c`, kept under
/// `UNUSED_FUNC` upstream).
unsafe fn atapi_exec_cmd_request_sense_03h_unused(dev_nr: i16, retptr: *mut i32) -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut outbuf: [u8; 18] = [0; 18];

    *retptr = 0;
    memset(pkt.as_mut_ptr(), 0, pkt.len());
    pkt[0] = 3;
    pkt[4] = outbuf.len() as u8;
    let mut result = sceCdAtapiExecCmd_local(
        dev_nr,
        outbuf.as_mut_ptr() as *mut c_void,
        1,
        outbuf.len() as i32,
        pkt.as_mut_ptr() as *mut c_void,
        pkt.len() as i32,
        2,
    );

    if result != 0 {
        return result;
    }
    result = sceCdAtapiWaitResult_local();
    if result != 0 {
        return result;
    }
    *retptr = (((outbuf[2] & 0xF) as i32) << 16)
        | ((outbuf[12] as i32) << 8)
        | (outbuf[13] as i32);
    0
}

/// `do_start_stop_unit_1bh_unused` (`xatapi.c`, kept under `UNUSED_FUNC`
/// upstream).
unsafe fn do_start_stop_unit_1bh_unused() -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut i: i32;
    let mut retres: i32;

    retres = 1;
    i = 0;
    while i < 16 && retres != 0 && retres != -550 {
        memset(pkt.as_mut_ptr(), 0, pkt.len());
        pkt[0] = 0x1B;
        pkt[4] = 2;
        pkt[5] = 0;
        retres = sceCdAtapiExecCmd_local(
            0,
            core::ptr::null_mut(),
            0,
            0,
            pkt.as_mut_ptr() as *mut c_void,
            pkt.len() as i32,
            1,
        );
        if retres != 0 {
            i += 1;
            continue;
        }
        retres = sceCdAtapiWaitResult_local();
        if retres != 0 {
            vkprint!(1, "Atapi Drive EJECT NG\n");
            DelayThread(10000);
            i += 1;
            continue;
        }
        vkprint!(1, "Atapi Drive EJECT OK\n");
        i += 1;
    }
    if retres == 0 {
        retres = 1;
        i = 0;
        while i < 16 && retres != 0 && retres != -550 {
            memset(pkt.as_mut_ptr(), 0, pkt.len());
            pkt[0] = 0x1B;
            pkt[4] = 3;
            pkt[5] = 0;
            retres = sceCdAtapiExecCmd_local(
                0,
                core::ptr::null_mut(),
                0,
                0,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                1,
            );
            if retres != 0 {
                i += 1;
                continue;
            }
            retres = sceCdAtapiWaitResult_local();
            if retres != 0 {
                vkprint!(1, "Atapi Drive Spindle  Start  NG {}\n", i);
                DelayThread(10000);
                i += 1;
                continue;
            }
            vkprint!(1, "Atapi Drive Spindle  Start  OK\n");
            i += 1;
        }
    }
    vkprint!(1, "  PS2 Eject On Atapi Unit Dummy Eject Ret {}\n", retres);
    retres
}

/// `chgsys_callback_cb` (`xatapi.c`).
pub(crate) unsafe fn chgsys_callback_cb(mediaptr: *mut i32, want_atapi: i32) -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut outbuf1: [u8; 6] = [0; 6];
    let mut i: i32;
    let mut retres: i32;
    let mut tryres1: i32;

    *mediaptr = 4;
    if want_atapi != 0 {
        vkprint!(1, "Ps2 Drive Spindle -> Atapi \n");
        retres = 1;
        i = 0;
        while i < 10 && retres != 0 && retres != -550 {
            memset(pkt.as_mut_ptr(), 0, pkt.len());
            pkt[0] = 0x1B;
            pkt[4] = 3;
            pkt[5] = 0;
            retres = sceCdAtapiExecCmd(
                0,
                core::ptr::null_mut(),
                0,
                0,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                1,
            );
            if retres != 0 {
                i += 1;
                continue;
            }
            retres = sceCdAtapiWaitResult_local();
            if retres != 0 {
                vkprint!(1, "Atapi Drive Spindle Start NG {}\n", i);
                DelayThread(10000);
                i += 1;
                continue;
            }
            vkprint!(1, "Atapi Drive Spindle Start OK\n");
            i += 1;
        }
        return retres;
    }
    vkprint!(1, "Atapi Drive Spindle -> Ps2\n");
    tryres1 = 1;
    i = 0;
    while i < 16 && tryres1 != 0 && tryres1 != -550 {
        memset(pkt.as_mut_ptr(), 0, pkt.len());
        pkt[0] = 0xF6;
        pkt[2] = 0xA0;
        pkt[8] = 6;
        tryres1 = sceCdAtapiExecCmd_local(
            0,
            outbuf1.as_mut_ptr() as *mut c_void,
            1,
            outbuf1.len() as i32,
            pkt.as_mut_ptr() as *mut c_void,
            pkt.len() as i32,
            2,
        );
        if tryres1 != 0 {
            i += 1;
            continue;
        }
        tryres1 = sceCdAtapiWaitResult_local();
        if tryres1 != 0 {
            vkprint!(1, "Atapi Drive ATAPI_CMD_READ_EXT_INFO  NG\n");
            DelayThread(10000);
        }
        i += 1;
    }
    if tryres1 == 0 {
        let maskchk = (((outbuf1[5] as i32) >> 1) ^ 1) & 1;

        if (outbuf1[3] & 0x10) != 0 {
            let mut outbuf: [u8; 8] = [0; 8];

            vkprint!(1, "Atapi Drive Media found.\n");
            memset(pkt.as_mut_ptr(), 0, pkt.len());
            pkt[0] = 0xF6;
            pkt[2] = 0xA2;
            pkt[8] = outbuf.len() as u8;
            if sceCdAtapiExecCmd_local(
                0,
                outbuf.as_mut_ptr() as *mut c_void,
                1,
                outbuf.len() as i32,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                2,
            ) == 0
                && sceCdAtapiWaitResult_local() == 0
            {
                vkprint!(1, "Atapi Drive Media DVD:{}.\n", outbuf[5] & 0x20);
                *mediaptr = if (outbuf[5] & 0x20) != 0 { 3 } else { 2 };
            }
        } else {
            vkprint!(1, "Atapi Drive No Media or Now checking.\n");
            vkprint!(1, "Atapi Drive No Media or No SpinUp.\n");
            *mediaptr = 4;
        }
        if maskchk != 0 {
            vkprint!(1, "Atapi Drive Spin Up.\n");
            retres = 1;
            i = 0;
            while i < 16 && retres != 0 && retres != -550 {
                memset(pkt.as_mut_ptr(), 0, pkt.len());
                pkt[0] = 0x1B;
                pkt[5] = 0;
                retres = sceCdAtapiExecCmd(
                    0,
                    core::ptr::null_mut(),
                    0,
                    0,
                    pkt.as_mut_ptr() as *mut c_void,
                    pkt.len() as i32,
                    1,
                );
                if retres != 0 {
                    i += 1;
                    continue;
                }
                retres = sceCdAtapiWaitResult_local();
                if retres != 0 {
                    vkprint!(1, "Atapi Drive Spindle  Stop  NG\n");
                    DelayThread(10000);
                    i += 1;
                    continue;
                }
                vkprint!(1, "Atapi Drive Spindle  Stop  OK\n");
                i += 1;
            }
            return retres;
        }
        vkprint!(1, "Atapi Drive Not Spin Up.\n");
        retres = 1;
        i = 0;
        while i < 16 && retres != 0 && retres != -550 {
            memset(pkt.as_mut_ptr(), 0, pkt.len());
            pkt[0] = 0x1B;
            pkt[4] = 2;
            pkt[5] = 0;
            retres = sceCdAtapiExecCmd(
                0,
                core::ptr::null_mut(),
                0,
                0,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                1,
            );
            if retres != 0 {
                i += 1;
                continue;
            }
            retres = sceCdAtapiWaitResult_local();
            if retres != 0 {
                vkprint!(1, "Atapi Drive EJECT NG\n");
                DelayThread(10000);
                i += 1;
                continue;
            }
            vkprint!(1, "Atapi Drive EJECT OK\n");
            *mediaptr = 256;
            i += 1;
        }
        return retres;
    }
    tryres1
}

/// `sceCdAtapi_SC` (`xatapi.c`).
pub(crate) unsafe fn sceCdAtapi_SC() -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut i: i32;
    let mut retres: i32;

    memset(pkt.as_mut_ptr(), 0, pkt.len());
    retres = 1;
    pkt[0] = 0xF9;
    pkt[2] = 0xB1;
    pkt[8] = 0;
    i = 0;
    while i < 10 && retres != 0 {
        retres = sceCdAtapiExecCmd_local(
            0,
            core::ptr::null_mut(),
            0,
            0,
            pkt.as_mut_ptr() as *mut c_void,
            pkt.len() as i32,
            1,
        );
        if retres != 0 {
            DelayThread(10000);
        } else {
            retres = sceCdAtapiWaitResult_local();
            if retres != 0 {
                DelayThread(10000);
            }
        }
        i += 1;
    }
    if retres != 0 {
        vkprint!(1, "sceCdAtapi SC fail\n");
        return retres;
    }
    *st().g_cd_sc_ffffffd9_ptr = 0;
    vkprint!(1, "sceCdAtapi SC OK\n");
    0
}

/// `xatapi_15_exec_f6_f9_scsi` (`xatapi.c`).
#[no_mangle]
pub unsafe extern "C" fn xatapi_15_exec_f6_f9_scsi() -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut outbuf: [u8; 6] = [0; 6];
    let mut i: i32;
    let mut retres1: i32;
    let mut retres2: i32;

    memset(pkt.as_mut_ptr(), 0, pkt.len());
    retres1 = 1;
    pkt[0] = 0xF6;
    pkt[2] = 0xB1;
    pkt[8] = 6;
    i = 0;
    while i < 4 && retres1 != 0 {
        retres1 = sceCdAtapiExecCmd_local(
            0,
            outbuf.as_mut_ptr() as *mut c_void,
            1,
            outbuf.len() as i32,
            pkt.as_mut_ptr() as *mut c_void,
            pkt.len() as i32,
            2,
        );
        if retres1 != 0 {
            DelayThread(10000);
        } else {
            retres1 = sceCdAtapiWaitResult_local();
            if retres1 != 0 {
                DelayThread(10000);
            }
        }
        i += 1;
    }
    if retres1 != 0 && (outbuf[4] & 0x80) == 0 {
        return retres1;
    }
    memset(pkt.as_mut_ptr(), 0, pkt.len());
    retres2 = 1;
    pkt[0] = 0xF9;
    pkt[2] = 0xB2;
    pkt[8] = 0;
    i = 0;
    while i < 10 && retres2 != 0 {
        retres2 = sceCdAtapiExecCmd_local(
            0,
            core::ptr::null_mut(),
            0,
            0,
            pkt.as_mut_ptr() as *mut c_void,
            pkt.len() as i32,
            1,
        );
        if retres2 == 0 {
            retres2 = sceCdAtapiWaitResult_local();
            if retres2 == 0 {
                i += 1;
                continue;
            }
        }
        DelayThread(10000);
        i += 1;
    }
    retres2
}

/// `sceCdAtapi_BC` (`xatapi.c`).
pub(crate) unsafe fn sceCdAtapi_BC() -> i32 {
    let mut pkt: [u8; 12] = [0; 12];
    let mut outbuf1: [u8; 6] = [0; 6];
    let mut efinfo: IopEventInfo = core::mem::zeroed();
    let mut waresontmp: u32 = 0;
    let mut efbits: u32 = 0;
    let mut i: i32;
    let mut retres1: i32;
    let mut retres4: i32;

    {
        memset(pkt.as_mut_ptr(), 0, pkt.len());
        retres1 = 1;
        pkt[0] = 0xF6;
        pkt[2] = 0xB1;
        pkt[8] = outbuf1.len() as u8;
        i = 0;
        while i < 10 && retres1 != 0 {
            retres1 = sceCdAtapiExecCmd_local(
                0,
                outbuf1.as_mut_ptr() as *mut c_void,
                1,
                outbuf1.len() as i32,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                2,
            );
            if retres1 != 0 {
                DelayThread(10000);
            } else {
                retres1 = sceCdAtapiWaitResult_local();
                if retres1 != 0 {
                    DelayThread(10000);
                }
            }
            i += 1;
        }
    }
    if retres1 == 0 || (outbuf1[4] & 0x80) != 0 {
        let mut retres2: i32;

        memset(pkt.as_mut_ptr(), 0, pkt.len());
        retres2 = 1;
        pkt[0] = 0xF9;
        pkt[2] = 0xB2;
        pkt[8] = 0;
        i = 0;
        while i < 10 && retres2 != 0 {
            retres2 = sceCdAtapiExecCmd_local(
                0,
                core::ptr::null_mut(),
                0,
                0,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                1,
            );
            if retres2 == 0 {
                retres2 = sceCdAtapiWaitResult_local();
                if retres2 == 0 {
                    i += 1;
                    continue;
                }
            }
            DelayThread(10000);
            i += 1;
        }
    }
    {
        let mut outbuf: [u8; 6] = [0; 6];
        let mut retres3: i32;

        memset(pkt.as_mut_ptr(), 0, pkt.len());
        retres3 = 1;
        pkt[0] = 0xF6;
        pkt[2] = 0xB1;
        pkt[8] = outbuf.len() as u8;
        i = 0;
        while i < 10 && retres3 != 0 {
            retres3 = sceCdAtapiExecCmd_local(
                0,
                outbuf.as_mut_ptr() as *mut c_void,
                1,
                outbuf.len() as i32,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                2,
            );
            if retres3 != 0 {
                DelayThread(10000);
            } else {
                retres3 = sceCdAtapiWaitResult_local();
                if retres3 != 0 {
                    DelayThread(10000);
                }
            }
            i += 1;
        }
        if retres3 == 0 && (outbuf[4] & 0x81) != 0 {
            *st().g_cd_sc_ffffffd9_ptr = 1;
            return 1;
        }
    }
    {
        let mut outbuf: [u8; 16] = [0; 16];

        memset(pkt.as_mut_ptr(), 0, pkt.len());
        retres4 = 1;
        pkt[0] = 0xF6;
        pkt[2] = 0xB0;
        pkt[8] = outbuf.len() as u8;
        i = 0;
        while i < 10 && retres4 != 0 {
            retres4 = sceCdAtapiExecCmd_local(
                0,
                outbuf.as_mut_ptr() as *mut c_void,
                1,
                outbuf.len() as i32,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                2,
            );
            if retres4 != 0 {
                DelayThread(10000);
            } else {
                retres4 = sceCdAtapiWaitResult_local();
                if retres4 != 0 {
                    DelayThread(10000);
                }
            }
            i += 1;
        }
        if retres4 != 0 {
            vkprint!(1, "sceCdAtapi BC 0 fail\n");
        } else {
            let mut flg: i32;

            if st().g_should_wait_for_dma_flag != 0
                && ReferEventFlagStatus(st().g_adma_evfid, &mut efinfo as *mut IopEventInfo as *mut c_void) == 0
                && efinfo.currBits == 0
            {
                SetEventFlag(st().g_adma_evfid, 1);
            }
            SetEventFlag(st().g_acmd_evfid, 1);
            retres4 = 0;
            i = 0;
            while i < 100 && retres4 == 0 {
                retres4 = cdvdman_167_atapi2dragon(outbuf.as_mut_ptr(), &mut waresontmp);
                if retres4 != 0 || waresontmp != 0 {
                    DelayThread(10000);
                }
                i += 1;
            }
            flg = 0;
            if retres4 == 0 {
                vkprint!(0, "sceCdAtapi BC 1 fail\n");
            } else {
                DelayThread(10000);
                retres4 = 0;
                i = 0;
                while i < 100 && retres4 == 0 {
                    retres4 = cdvdman_169_dragon2atapi(outbuf.as_mut_ptr(), &mut waresontmp);
                    if retres4 != 0 || waresontmp != 0 {
                        DelayThread(10000);
                    }
                    i += 1;
                }
                if retres4 == 0 {
                    vkprint!(0, "sceCdAtapi BC 2 fail\n");
                } else {
                    if st().g_should_wait_for_dma_flag != 0 {
                        WaitEventFlag(st().g_adma_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                    }
                    retres4 = 1;
                    WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                    memset(pkt.as_mut_ptr(), 0, pkt.len());
                    pkt[0] = 0xF9;
                    pkt[2] = 0xB0;
                    pkt[8] = outbuf.len() as u8;
                    i = 0;
                    while i < 10 && retres4 != 0 {
                        retres4 = sceCdAtapiExecCmd_local(
                            0,
                            outbuf.as_mut_ptr() as *mut c_void,
                            1,
                            outbuf.len() as i32,
                            pkt.as_mut_ptr() as *mut c_void,
                            pkt.len() as i32,
                            3,
                        );
                        if retres4 != 0 {
                            DelayThread(10000);
                        } else {
                            retres4 = sceCdAtapiWaitResult_local();
                            if retres4 != 0 {
                                DelayThread(10000);
                            }
                        }
                        i += 1;
                    }
                    if retres4 != 0 {
                        vkprint!(1, "sceCdAtapi BC 3 fail\n");
                    } else {
                        vkprint!(1, "sceCdAtapi BC OK\n");
                    }
                    flg = 1;
                }
            }
            if flg == 0 {
                if st().g_should_wait_for_dma_flag != 0 {
                    WaitEventFlag(st().g_adma_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
                }
                WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
            }
        }
    }
    {
        let mut outbuf: [u8; 6] = [0; 6];
        let mut retres5: i32;

        memset(pkt.as_mut_ptr(), 0, pkt.len());
        retres5 = 1;
        pkt[0] = 0xF6;
        pkt[2] = 0xB1;
        pkt[8] = outbuf.len() as u8;
        i = 0;
        while i < 10 && retres5 != 0 {
            retres5 = sceCdAtapiExecCmd_local(
                0,
                outbuf.as_mut_ptr() as *mut c_void,
                1,
                outbuf.len() as i32,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                2,
            );
            if retres5 != 0 {
                DelayThread(10000);
            } else {
                retres5 = sceCdAtapiWaitResult_local();
                if retres5 != 0 {
                    DelayThread(10000);
                }
            }
            i += 1;
        }
        if retres5 != 0 {
            return retres4;
        }
        *st().g_cd_sc_ffffffd9_ptr = if (outbuf[4] & 0x81) != 0 { 1 } else { 0 };
    }
    retres4
}

/// `atapi_spin_status_get` (`xatapi.c`).
unsafe fn atapi_spin_status_get(_unused_arg1: i32, buf: *mut c_void) -> i32 {
    let mut pkt: [u8; 12] = [0; 12];

    memset(pkt.as_mut_ptr(), 0, pkt.len());
    pkt[0] = 0xF6;
    pkt[2] = 0xA0;
    pkt[8] = 6;
    let result = xatapi_7_sceCdAtapiExecCmd(
        0,
        buf,
        1,
        6,
        pkt.as_mut_ptr() as *mut c_void,
        pkt.len() as i32,
        2,
    );

    if result == 0 {
        xatapi_8_sceCdAtapiWaitResult()
    } else {
        result
    }
}

/// `atapi_check_if_drive_ready` (`xatapi.c`).
pub(crate) unsafe fn atapi_check_if_drive_ready(check_nowait: i32) -> i32 {
    let mut drive_err: i32 = 0;
    let mut unitreadyctrl: i32 = 0;
    let mut senseret: i32 = 0;

    vkprint!(1, "Atapi Drive Ready Call {}\n", check_nowait);
    let mut ata_control = crate::speed::xatapi_12_get_ata_control() as u8;

    vkprint!(1, "Atapi Drive Ready {:04x}\n", ata_control);
    if check_nowait == 0 {
        let mut req_test_unit_ready_tmp1: i32 = -1;

        while req_test_unit_ready_tmp1 < 0 {
            let mut spinstatus_tmp: [u8; 6] = [0; 6];

            while (ata_control & 0xC0) != 64 {
                vkprint!(1, "Drive Not Ready {:04x}\n", ata_control);
                DelayThread(2000);
                ata_control = crate::speed::xatapi_12_get_ata_control() as u8;
            }
            req_test_unit_ready_tmp1 =
                do_atapi_request_test_unit_ready(0, &mut drive_err, &mut unitreadyctrl);
            if req_test_unit_ready_tmp1 < 0 {
                DelayThread(100000);
            }
            if atapi_req_sense_get(0, &mut senseret) == 0 {
                vkprint!(1, "ReqSense {:08x}\n", senseret);
                if (senseret & 0xFFFFFF00u32 as i32) == 0x23A00 {
                    break;
                }
            }
            if atapi_spin_status_get(0, spinstatus_tmp.as_mut_ptr() as *mut c_void) == 0 {
                vkprint!(
                    1,
                    "Spin Status 3:{:02x} 5:{:02x}\n",
                    spinstatus_tmp[3],
                    spinstatus_tmp[5]
                );
                if (spinstatus_tmp[3] & 2) != 0 || (spinstatus_tmp[3] & 0x80) != 0 {
                    break;
                }
            }
            vkprint!(1, "Atapi Drive err {:08x}\n", drive_err);
        }
        return 2;
    }
    if (ata_control & 0xC0) == 64
        && do_atapi_request_test_unit_ready(0, &mut drive_err, &mut unitreadyctrl) >= 0
        && drive_err == 0
    {
        2
    } else {
        6
    }
}

/// `atapi_sceFsDevctlBlkIO` (`xatapi.c`).
pub(crate) unsafe fn atapi_sceFsDevctlBlkIO(
    dev_nr: i16,
    buf: *mut c_void,
    lsn: u32,
    nsec: u32,
    secsize: u32,
    rwtype: u32,
) -> i32 {
    let mut lsn_tmp = lsn;
    let mut retres1: i32 = 0;
    let mut seccnt: i32;
    let mut pkt: [u8; 12] = [0; 12];
    let mut buf = buf;

    vkprint!(
        1,
        "dma {} {:08x}, nsec {}\n",
        if rwtype == 0 { 'r' } else { 'w' },
        lsn,
        nsec
    );
    let mut nsec_tmp = nsec;
    while retres1 == 0 && nsec_tmp != 0 {
        seccnt = if nsec_tmp >= 0x21 { 32 } else { nsec_tmp as i32 };
        // Upstream loop `for (i = 3; i < 3; i += 1)` never executes.
        let mut i = 3;
        while i < 3 {
            xatapi_9_sceCdSpdAtaDmaStart(if rwtype == 0 { 0 } else { 1 });
            memset(pkt.as_mut_ptr(), 0, pkt.len());
            pkt[0] = if rwtype == 0 { 0x28 } else { 0x2A };
            pkt[2] = ((lsn_tmp >> 24) & 0xFF) as u8;
            pkt[3] = ((lsn_tmp >> 16) & 0xFF) as u8;
            pkt[4] = ((lsn_tmp >> 8) & 0xFF) as u8;
            pkt[5] = (lsn_tmp & 0xFF) as u8;
            pkt[8] = seccnt as u8;
            retres1 = xatapi_7_sceCdAtapiExecCmd(
                dev_nr,
                buf,
                seccnt,
                secsize as i32,
                pkt.as_mut_ptr() as *mut c_void,
                pkt.len() as i32,
                4,
            );
            if retres1 != 0 {
                xatapi_10_sceCdSpdAtaDmaEnd();
                break;
            }
            retres1 = xatapi_8_sceCdAtapiWaitResult();
            xatapi_10_sceCdSpdAtaDmaEnd();
            if retres1 != -510 {
                break;
            }
            i += 1;
        }
        lsn_tmp = lsn_tmp.wrapping_add(seccnt as u32);
        buf = (buf as *mut u8).add(seccnt as usize * secsize as usize) as *mut c_void;
        nsec_tmp = nsec_tmp.wrapping_sub(seccnt as u32);
    }
    retres1
}

/// `sceCdAtapiExecCmd_local` (`xatapi.c`).
#[allow(clippy::too_many_arguments)]
pub(crate) unsafe fn sceCdAtapiExecCmd_local(
    n: i16,
    buf: *mut c_void,
    nsec: i32,
    secsize: i32,
    pkt: *mut c_void,
    pkt_len: i32,
    proto: i32,
) -> i32 {
    let mut feature_tmp: u16;
    let mut using_timeout: i32;
    let mut sysclk = SysClock::default();

    feature_tmp = 0;
    vkprint!(
        1,
        "sceCdAtapiExecCmd Start. pkt_len {} proto {}\n",
        pkt_len,
        proto
    );
    do_hex_dump(pkt, 12);
    st().g_is_wait_busy = 0;
    if proto == 0 {
        return -506;
    }
    st().atad_cmd_state.type_atapi = proto;
    st().atad_cmd_state.buf_atapi = buf as *mut u8;
    st().atad_cmd_state.blkcount_atapi = nsec as u32;
    st().atad_cmd_state.blksize_atapi = secsize as u32;
    match proto {
        1 | 8 => {
            using_timeout = 1;
        }
        4 => {
            match *(pkt as *mut u8) {
                0x03 | 0x12 | 0x23 | 0x25 | 0x28 | 0x3C | 0x46 | 0x4A | 0x5A | 0xA4 | 0xA8
                | 0xB9 | 0xDA => {
                    st().atad_cmd_state.dir_atapi = 0;
                }
                _ => {
                    st().atad_cmd_state.dir_atapi = 1;
                }
            }
            using_timeout = 1;
            feature_tmp = 1;
        }
        5 | 6 => {
            using_timeout = 1;
            feature_tmp = 1;
            st().atad_cmd_state.dir_atapi = if st().atad_cmd_state.type_atapi != 5 { 1 } else { 0 };
        }
        _ => {
            using_timeout = 0;
        }
    }
    if st().g_reset_scrambling_pack == 0
        && st().atad_cmd_state.type_atapi == 4
        && st().atad_cmd_state.dir_atapi == 1
        && crate::Mpeg2CheckScramble(
            st().atad_cmd_state.buf_atapi,
            st().atad_cmd_state
                .blkcount_atapi
                .wrapping_mul(st().atad_cmd_state.blksize_atapi),
        ) != 0
    {
        vkprint!(0, "illegal stream\n");
        return -560;
    }
    if using_timeout != 0 {
        USec2SysClock(0x93D1CC0, &mut sysclk);
        let result = SetAlarm(&sysclk, AtaAlarmrHandle, core::ptr::null_mut());

        if result < 0 {
            return result;
        }
    }
    if st().atad_cmd_state.type_atapi == 1 {
        speedIntrEnable(1);
    }
    swr!(r_spd_ata_control, ((using_timeout == 0) as u16) << 1);
    let result = crate::ata::sceAtaExecCmd(
        core::ptr::null_mut(),
        0,
        feature_tmp,
        0,
        0,
        (((st().atad_cmd_state.blkcount_atapi & 0xFF)
            .wrapping_mul(st().atad_cmd_state.blksize_atapi & 0xFF)) as u8) as u16,
        (((st().atad_cmd_state.blkcount_atapi & 0xFFFF)
            .wrapping_mul(st().atad_cmd_state.blksize_atapi & 0xFFFF) as u16)
            >> 8) as u8 as u16,
        ((n as i32) << 4) as u16,
        0xA0,
        9,
    );
    let mut retres1 = result;

    if retres1 != 0 {
        if using_timeout != 0 {
            CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
        }
        return retres1;
    }
    let mut ata_status_1: u8 = 0;
    while ((ata_status_1 as i32) & 0x88) != 8 {
        DelayThread(10000);
        ata_status_1 = srd!(r_spd_ata_status) as u8;
        let ata_status_2 = srd!(r_spd_ata_status);
        vkprint!(
            1,
            "Status 0x{:02x} BSY {:x} DRQ {:x}\n",
            ata_status_2,
            (ata_status_1 as i32) & 0x80,
            (ata_status_1 as i32) & 8
        );
        if st().g_is_wait_busy != 0 {
            if using_timeout != 0 {
                CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
            }
            vkprint!(1, "sceCdAtapiExecCmd Tray Eject while\n");
            return -550;
        }
        if expbay_get_has_power() as u16 == 0 {
            if using_timeout != 0 {
                CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
            }
            return -551;
        }
    }
    if (ata_status_1 & 1) != 0 {
        vkprint!(
            1,
            "iocmd err 0x{:02x}, 0x{:02x}\n",
            ata_status_1,
            crate::speed::sceAtaGetError()
        );
        if using_timeout != 0 {
            CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
        }
        return -503;
    }
    if (ata_status_1 & 8) == 0 {
        vkprint!(1, "sceCdAtapiExecCmd_local ATA_NO_DREQ\n");
    }
    let mut i: u32 = 0;
    while i < ((pkt_len as u32) >> 1) {
        vkprint!(
            1,
            "sceCdAtapiExecCmd_local Packet {:04x}\n",
            *(pkt as *mut u16).add(i as usize)
        );
        swr!(r_spd_ata_data, *(pkt as *mut u16).add(i as usize));
        i += 1;
    }
    vkprint!(
        1,
        "sceCdAtapiExecCmd End. cmd {:02x}\n",
        *(pkt as *mut u8)
    );
    if st().g_is_wait_busy != 0 {
        if using_timeout != 0 {
            CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
        }
        vkprint!(1, "sceCdAtapiExecCmd Tray Eject last\n");
        return -550;
    }
    vkprint!(1, "sceCdAtapiExecCmd OK\n");
    retres1 = 0;
    retres1
}

/// `sceCdAtapiExecCmd` (`xatapi.c`).
#[allow(clippy::too_many_arguments)]
unsafe fn sceCdAtapiExecCmd(
    n: i16,
    buf: *mut c_void,
    nsec: i32,
    secsize: i32,
    pkt: *mut c_void,
    pkt_len: i32,
    proto: i32,
) -> i32 {
    if pkt_len != 0 {
        let pkt_scsi_cmd_2 = *(pkt as *mut u8) as i32;

        vkprint!(1, "sceCdAtapiExecCmd {:08x}\n", pkt_scsi_cmd_2);
        if (!(pkt_scsi_cmd_2 == 0x1B
            || pkt_scsi_cmd_2 == 0x12
            || pkt_scsi_cmd_2 == 0
            || pkt_scsi_cmd_2 == 3
            || *st().g_cd_sc_ffffffd9_ptr != 0))
            && st().g_is_in_read_info == 0
            && sceCdAtapi_BC() == 0
        {
            crate::ata::ata_device_set_transfer_mode_outer(0);
        }
    }
    sceCdAtapiExecCmd_local(n, buf, nsec, secsize, pkt, pkt_len, proto)
}

/// `xatapi_7_sceCdAtapiExecCmd` (`xatapi.c`).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn xatapi_7_sceCdAtapiExecCmd(
    n: i16,
    buf: *mut c_void,
    nsec: i32,
    secsize: i32,
    pkt: *mut c_void,
    pkt_len: i32,
    proto: i32,
) -> i32 {
    let mut efbits: u32 = 0;

    WaitEventFlag(st().g_acmd_evfid, 1, WEF_AND | WEF_CLEAR, &mut efbits);
    let retres = sceCdAtapiExecCmd(n, buf, nsec, secsize, pkt, pkt_len, proto);

    if retres != 0 {
        SetEventFlag(st().g_acmd_evfid, 1);
    }
    retres
}

/// `IoRun_atapi` (`xatapi.c`).
unsafe fn IoRun_atapi(cmd_state: *mut AtaCmdState) -> i32 {
    let mut result: i32;
    let mut lhcyl: u32;
    let mut i: u32;

    vkprint!(
        1,
        "Pio trans {}\n",
        (*cmd_state)
            .blkcount_atapi
            .wrapping_mul((*cmd_state).blksize_atapi)
    );
    result = ata_wait_busy1_busy();
    if result < 0 {
        return result;
    }
    result = 0;
    let mut blktotal = (*cmd_state)
        .blkcount_atapi
        .wrapping_mul((*cmd_state).blksize_atapi);
    while result >= 0 && blktotal != 0 {
        let r_spd_ata_status = srd!(r_spd_ata_status) as u8;

        if (r_spd_ata_status & 1) != 0 {
            vkprint!(
                1,
                "DEV5 ATA: error: ATAPI PIO iocmd err 0x{:02x}, 0x{:02x}\n",
                r_spd_ata_status,
                crate::speed::sceAtaGetError()
            );
            return -503;
        }
        if (r_spd_ata_status & 8) == 0 {
            return -504;
        }
        lhcyl = ((srd!(r_spd_ata_lcyl) & 0xFF) as u32) | (((srd!(r_spd_ata_hcyl) & 0xFF) as u32) << 8);
        vkprint!(1, "ByteCount Trans byte {:04x}\n", lhcyl);
        match (*cmd_state).type_atapi {
            2 => {
                vkprint!(1, "IoRun_atapi input trans {}\n", (*cmd_state).blksize_atapi);
                i = 0;
                while i < (lhcyl >> 1) {
                    *((*cmd_state).buf_atapi as *mut u16).add(i as usize) = srd!(r_spd_ata_data);
                    i += 1;
                }
                if (lhcyl & 1) != 0 {
                    *(*cmd_state).buf_atapi.add((2 * i) as usize) =
                        srd!(r_spd_ata_data) as u8;
                }
                (*cmd_state).buf_atapi = (*cmd_state).buf_atapi.add(lhcyl as usize);
            }
            3 => {
                vkprint!(1, "IoRun_atapi output trans {}\n", (*cmd_state).blksize_atapi);
                i = 0;
                while i < (lhcyl >> 1) {
                    swr!(r_spd_ata_data, *((*cmd_state).buf_atapi as *const u16).add(i as usize));
                    i += 1;
                }
                if (lhcyl & 1) != 0 {
                    swr!(
                        r_spd_ata_data,
                        *(*cmd_state).buf_atapi.add((2 * i) as usize) as u16
                    );
                }
                (*cmd_state).buf_atapi = (*cmd_state).buf_atapi.add(lhcyl as usize);
            }
            _ => {}
        }
        vkprint!(1, "IoRun_atapi trans End\n");
        result = ata_wait_busy1_busy();
        blktotal = blktotal.wrapping_sub(lhcyl);
    }
    result
}

/// `atapi_transfer_wrapper` (`xatapi.c`).
pub(crate) unsafe fn atapi_transfer_wrapper(buf: *mut u8, blkcount: u32, dir: i32) -> i32 {
    let mut dbuf_stat_mask: u32;
    let mut result: i32;
    let mut efbits: u32 = 0;
    let mut flg: i32;
    let mut cur = buf;

    let mut blkcount_tmp = blkcount;
    while blkcount_tmp != 0 {
        dbuf_stat_mask = 0;
        let mut i = 0;
        while i < 20 && dbuf_stat_mask == 0 {
            dbuf_stat_mask = (srd!(r_spd_dbuf_stat) & 0x1F) as u32;
            i += 1;
        }
        vkprint!(1, "*SPD_RINTR_STAT {:02x}\n", srd!(r_spd_intr_stat));
        vkprint!(1, "*R_DBUF_STAT {:02x}\n", srd!(r_spd_dbuf_stat));
        flg = 1;
        if dbuf_stat_mask == 0 {
            speedIntrEnable(3);
            vkprint!(1, "Wait Event\n");
            WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
            vkprint!(1, "Event come\n");
            if (efbits & 1) != 0 {
                vkprint!(1, "DEV5 ATA: error: DmaRun, ata timedout\n");
                return -502;
            }
            if (efbits & 4) != 0 {
                vkprint!(1, "DEV5 ATA: error: DmaRun, Media Eject\n");
                return -550;
            }
            if (srd!(r_spd_intr_stat) & 2) == 0 {
                if (srd!(r_spd_ata_control) & 1) != 0 {
                    let spd_ata_status_tmp = srd!(r_spd_ata_status) as u8;
                    let error = crate::speed::sceAtaGetError() as u8;

                    vkprint!(
                        1,
                        "DEV5 ATA: error: cmd err 0x{:02x}, 0x{:02x}, while DmaRun\n",
                        spd_ata_status_tmp,
                        error
                    );
                    return if (error & 0x80) == 0 { -503 } else { -510 };
                }
                vkprint!(1, "DEV5 ATA: warning: ata intr without error.\n");
                flg = 0;
            } else {
                dbuf_stat_mask = (srd!(r_spd_dbuf_stat) & 0x1F) as u32;
            }
        }
        if flg != 0 {
            if blkcount_tmp < dbuf_stat_mask {
                dbuf_stat_mask = blkcount_tmp;
            }
            result = crate::speed::SpdDmaTransfer(
                0,
                cur as *mut c_void,
                (dbuf_stat_mask << 18) | 0x20,
                dir,
            );
            cur = cur.add((dbuf_stat_mask << 9) as usize);
            if result < 0 {
                return result;
            }
            blkcount_tmp -= dbuf_stat_mask;
        }
    }
    0
}

/// `DmaRun_atapi` (`xatapi.c`).
unsafe fn DmaRun_atapi(buf: *mut u8, blkcount: i32, blksize: i32, dir: i32) -> i32 {
    let mut dbuf_stat_mask: u32;
    let mut result: i32;
    let mut efbits: u32 = 0;
    let mut cur = buf;

    vkprint!(1, "DmaRun_atapi start\n");
    let blkremainder = (blkcount.wrapping_mul(blksize) as u32) & 0x1FF;
    let mut blksectors = ((blkcount.wrapping_mul(blksize) as u32) >> 9) as u32;
    while blksectors != 0 {
        dbuf_stat_mask = 0;
        let mut i = 0;
        while i < 20 && dbuf_stat_mask == 0 {
            dbuf_stat_mask = (srd!(r_spd_dbuf_stat) & 0x1F) as u32;
            i += 1;
        }
        if dbuf_stat_mask == 0 {
            speedIntrEnable(3);
            WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
            if (efbits & 1) != 0 {
                vkprint!(1, "DEV5 ATA: error: DmaRun, ata timedout\n");
                return -502;
            }
            if (efbits & 4) != 0 {
                vkprint!(1, "DEV5 ATA: error: DmaRun, Media Eject\n");
                return -550;
            }
            if (srd!(r_spd_intr_stat) & 2) != 0 {
                dbuf_stat_mask = (srd!(r_spd_dbuf_stat) & 0x1F) as u32;
            } else {
                if (srd!(r_spd_ata_control) & 1) != 0 {
                    let spd_ata_status_tmp = srd!(r_spd_ata_status) as u8;
                    let error = crate::speed::sceAtaGetError() as u8;

                    vkprint!(
                        1,
                        "DEV5 ATA: error: cmd err 0x{:02x}, 0x{:02x}, while DmaRun\n",
                        spd_ata_status_tmp,
                        error
                    );
                    return if (error & 0x80) == 0 { -503 } else { -510 };
                }
                vkprint!(1, "DEV5 ATA: warning: ata intr without error.\n");
                continue;
            }
        }
        if blksectors < dbuf_stat_mask {
            dbuf_stat_mask = blksectors;
        }
        let dbuf_stat_sectors = dbuf_stat_mask << 9;

        vkprint!(
            1,
            "DmaRun_atapi  cnt {} nblk {} secsize {} bcr {:08x}\n",
            dbuf_stat_mask,
            blksectors,
            blksize,
            (dbuf_stat_sectors << 9) | 0x20
        );
        result = crate::speed::SpdDmaTransfer(
            0,
            cur as *mut c_void,
            (dbuf_stat_sectors << 9) | 0x20,
            dir,
        );
        cur = cur.add(dbuf_stat_sectors as usize);
        if result < 0 {
            return result;
        }
        blksectors -= dbuf_stat_mask;
    }
    if blkremainder != 0 {
        while (srd!(r_spd_intr_stat) & 1) == 0 {}
        let v = srd!(m_spd_unk36).wrapping_add(512);

        swr!(m_spd_unk36, v);
        vkprint!(
            1,
            "SpdDmaTransfer buf:{:08x} bcr:{} dir:{}\n",
            cur as u32,
            0x40020,
            dir
        );
        if dir != 0 {
            memcpy(
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut u8,
                cur,
                blkremainder as usize,
            );
            result = crate::speed::SpdDmaTransfer(
                0,
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
                0x40020,
                dir,
            );
            if result < 0 {
                return result;
            }
        } else {
            result = crate::speed::SpdDmaTransfer(
                0,
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
                0x40020,
                0,
            );
            if result < 0 {
                return result;
            }
            memcpy(
                cur,
                st().g_atapi_xfer_buf.as_mut_ptr() as *const u8,
                blkremainder as usize,
            );
        }
    }
    vkprint!(1, "DmaRun_atapi End.\n");
    0
}

/// `DmaRun_atapi_extrans1` (`xatapi.c`).
unsafe fn DmaRun_atapi_extrans1(buf: *mut u8, blkcount: i32, blksize: i32, dir: i32) -> i32 {
    let mut dbuf_stat_mask: u32;
    let mut result: i32;
    let mut efbits: u32 = 0;
    let mut cur = buf;

    vkprint!(1, "DmaRun_atapi_extrans start\n");
    crate::speed::FpgaLayer2Off();
    crate::speed::FpgaClearBuffer();
    crate::speed::FpgaXfdir(dir);
    let blkremainder = blkcount.wrapping_mul(blksize) & 0x1FF;
    let mut blksectors = ((blkcount.wrapping_mul(blksize) as u32) >> 9) as u32;
    while blksectors != 0 {
        dbuf_stat_mask = 0;
        let mut i = 0;
        while i < 20 && dbuf_stat_mask == 0 {
            dbuf_stat_mask = (srd!(r_spd_dbuf_stat) & 0x1F) as u32;
            i += 1;
        }
        if dbuf_stat_mask == 0 {
            speedIntrEnable(3);
            WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
            if (efbits & 1) != 0 {
                vkprint!(
                    1,
                    "DEV5 ATA: error: DmaRun_atapi_extrans, ata timedout\n"
                );
                return -502;
            }
            if (efbits & 4) != 0 {
                vkprint!(
                    1,
                    "DEV5 ATA: error: DmaRun_atapi_extrans, Media Eject\n"
                );
                return -550;
            }
            if (srd!(r_spd_intr_stat) & 2) != 0 {
                dbuf_stat_mask = (srd!(r_spd_dbuf_stat) & 0x1F) as u32;
            } else {
                if (srd!(r_spd_ata_control) & 1) != 0 {
                    let spd_ata_status_tmp = srd!(r_spd_ata_status) as u8;
                    let error = crate::speed::sceAtaGetError() as u8;

                    vkprint!(
                        1,
                        "DEV5 ATA: error: cmd err 0x{:02x}, 0x{:02x}, while DmaRun\n",
                        spd_ata_status_tmp,
                        error
                    );
                    return if (error & 0x80) == 0 { -503 } else { -510 };
                }
                vkprint!(1, "DEV5 ATA: warning: ata intr without error.\n");
                continue;
            }
        }
        if blksectors < dbuf_stat_mask {
            dbuf_stat_mask = blksectors;
        }
        let dbuf_stat_sectors = dbuf_stat_mask << 9;

        vkprint!(
            1,
            "DmaRun_atapi_extrans  cnt {} nblk {} secsize {} bcr {:08x}\n",
            dbuf_stat_mask,
            blksectors,
            blksize,
            (dbuf_stat_sectors << 9) | 0x20
        );
        result = crate::speed::SpdDmaTransfer_extrans_1(
            0,
            cur as *mut c_void,
            (dbuf_stat_sectors << 9) | 0x20,
            dir,
        );
        cur = cur.add(dbuf_stat_sectors as usize);
        if result < 0 {
            return result;
        }
        blksectors -= dbuf_stat_mask;
    }
    if blkremainder != 0 {
        while (srd!(r_spd_intr_stat) & 1) == 0 {}
        let v = srd!(m_spd_unk36).wrapping_add(512);

        swr!(m_spd_unk36, v);
        vkprint!(
            1,
            "SpdDmaTransfer buf:{:08x} bcr:{} dir:{}\n",
            cur as u32,
            0x40020,
            dir
        );
        if dir != 0 {
            memcpy(
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut u8,
                cur,
                blkremainder as usize,
            );
            result = crate::speed::SpdDmaTransfer_extrans_1(
                0,
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
                0x40020,
                dir,
            );
            if result < 0 {
                return result;
            }
        } else {
            result = crate::speed::SpdDmaTransfer_extrans_1(
                0,
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
                0x40020,
                0,
            );
            if result < 0 {
                return result;
            }
            memcpy(
                cur,
                st().g_atapi_xfer_buf.as_mut_ptr() as *const u8,
                blkremainder as usize,
            );
        }
    }
    vkprint!(1, "DmaRun_atapi_extrans End.\n");
    0
}

/// `DmaRun_atapi_extrans2` (`xatapi.c`).
unsafe fn DmaRun_atapi_extrans2(buf: *mut u8, blkcount: i32, blksize: i32, dir: i32) -> i32 {
    let mut efbits: u32 = 0;
    let mut sysclk = SysClock::default();
    let mut cur = buf;

    vkprint!(1, "DmaRun_atapi_extrans start\n");
    crate::speed::FpgaLayer2Off();
    crate::speed::FpgaClearBuffer();
    crate::speed::FpgaXfdir(dir);
    CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
    USec2SysClock(0x989680, &mut sysclk);
    let mut result = SetAlarm(&sysclk, AtaAlarmrHandle, core::ptr::null_mut());

    if result < 0 {
        return result;
    }
    loop {
        speedIntrEnable(3);
        WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
        if (efbits & 1) != 0 {
            vkprint!(
                1,
                "DEV5 ATA: error: DmaRun_atapi_extrans, ata timedout\n"
            );
            return -502;
        }
        if (efbits & 4) != 0 {
            vkprint!(
                1,
                "DEV5 ATA: error: DmaRun_atapi_extrans, Media Eject\n"
            );
            return -550;
        }
        if (srd!(r_spd_intr_stat) & 2) != 0 {
            break;
        }
        if (srd!(r_spd_ata_control) & 1) != 0 {
            let error = crate::speed::sceAtaGetError() as u8;

            vkprint!(
                1,
                "DEV5 ATA: error: cmd err 0x{:02x}, 0x{:02x}, while DmaRun\n",
                srd!(r_spd_ata_status),
                error
            );
            return if (error & 0x80) == 0 { -503 } else { -510 };
        }
        vkprint!(1, "DEV5 ATA: warning: ata intr without error.\n");
    }
    let dma_ctrl = if srd!(r_spd_rev_1) >= 0x11 { 6 } else { 4 };

    swr!(r_spd_dma_ctrl, dma_ctrl);
    crate::speed::ata_pre_dma_cb();
    crate::speed::FpgaLayer1On();
    crate::speed::FpgaXfrenOn();
    let blkremainder = blkcount.wrapping_mul(blksize) & 0x1FF;
    let mut extransres: i32 = 0;
    let mut blksectors = ((blkcount.wrapping_mul(blksize) as u32) >> 9) as u32;
    while blksectors != 0 {
        let fpga_spckcnt: u32;
        let mut i: u32 = 0;

        loop {
            let cnt = crate::speed::do_fpga_check_spckcnt() as u32;

            if cnt >= 3 || cnt >= blksectors {
                fpga_spckcnt = cnt;
                break;
            }
            match i / 500 {
                0 => {}
                1 => {
                    DelayThread(100);
                }
                _ => {
                    DelayThread(10000);
                }
            }
            prussia_iop_kernel::imports::PollEventFlag(
                st().g_atapi_event_flag,
                5,
                WEF_OR | WEF_CLEAR,
                &mut efbits,
            );
            if (efbits & 1) != 0 {
                vkprint!(
                    1,
                    "DEV5 ATA: error: DmaRun_atapi_extrans, ata timedout\n"
                );
                crate::speed::FpgaXfrenOff();
                crate::speed::FpgaLayer1Off();
                crate::speed::ata_post_dma_cb();
                if (srd!(r_spd_intr_stat) & 2) == 0 && (srd!(r_spd_ata_control) & 1) != 0 {
                    let error = crate::speed::sceAtaGetError() as u8;

                    vkprint!(
                        1,
                        "DEV5 ATA: error: cmd err 0x{:02x}, 0x{:02x}, while DmaRun\n",
                        srd!(r_spd_ata_status),
                        error
                    );
                    return if (error & 0x80) == 0 { -503 } else { -510 };
                }
                return -502;
            }
            if (efbits & 4) != 0 {
                vkprint!(
                    1,
                    "DEV5 ATA: error: DmaRun_atapi_extrans, Media Eject\n"
                );
                crate::speed::FpgaXfrenOff();
                crate::speed::FpgaLayer1Off();
                crate::speed::ata_post_dma_cb();
                return -550;
            }
            i += 1;
        }
        let fpga_spckcnt = if blksectors < fpga_spckcnt {
            blksectors
        } else {
            fpga_spckcnt
        };
        let fpga_spckcnt_bytes = fpga_spckcnt << 9;

        vkprint!(
            1,
            "DmaRun_atapi_extrans  cnt {} nblk {} secsize {} bcr {:08x}\n",
            fpga_spckcnt,
            blksectors,
            blksize,
            (fpga_spckcnt_bytes << 9) | 0x20
        );
        extransres = crate::speed::SpdDmaTransfer_extrans_2(
            0,
            cur as *mut c_void,
            (fpga_spckcnt_bytes << 9) | 0x20,
            dir,
        );
        if extransres < 0 {
            break;
        }
        cur = cur.add(fpga_spckcnt_bytes as usize);
        blksectors -= fpga_spckcnt;
    }
    crate::speed::FpgaXfrenOff();
    crate::speed::FpgaLayer1Off();
    crate::speed::ata_post_dma_cb();
    if extransres >= 0 && blkremainder != 0 {
        while (srd!(r_spd_intr_stat) & 1) == 0 {}
        let v = srd!(m_spd_unk36).wrapping_add(512);

        swr!(m_spd_unk36, v);
        vkprint!(
            1,
            "SpdDmaTransfer buf:{:08x} bcr:{} dir:{}\n",
            cur as u32,
            0x40020,
            dir
        );
        crate::speed::ata_pre_dma_cb();
        crate::speed::FpgaLayer1On();
        crate::speed::FpgaXfrenOn();
        if dir != 0 {
            memcpy(
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut u8,
                cur,
                blkremainder as usize,
            );
            extransres = crate::speed::SpdDmaTransfer_extrans_2(
                0,
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
                0x40020,
                dir,
            );
        } else {
            extransres = crate::speed::SpdDmaTransfer_extrans_2(
                0,
                st().g_atapi_xfer_buf.as_mut_ptr() as *mut c_void,
                0x40020,
                0,
            );
            if extransres >= 0 {
                memcpy(
                    cur,
                    st().g_atapi_xfer_buf.as_mut_ptr() as *const u8,
                    blkremainder as usize,
                );
            }
        }
        crate::speed::FpgaXfrenOff();
        crate::speed::FpgaLayer1Off();
        crate::speed::ata_post_dma_cb();
    }
    if extransres < 0 {
        return extransres;
    }
    vkprint!(1, "DmaRun_atapi_extrans End.\n");
    0
}

/// `sceCdAtapiWaitResult_local` (`xatapi.c`).
unsafe fn sceCdAtapiWaitResult_local() -> i32 {
    let mut res: i32 = 0;
    let mut efbits: u32 = 0;

    match st().atad_cmd_state.type_atapi {
        1 | 8 => {
            vkprint!(1, "waitresult\n");
            WaitEventFlag(st().g_atapi_event_flag, 7, WEF_OR | WEF_CLEAR, &mut efbits);
            if (efbits & 1) != 0 {
                res = -502;
                vkprint!(
                    1,
                    "DEV5 ATA: error: ata timedout while non data command\n"
                );
            }
            if (efbits & 4) != 0 {
                res = -550;
                vkprint!(
                    1,
                    "DEV5 ATA: error: ata eject while non data command\n"
                );
            }
        }
        4 | 5 | 6 => {
            vkprint!(1, "waitresult dma\n");
            if st().g_reset_scrambling_pack == 0 {
                res = DmaRun_atapi(
                    st().atad_cmd_state.buf_atapi,
                    st().atad_cmd_state.blkcount_atapi as i32,
                    st().atad_cmd_state.blksize_atapi as i32,
                    st().atad_cmd_state.dir_atapi,
                );
            } else if st().atad_cmd_state.dir_atapi != 0 {
                let mut padinfo: i32 = 0;
                let blktotal1 = st()
                    .atad_cmd_state
                    .blkcount_atapi
                    .wrapping_mul(st().atad_cmd_state.blksize_atapi) as i32;
                let mut blkoffs: i32 = 0;

                while blkoffs < blktotal1 {
                    let padres = crate::Mpeg2CheckPadding(
                        st().atad_cmd_state.buf_atapi.add(blkoffs as usize),
                        (blktotal1 - blkoffs) as u32,
                        &mut padinfo,
                        &mut st().g_pes_scrambling_control_pack,
                    );

                    if padres < 0 {
                        res = DmaRun_atapi(
                            st().atad_cmd_state.buf_atapi,
                            st().atad_cmd_state.blkcount_atapi as i32,
                            st().atad_cmd_state.blksize_atapi as i32,
                            st().atad_cmd_state.dir_atapi,
                        );
                        break;
                    }
                    st().atad_cmd_state.blksize_atapi = 2048;
                    st().atad_cmd_state.blkcount_atapi = padinfo as u32;
                    res = if padres != 0 {
                        DmaRun_atapi_extrans1(
                            st().atad_cmd_state.buf_atapi.add(blkoffs as usize),
                            padinfo,
                            2048,
                            st().atad_cmd_state.dir_atapi,
                        )
                    } else {
                        DmaRun_atapi(
                            st().atad_cmd_state.buf_atapi.add(blkoffs as usize),
                            padinfo,
                            2048,
                            st().atad_cmd_state.dir_atapi,
                        )
                    };
                    blkoffs += st()
                        .atad_cmd_state
                        .blkcount_atapi
                        .wrapping_mul(st().atad_cmd_state.blksize_atapi)
                        as i32;
                }
            } else {
                res = DmaRun_atapi_extrans2(
                    st().atad_cmd_state.buf_atapi,
                    st().atad_cmd_state.blkcount_atapi as i32,
                    st().atad_cmd_state.blksize_atapi as i32,
                    0,
                );
            }
            if res != 0 {
                // break
            } else {
                let mut intr_stat_msk: u16 = 0;
                let mut i = 0;
                while i < 100 && intr_stat_msk == 0 {
                    intr_stat_msk = srd!(r_spd_intr_stat) & 1;
                    i += 1;
                }
                if intr_stat_msk != 0 {
                    // break
                } else {
                    vkprint!(1, "ata command not finished yet\n");
                    speedIntrEnable(1);
                    WaitEventFlag(
                        st().g_atapi_event_flag,
                        7,
                        WEF_OR | WEF_CLEAR,
                        &mut efbits,
                    );
                    if (efbits & 1) != 0 {
                        vkprint!(
                            1,
                            "DEV5 ATA: error: ata timedout, buffer stat {:04x}\n",
                            srd!(r_spd_dbuf_stat)
                        );
                        vkprint!(
                            1,
                            "DEV5 ATA: error: istat {:x}, ienable {:x}\n",
                            srd!(r_spd_intr_stat),
                            srd!(r_spd_intr_mask)
                        );
                        res = -502;
                    }
                    if (efbits & 4) != 0 {
                        vkprint!(
                            1,
                            "DEV5 ATA: error: ata eject, buffer stat {:04x}\n",
                            srd!(r_spd_dbuf_stat)
                        );
                        vkprint!(
                            1,
                            "DEV5 ATA: error: istat {:x}, ienable {:x}\n",
                            srd!(r_spd_intr_stat),
                            srd!(r_spd_intr_mask)
                        );
                        res = -550;
                    }
                }
            }
        }
        _ => {
            res = IoRun_atapi(core::ptr::addr_of_mut!(st().atad_cmd_state));
        }
    }
    if res == 0 {
        let mut ata_status_tmp = srd!(r_spd_ata_status) as u8;

        if (ata_status_tmp & 0x80) != 0 {
            res = ata_wait_busy1_busy();
            ata_status_tmp = srd!(r_spd_ata_status) as u8;
        }
        if (ata_status_tmp & 1) != 0 {
            let error = crate::speed::sceAtaGetError() as u8;

            vkprint!(
                1,
                "DEV5 ATA: error: cmd status 0x{:02x}, error 0x{:02x}\n",
                ata_status_tmp,
                error
            );
            res = if (error & 0x80) != 0 { -510 } else { -503 };
        }
    }
    CancelAlarm(AtaAlarmrHandle, core::ptr::null_mut());
    speedLEDCtl(0);
    vkprint!(1, "sceCdAtapiWaitResult_local() End.\n");
    if res != 0 {
        vkprint!(1, "DEV5 ATA: error: ATA failed, {}\n", res);
    }
    res
}

/// `xatapi_8_sceCdAtapiWaitResult` (`xatapi.c`).
#[no_mangle]
pub unsafe extern "C" fn xatapi_8_sceCdAtapiWaitResult() -> i32 {
    let mut efinfo: IopEventInfo = core::mem::zeroed();

    if crate::speed::vReferEventFlagStatus(st().g_acmd_evfid, &mut efinfo) != 0
        || (efinfo.currBits & 1) != 0
    {
        vkprint!(1, "sceCdAtapiWaitResult Call Error\n");
        return -511;
    }
    let restmp = sceCdAtapiWaitResult_local();

    SetEventFlag(st().g_acmd_evfid, 1);
    restmp
}

/// `create_event_flags` (`xatapi.c`).
///
/// Deviation: the C `iop_event_t` leaves `option` uninitialized for the
/// first `CreateEventFlag` call; this port always passes 0.
pub(crate) unsafe fn create_event_flags() -> i32 {
    let mut efparam = prussia_iop_kernel::eventflag::IopEvent {
        attr: EA_SINGLE,
        option: 0,
        bits: 0,
    };

    st().g_atapi_event_flag =
        CreateEventFlag(&efparam as *const _ as *const c_void);
    if st().g_atapi_event_flag < 0 {
        return 1;
    }
    efparam.attr = EA_MULTI;
    efparam.option = 0;
    efparam.bits = 1;
    st().g_acmd_evfid = CreateEventFlag(&efparam as *const _ as *const c_void);
    if st().g_acmd_evfid >= 0 {
        efparam.bits = 1;
        st().g_adma_evfid = CreateEventFlag(&efparam as *const _ as *const c_void);
        if st().g_adma_evfid >= 0 {
            efparam.bits = 1;
            st().g_io_event_flag = CreateEventFlag(&efparam as *const _ as *const c_void);
            if st().g_io_event_flag >= 0 {
                sceCdSC(0xFFFFFFE0u32 as i32, &mut st().g_acmd_evfid);
                sceCdSC(0xFFFFFFDFu32 as i32, &mut st().g_adma_evfid);
                return 1;
            }
        }
    }
    if st().g_atapi_event_flag >= 0 {
        DeleteEventFlag(st().g_atapi_event_flag);
    }
    if st().g_acmd_evfid >= 0 {
        DeleteEventFlag(st().g_acmd_evfid);
    }
    if st().g_adma_evfid >= 0 {
        DeleteEventFlag(st().g_adma_evfid);
    }
    0
}
