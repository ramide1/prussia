//! `cdfs.c`: ISO9660 filesystem over the arcade CD/DVD drive.

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateSema, DeleteSema, DelayThread, FreeSysMemory, SignalSema, WaitSema,
    FlushDcache,
};

use crate::acd::{
    acd_delay, acd_read, acd_ready, acd_setup,
};
use crate::types::*;

/// `Cdfsc`: the filesystem softc.
static mut CDFSC: CdfsSoftc = CdfsSoftc::zeroed();

#[inline(never)]
pub fn cdfsc() -> *mut CdfsSoftc {
    core::hint::black_box(core::ptr::addr_of_mut!(CDFSC))
}

/// `memcpy`.
unsafe fn memcpy(dst: *mut u8, src: *const u8, count: usize) {
    let mut i = 0;
    while i < count {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

/// `strncmp`.
unsafe fn strncmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;
    while i < n {
        let ca = *a.add(i);
        let cb = *b.add(i);
        if ca != cb {
            return ca as i32 - cb as i32;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
    0
}

/// `cdfs_reset`.
unsafe fn cdfs_reset(cdfsc: *mut CdfsSoftc) {
    (*cdfsc).all = 0;
    (*cdfsc).ptable = core::ptr::null_mut();
    (*cdfsc).ptnum = 0;
    (*cdfsc).rootlsn = 0;
    (*cdfsc).rootsize = 0;
    (*cdfsc).rootidx = -1;
    (*cdfsc).dcache = core::ptr::null_mut();
    (*cdfsc).dclsn = 0;
    (*cdfsc).dcsize = 0;
    (*cdfsc).pcache = core::ptr::null_mut();
    (*cdfsc).pcsize = 0;
}

/// `cdfs_path_init`: walk the path table, counting entries (and filling
/// `ptable` when non-null).
unsafe fn cdfs_path_init(
    mut ptable: *mut CdfsPtable,
    mut path: *mut Iso9660Path,
    mut size: u32,
) -> i32 {
    let mut count = 0;
    while size != 0 {
        let v4 = (((*path).name_len[0] as u32) | (((*path).name_len[1] as u32) << 8)) + 1 & 0xFFFF_FFFE;
        if !ptable.is_null() {
            (*ptable).path = path;
            (*ptable).size = 0;
            ptable = ptable.add(1);
        }
        size = size.wrapping_sub(8).wrapping_sub(v4);
        path = (path as *mut u8).add((v4 + 8) as usize) as *mut Iso9660Path;
        count += 1;
    }
    count
}

/// `cdfs_ready_done`.
extern "C" fn cdfs_ready_done(acd: *mut Acd, arg: *mut c_void, ret: i32) {
    unsafe {
        let arg = arg as *const CdfsSoftc;
        let mut flg = 0;
        if ret >= -255 {
            flg = 1;
        } else {
            let asc = (-(ret & 0xFFFF)) as u16 as i32;
            let delay;
            if (-ret) >> 16 == 6 {
                delay = if asc == 10496 { acd_delay() } else { 0 };
            } else {
                delay = if asc == 1025 { 1_000_000 } else { -1 };
            }
            if delay < 0 {
                flg = 1;
            } else {
                if delay > 0 {
                    DelayThread(delay as u32);
                }
                if acd_ready(acd) < 0 {
                    flg = 1;
                }
            }
        }
        if flg != 0 {
            if (*arg).semid > 0 {
                SignalSema((*arg).semid);
            }
        }
    }
}

/// `cdfs_detach`.
unsafe fn cdfs_detach(cdfsc: *mut CdfsSoftc) {
    let ptr = (*cdfsc).ptable;
    if !ptr.is_null() {
        FreeSysMemory(ptr as *mut c_void);
    }
    let ptr_v1 = (*cdfsc).pcache;
    if !ptr_v1.is_null() {
        FreeSysMemory(ptr_v1 as *mut c_void);
    }
    let ptr_v2 = (*cdfsc).dcache;
    if !ptr_v2.is_null() {
        FreeSysMemory(ptr_v2 as *mut c_void);
    }
    cdfs_reset(cdfsc);
}

/// `cdfs_attach`: mount (or remount) the disc at `acd`.
pub unsafe fn cdfs_attach(cdfsc: *mut CdfsSoftc, acd: *mut Acd, remount: i32) -> i32 {
    let semid = (*cdfsc).semid;
    let mut active;
    if semid <= 0 {
        active = -9;
    } else {
        active = WaitSema(semid);
    }
    if active >= 0 {
        acd_setup(
            (*cdfsc).buf.as_mut_ptr() as *mut Acd,
            Some(cdfs_ready_done),
            cdfsc as *mut c_void,
            -5_000_000,
        );
        if acd_ready((*cdfsc).buf.as_mut_ptr() as *mut Acd) < 0 {
            if (*cdfsc).semid > 0 {
                SignalSema((*cdfsc).semid);
            }
        }
    }
    let mut active_v3 = -9;
    if (*cdfsc).semid > 0 {
        active_v3 = WaitSema((*cdfsc).semid);
    }
    if active_v3 < 0 {
        return -6;
    }
    let mut active_v6 = (*cdfsc).all;
    if remount != 0 && active_v6 != 0 {
        cdfs_detach(cdfsc);
        active_v6 = 0;
    }
    let mut ret = -16;
    if active_v6 == 0 {
        let buf = (*cdfsc).buf.as_mut_ptr();
        let mut v17: AcdLsn = 16;
        loop {
            FlushDcache();
            let active_v12 = acd_read(acd, v17, buf as *mut c_void, 1);
            ret = active_v12;
            if active_v12 < 0 {
                kprintf!(b"cdfs:super:read: error %d\n\0", active_v12);
                break;
            }
            if strncmp(buf.add(1), b"CD001\0".as_ptr(), 5) == 0 {
                let active_v13 = *buf as i32;
                if active_v13 == 255 {
                    kprintf!(b"cdfs:%u:invalid descriptor\n\0",
                        v17,
                    );
                    ret = -6;
                    break;
                }
                if active_v13 == 1 {
                    (*cdfsc).all = *(buf as *const u32).add(20);
                    (*cdfsc).rootlsn = core::ptr::read_unaligned(buf.add(158) as *const u32);
                    (*cdfsc).rootsize = core::ptr::read_unaligned(buf.add(166) as *const u32);
                    ret = 0;
                    break;
                }
            }
            v17 += 1;
            ret = -6;
            if v17 >= 0x64 {
                break;
            }
        }
        if ret == 0 {
            let ret_v14 = core::ptr::read_unaligned(buf.add(132) as *const u32);
            let lsn = core::ptr::read_unaligned(buf.add(140) as *const u32);
            (*cdfsc).pcsize = ret_v14;
            let ret_v16 = (ret_v14.wrapping_add(2047)) >> 11;
            FlushDcache();
            let pcache_v17 = AllocSysMemory(0, (ret_v16 << 11) as i32, core::ptr::null_mut())
                as *mut Iso9660Path;
            (*cdfsc).pcache = pcache_v17;
            if pcache_v17.is_null() {
                ret = -12;
            } else {
                ret = acd_read(acd, lsn, pcache_v17 as *mut c_void, ret_v16 as i32);
                if ret >= 0 {
                    let active_v18 = cdfs_path_init(core::ptr::null_mut(), (*cdfsc).pcache, (*cdfsc).pcsize);
                    (*cdfsc).ptnum = active_v18;
                    let ptable_v19 = if active_v18 == 0 {
                        core::ptr::null_mut()
                    } else {
                        AllocSysMemory(0, 8 * active_v18, core::ptr::null_mut()) as *mut CdfsPtable
                    };
                    if active_v18 == 0 || !ptable_v19.is_null() {
                        (*cdfsc).ptable = ptable_v19;
                        let n = cdfs_path_init((*cdfsc).ptable, (*cdfsc).pcache, (*cdfsc).pcsize);
                        let mut i = 0;
                        while i < n {
                            let p = (*cdfsc).ptable.add(i as usize);
                            let path = (*p).path;
                            let extent = core::ptr::read_unaligned((*path).extent.as_ptr() as *const u32);
                            if (*cdfsc).rootlsn == extent {
                                (*p).size = (*cdfsc).rootsize;
                                (*cdfsc).rootidx = i;
                                break;
                            }
                            i += 1;
                        }
                        ret = 0;
                    } else {
                        kprintf!(b"accdvd:cdfs:path_read: malloc failed\n\0");
                        let ptr = (*cdfsc).pcache;
                        if !ptr.is_null() {
                            FreeSysMemory(ptr as *mut c_void);
                        }
                        (*cdfsc).pcache = core::ptr::null_mut();
                        ret = -12;
                    }
                }
            }
        }
    }
    if (*cdfsc).semid > 0 {
        SignalSema((*cdfsc).semid);
    }
    ret
}

/// `cdfs_mount`.
pub unsafe fn cdfs_mount() -> i32 {
    let mut v1 = Acd::zeroed();
    acd_setup(&mut v1, None, core::ptr::null_mut(), 5_000_000);
    cdfs_attach(cdfsc(), &mut v1, 0)
}

/// `cdfs_umount`.
pub unsafe fn cdfs_umount() -> i32 {
    let cdfsc = cdfsc();
    if (*cdfsc).semid <= 0 {
        return -9;
    }
    let ret = WaitSema((*cdfsc).semid);
    if ret < 0 {
        return ret;
    }
    cdfs_detach(cdfsc);
    if (*cdfsc).semid > 0 {
        SignalSema((*cdfsc).semid);
    }
    0
}

/// `cdfs_recover`: retry through a remount when the error is a
/// disc-change class error, otherwise give up.
pub unsafe fn cdfs_recover(ret: i32) -> i32 {
    let mut v1 = -ret;
    loop {
        if !(v1 >= 255
            && ((v1 >> 16) == 6 || (v1 & 0xFFFF) == 1025 || (v1 & 0xFFFF) == 10240))
        {
            return -5;
        }
        let mut acd_data = Acd::zeroed();
        let v3 = cdfs_attach(cdfsc(), &mut acd_data, 1);
        v1 = -v3;
        if v3 >= 0 {
            return 1;
        }
    }
}

/// `cdfs_lookup`: resolve `path` (backslash separated, `pathlen` bytes)
/// against the mounted ISO9660 tree.
pub unsafe fn cdfs_lookup(
    result: *mut CdfsDirent,
    path: *const u8,
    pathlen: i32,
) -> i32 {
    let mut acd_data = Acd::zeroed();
    acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
    let acd = &mut acd_data as *mut Acd;
    loop {
        let cdfsc = cdfsc();
        let mut v6 = -9;
        if (*cdfsc).semid > 0 {
            v6 = WaitSema((*cdfsc).semid);
        }
        if v6 < 0 {
            return -6;
        }
        if (*cdfsc).all != 0 {
            let mut ret_v57 = -2i32;
            let mut v9 = path.add(1);
            if pathlen <= 0 || *path == b'\\' {
                let mut len = pathlen - 1;
                let mut idx = (*cdfsc).rootidx;
                loop {
                    let namlen = len;
                    let name_v8 = v9;
                    while len > 0 {
                        if *v9 == b'\\' {
                            break;
                        }
                        len -= 1;
                        v9 = v9.add(1);
                    }
                    if len <= 0 {
                        let mut dirent: *mut u8 = core::ptr::null_mut();
                        if namlen != 0 {
                            let pte = (*cdfsc).ptable.add(idx as usize);
                            let mut v33 = (*pte).size as i32;
                            let mut lsn = core::ptr::read_unaligned(
                                (*(*pte).path).extent.as_ptr() as *const u32
                            );
                            let dcsize = (*cdfsc).dcsize;
                            FlushDcache();
                            let mut size_v29 = 0i32;
                            if lsn != (*cdfsc).dclsn {
                                let ret_v30 = acd_read(
                                    acd,
                                    lsn,
                                    (*cdfsc).buf.as_mut_ptr() as *mut c_void,
                                    1,
                                );
                                if ret_v30 < 0 {
                                    (*cdfsc).dclsn = 0;
                                    size_v29 = ret_v30;
                                } else {
                                    let mut ret_v31 = v33.wrapping_sub(1);
                                    let mut lsn_valid = true;
                                    if v33 == 0 {
                                        // Find the "." entry of the first directory.
                                        let mut dirent_v32 = (*cdfsc).buf.as_mut_ptr()
                                            as *mut Iso9660Dirent;
                                        let mut idx_v33 = 2048i32;
                                        v33 = 0;
                                        while idx_v33 != 0 {
                                            let v40 = (*dirent_v32).length[0] as i32;
                                            if v40 == 0 {
                                                break;
                                            }
                                            if (*dirent_v32).name_len[0] == 1
                                                && *(*dirent_v32).name.as_ptr() == 0
                                            {
                                                v33 = core::ptr::read_unaligned(
                                                    (*dirent_v32).size.as_ptr() as *const u32,
                                                ) as i32;
                                                break;
                                            }
                                            idx_v33 -= v40;
                                            dirent_v32 = (dirent_v32 as *mut u8).add(v40 as usize)
                                                as *mut Iso9660Dirent;
                                        }
                                        (*pte).size = v33 as u32;
                                        ret_v31 = v33.wrapping_sub(1);
                                    }
                                    if v33 == 0 {
                                        size_v29 = 0;
                                    } else {
                                        let n = (ret_v31 as u32) >> 11;
                                        let dirent_v37: *mut u8;
                                        if dcsize >= (ret_v31 as u32) >> 11 {
                                            dirent_v37 = (*cdfsc).dcache as *mut u8;
                                        } else {
                                            if !(*cdfsc).dcache.is_null() {
                                                FreeSysMemory((*cdfsc).dcache as *mut c_void);
                                            }
                                            let path_v36 = AllocSysMemory(
                                                0,
                                                (n << 11) as i32,
                                                core::ptr::null_mut(),
                                            );
                                            dirent_v37 = path_v36 as *mut u8;
                                            (*cdfsc).dcache = path_v36 as *mut Iso9660Dirent;
                                            if !path_v36.is_null() {
                                                (*cdfsc).dcsize = n;
                                            } else {
                                                (*cdfsc).dcsize = 0;
                                            }
                                            if path_v36.is_null() {
                                                lsn_valid = false;
                                            }
                                        }
                                        size_v29 = 0;
                                        if lsn_valid && lsn != 0 {
                                            if n != 0 {
                                                size_v29 = v33;
                                                if acd_read(acd, lsn + 1, dirent_v37 as *mut c_void, n as i32) < 0 {
                                                    lsn_valid = false;
                                                    size_v29 = 0;
                                                }
                                            } else {
                                                size_v29 = v33;
                                            }
                                        }
                                        if lsn_valid {
                                            (*cdfsc).dclsn = lsn;
                                        } else {
                                            (*cdfsc).dclsn = 0;
                                        }
                                    }
                                }
                            }
                            let mut dirent_v38 = (*cdfsc).buf.as_mut_ptr() as *mut Iso9660Dirent;
                            if size_v29 >= 0 {
                                let mut n_v39 = 1i32;
                                let mut i_v40 = 1i32;
                                loop {
                                    loop {
                                        n_v39 -= 1;
                                        let mut rest = 2048i32;
                                        if n_v39 < 0 {
                                            break;
                                        }
                                        if size_v29 < 2048 {
                                            rest = size_v29;
                                        }
                                        size_v29 -= rest;
                                        while rest > 0 {
                                            let v48 = (*dirent_v38).length[0] as i32;
                                            if v48 == 0 {
                                                break;
                                            }
                                            if namlen == (*dirent_v38).name_len[0] as i32 {
                                                let mut len_v43 = name_v8;
                                                let mut idx_v44 = namlen - 1;
                                                let mut s2_v45 = (*dirent_v38).name.as_ptr();
                                                loop {
                                                    if idx_v44 < 0 {
                                                        break;
                                                    }
                                                    let v52 = *len_v43;
                                                    len_v43 = len_v43.add(1);
                                                    let v53 = *s2_v45 as i32 - v52 as i32;
                                                    let cur = *s2_v45;
                                                    s2_v45 = s2_v45.add(1);
                                                    if cur != v52 {
                                                        let _ = v53;
                                                        break;
                                                    }
                                                    idx_v44 -= 1;
                                                }
                                                rest -= v48;
                                                let mut matched = idx_v44 < 0;
                                                // C keeps v53 from the loop; a
                                                // zero final index means equal.
                                                if matched {
                                                    ret_v57 = 0;
                                                    dirent = dirent_v38 as *mut u8;
                                                }
                                                if !matched {
                                                    // keep scanning
                                                }
                                            } else {
                                                rest -= (*dirent_v38).length[0] as i32;
                                            }
                                            if !dirent.is_null() {
                                                break;
                                            }
                                            dirent_v38 = (dirent_v38 as *mut u8).add(v48 as usize)
                                                as *mut Iso9660Dirent;
                                        }
                                        if !dirent.is_null() {
                                            break;
                                        }
                                        dirent_v38 = (dirent_v38 as *mut u8).add(rest as usize)
                                            as *mut Iso9660Dirent;
                                    }
                                    if !dirent.is_null() {
                                        break;
                                    }
                                    dirent_v38 = (*cdfsc).dcache;
                                    let mut v55 = size_v29 + 2047;
                                    if size_v29 + 2047 < 0 {
                                        v55 = size_v29 + 4094;
                                    }
                                    n_v39 = v55 >> 11;
                                    i_v40 -= 1;
                                    if i_v40 < 0 {
                                        break;
                                    }
                                }
                            } else {
                                ret_v57 = size_v29;
                            }
                        }
                        if !dirent.is_null() {
                            let d = dirent;
                            (*result).d_lsn = core::ptr::read_unaligned(d.add(2) as *const u32);
                            (*result).d_size = core::ptr::read_unaligned(d.add(10) as *const u32);
                            (*result).d_vol = (*d.add(28) as u32) | ((*d.add(29) as u32) << 8);
                            let v57 = *d.add(32);
                            (*result).d_ftype = *d.add(25);
                            (*result).d_namlen = v57;
                            let t0 = v57 as usize;
                            *(*result).d_name.as_mut_ptr().add(t0) = 0;
                            let d_namlen = (*result).d_namlen;
                            (*result).d_time.t_mon = *d.add(19);
                            (*result).d_time.t_day = *d.add(20);
                            (*result).d_time.t_hour = *d.add(21);
                            (*result).d_time.t_padding = 0;
                            (*result).d_time.t_min = *d.add(22);
                            (*result).d_time.t_sec = *d.add(23);
                            (*result).d_time.t_year = (*d.add(18) as u16) + 1900;
                            memcpy((*result).d_name.as_mut_ptr(), d.add(33), d_namlen as usize);
                            ret_v57 = 0;
                        }
                        break;
                    }
                    let namlen_v9 = namlen - len;
                    let idx_v10 = idx;
                    if namlen_v9 != 0
                        && (namlen_v9 != 1
                            || (name_v8 as *const Iso9660Dirent).read().length[0] != 46)
                    {
                        let first = *name_v8;
                        let second = *name_v8.add(1);
                        if namlen_v9 == 2 && first == 46 && second == 46 {
                            let p = (*cdfsc).ptable.add(idx as usize);
                            let parent = (*p).path;
                            idx = ((*parent).parent[0] as i32
                                | ((*parent).parent[1] as i32) << 8)
                                - 1;
                        } else {
                            let mut high = (*cdfsc).ptnum;
                            let mut low = idx;
                            let mut v21 = high;
                            loop {
                                let ret = low + high;
                                if low >= v21 {
                                    idx = -1;
                                    break;
                                }
                                v21 = ret / 2;
                                let path_v16 = (*cdfsc).ptable.add((ret / 2) as usize);
                                let path_ptr = (*path_v16).path;
                                let v23 = ((*path_ptr).parent[1] as i32) << 8;
                                let parent_idx =
                                    ((*path_ptr).parent[0] as i32 | v23) - 1;
                                let mut ret_v18 = parent_idx - idx_v10;
                                if parent_idx == idx_v10 {
                                    let mut len_v19 = (*path_ptr).name_len[0] as i32
                                        | (((*path_ptr).name_len[1] as i32) << 8);
                                    let mut s2 = (*path_ptr).name.as_ptr();
                                    if namlen_v9 < len_v19 {
                                        len_v19 = namlen_v9;
                                    }
                                    let mut idx_v21 = len_v19 - 1;
                                    let mut dirent_v22 = name_v8;
                                    while idx_v21 >= 0 {
                                        let len_v23 = (dirent_v22 as *const Iso9660Dirent)
                                            .read()
                                            .length[0] as i32;
                                        dirent_v22 = dirent_v22.add(1);
                                        let cur = *s2 as i32;
                                        s2 = s2.add(1);
                                        ret_v18 = cur - len_v23;
                                        if cur != len_v23 {
                                            break;
                                        }
                                        idx_v21 -= 1;
                                    }
                                    if idx_v21 < 0 {
                                        ret_v18 = 0;
                                    }
                                }
                                if ret_v18 < 0 {
                                    low = v21 + 1;
                                    v21 = high;
                                } else {
                                    high = v21;
                                    if ret_v18 <= 0 {
                                        idx = v21;
                                        break;
                                    }
                                }
                            }
                        }
                    }
                    v9 = v9.add(1);
                    if idx < 0 {
                        break;
                    }
                    len -= 1;
                }
            }
            if (*cdfsc).semid > 0 {
                SignalSema((*cdfsc).semid);
            }
            return ret_v57;
        }
        if (*cdfsc).semid > 0 {
            SignalSema((*cdfsc).semid);
        }
        let mut cd = Acd::zeroed();
        let v8 = cdfs_attach(cdfsc, &mut cd, 1);
        if v8 < 0 {
            return v8;
        }
    }
}

/// `cdfs_read`.
pub unsafe fn cdfs_read(file: *mut CdfsFile, buf: *mut c_void, size: i32) -> i32 {
    let cdfsc = cdfsc();
    if (*cdfsc).semid == 0 {
        return -6;
    }
    let mut acd_data = Acd::zeroed();
    acd_setup(&mut acd_data, None, core::ptr::null_mut(), 5_000_000);
    let acd = &mut acd_data as *mut Acd;
    let mut cpos = (*file).f_pos;
    let mut f_size = (*file).f_size;
    let off = cpos & 0x7FF;
    let mut npos = cpos.wrapping_sub(off.wrapping_sub(2048));
    let mut ret;
    if (cpos & 0x7FF) == 0 {
        ret = 0;
    } else {
        if cpos.wrapping_add(size as u32) < f_size {
            f_size = cpos.wrapping_add(size as u32);
        }
        let mut len = (2048 - (cpos & 0x7FF)) as i32;
        if f_size < npos {
            npos = f_size;
            len = f_size.wrapping_sub(cpos) as i32;
        }
        let mut lsn = (*file).f_lsn.wrapping_add(cpos >> 11);
        if len <= 0 {
            ret = len;
        } else {
            let mut ret_v8 = -9;
            if (*cdfsc).semid > 0 {
                ret_v8 = WaitSema((*cdfsc).semid);
            }
            ret = -6;
            if ret_v8 >= 0 {
                let mut ret_v10 = -11;
                if (*cdfsc).all != 0 {
                    if lsn != 0 && (*cdfsc).dclsn == lsn {
                        ret_v10 = 1;
                    }
                    if ret_v10 <= 0 {
                        ret_v10 = acd_read(acd, lsn, (*cdfsc).buf.as_mut_ptr() as *mut c_void, 1);
                    }
                }
                if ret_v10 <= 0 {
                    len = ret_v10;
                    lsn = 0;
                } else {
                    memcpy(
                        buf as *mut u8,
                        (*cdfsc).buf.as_ptr().add(off as usize),
                        len as usize,
                    );
                    (*file).f_pos = npos;
                }
                (*cdfsc).dclsn = lsn;
                if (*cdfsc).semid > 0 {
                    SignalSema((*cdfsc).semid);
                }
                ret = len;
            }
        }
    }
    let data = (buf as *mut u8).add(ret as usize);
    if ret < 0 {
        return ret;
    }
    let mut rest = size - ret;
    let cpos_v14 = (*file).f_pos;
    let mut npos_v15 = cpos_v14.wrapping_add(rest as u32);
    if (*file).f_size < cpos_v14.wrapping_add(rest as u32) {
        npos_v15 = (*file).f_size;
    }
    let npos_v16 = npos_v15 - (npos_v15 & 0x7FF);
    let mut lsn_v17 = (*file).f_lsn.wrapping_add(cpos_v14 >> 11);
    let mut len_v18 = npos_v16.wrapping_sub(cpos_v14) as i32;
    if (npos_v16.wrapping_sub(cpos_v14) as i32) < 2048 {
        len_v18 = 0;
        ret = len_v18;
    } else {
        let mut ptr = data;
        if (data as usize & 3) == 0 {
            let ret_v32 = acd_read(
                acd,
                (*file).f_lsn.wrapping_add(cpos_v14 >> 11),
                data as *mut c_void,
                len_v18 / 2048,
            );
            if ret_v32 <= 0 {
                len_v18 = ret_v32;
            } else {
                (*file).f_pos = npos_v16;
            }
            ret = len_v18;
        } else {
            let mut rest_v20 = npos_v16.wrapping_sub(cpos_v14) as i32;
            let mut flg = 0;
            loop {
                if rest_v20 <= 0 {
                    flg = 1;
                    break;
                }
                let mut ret_v21 = -9;
                if (*cdfsc).semid > 0 {
                    ret_v21 = WaitSema((*cdfsc).semid);
                }
                ret = -6;
                if ret_v21 < 0 {
                    break;
                }
                let mut ret_v22 = -11;
                if (*cdfsc).all != 0 {
                    if lsn_v17 != 0 && (*cdfsc).dclsn == lsn_v17 {
                        ret_v22 = 1;
                    }
                    if ret_v22 <= 0 {
                        ret_v22 =
                            acd_read(acd, lsn_v17, (*cdfsc).buf.as_mut_ptr() as *mut c_void, 1);
                    }
                }
                if ret_v22 <= 0 {
                    (*cdfsc).dclsn = 0;
                    len_v18 = ret_v22;
                    flg = 1;
                    break;
                }
                memcpy(
                    ptr,
                    cdfsc as *const CdfsSoftc as *const u8,
                    core::mem::size_of::<CdfsSoftc>(),
                );
                ptr = ptr.add(2048);
                rest_v20 -= 2048;
                (*cdfsc).dclsn = lsn_v17;
                lsn_v17 += 1;
                if (*cdfsc).semid > 0 {
                    SignalSema((*cdfsc).semid);
                }
            }
            if flg != 0 {
                ret = len_v18;
                if rest_v20 == 0 {
                    (*file).f_pos = npos_v16;
                }
            }
        }
    }
    let data_v33 = data.add(ret as usize);
    if ret < 0 {
        return ret;
    }
    let rest_v34 = rest - ret;
    let cpos_v35 = (*file).f_pos;
    let mut npos_v36 = cpos_v35.wrapping_add(rest_v34 as u32);
    if (*file).f_size < cpos_v35.wrapping_add(rest_v34 as u32) {
        npos_v36 = (*file).f_size;
    }
    let mut len_v37 = npos_v36.wrapping_sub(cpos_v35) as i32;
    let mut lsn_v38 = (*file).f_lsn.wrapping_add(cpos_v35 >> 11);
    ret = len_v37;
    if (npos_v36.wrapping_sub(cpos_v35) as i32) > 0 {
        let mut ret_v39 = -9;
        if (*cdfsc).semid > 0 {
            ret_v39 = WaitSema((*cdfsc).semid);
        }
        if ret_v39 < 0 {
            ret = -6;
        } else {
            let mut ret_v40 = -11;
            if (*cdfsc).all != 0 {
                if lsn_v38 != 0 && (*cdfsc).dclsn == lsn_v38 {
                    ret_v40 = 1;
                }
                if ret_v40 <= 0 {
                    ret_v40 = acd_read(acd, lsn_v38, (*cdfsc).buf.as_mut_ptr() as *mut c_void, 1);
                }
            }
            if ret_v40 <= 0 {
                len_v37 = ret_v40;
                lsn_v38 = 0;
            } else {
                memcpy(data_v33, (*cdfsc).buf.as_ptr(), len_v37 as usize);
                (*file).f_pos = npos_v36;
            }
            (*cdfsc).dclsn = lsn_v38;
            if (*cdfsc).semid > 0 {
                SignalSema((*cdfsc).semid);
            }
            ret = len_v37;
        }
    }
    let rest_v42 = rest_v34 - ret;
    if ret >= 0 {
        return size - rest_v42;
    }
    ret
}

/// `cdfs_module_status`.
pub extern "C" fn cdfs_module_status() -> i32 {
    unsafe { ((*cdfsc()).semid > 0) as i32 }
}

/// `cdfs_module_start`.
pub extern "C" fn cdfs_module_start(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        let ret = cdfs_module_status();
        if ret != 0 {
            return ret;
        }
        let mut param = prussia_iop_kernel::sema::IopSema {
            attr: 0,
            option: 0,
            initial: 1,
            max: 1,
        };
        let v4 = CreateSema(&mut param as *mut _ as *const c_void);
        if v4 <= 0 {
            kprintf!(b"accdvd:cdfs:sem_alloc: error %d\n\0", v4);
        }
        if v4 <= 0 {
            return -6;
        }
        let cdfsc = cdfsc();
        (*cdfsc).semid = v4;
        cdfs_reset(cdfsc);
        0
    }
}

/// `cdfs_module_stop`.
pub extern "C" fn cdfs_module_stop() -> i32 {
    unsafe {
        let ret = cdfs_module_status();
        if ret == 0 {
            return ret;
        }
        let cdfsc = cdfsc();
        let semid = (*cdfsc).semid;
        if (*cdfsc).semid != 0 {
            if (*cdfsc).semid > 0 {
                WaitSema((*cdfsc).semid);
            }
            cdfs_detach(cdfsc);
            (*cdfsc).semid = 0;
            if semid > 0 {
                SignalSema(semid);
            }
            DeleteSema(semid);
        }
        0
    }
}

/// `cdfs_module_restart`.
pub extern "C" fn cdfs_module_restart(_argc: i32, _argv: *mut *mut u8) -> i32 {
    -88
}

/// Unused marker so the `IopFile`-related imports stay referenced when
/// the crate is built without the tty device: nothing here uses it.
const _: Option<()> = None;
