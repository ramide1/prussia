//! iomanX filesystem driver (`fs_driver.c`): the `sd:`/`mass:` device
//! operations over the FAT driver.
//!
//! Transliterated from the upstream C (AFL 2.0, ps2dev; by Marek
//! Olejnik, Hermes, raipsu and dlanor). This is the `IEEE1394_disk`
//! flavour: the `devctl` and `ioctl2` slots are the upstream `EIO`
//! stubs, and the device name/description are supplied by the consumer
//! through [`init_fs`] (upstream `"sd"`/`"IEEE1394_disk"`). The
//! `BUILDING_USBHDFSD` raw-write and devctl paths are not built
//! (Prussia ports `usbmass_bd` instead; see `prussia_iop_usbhdfsd`).

use core::ffi::c_void;

use prussia_iop_kernel::imports::{
    AddDrv, CreateSema, DelDrv, DeleteSema, SignalSema, WaitSema,
};
use prussia_iop_kernel::ioman::{
    IopDevice, IopDeviceOps, IopDeviceOpsX, IopFile, IoxDirent, IoxStat, FIO_S_IFDIR, FIO_S_IFREG,
    IOP_DT_FS, IOP_DT_FSEXT,
};

use crate::common::{kfree, kmalloc};
use crate::fat::FAT_MAX_NAME;
use crate::fat_driver::{
    fat_get_data, fat_get_file_start_cluster, fat_get_first_direntry, fat_get_next_direntry,
    fat_read_file, fat_set_fat_dir_chain, FatDir, FatDirChainRecord, FatDirList,
    DIR_CHAIN_SIZE, FAT_ATTR_DIRECTORY, FAT_ATTR_HIDDEN, FAT_ATTR_READONLY, FAT_ATTR_SYSTEM,
    FAT_ATTR_VOLUME_LABEL,
};
use crate::fat_write::{
    fat_create_file, fat_delete_file, fat_flush_sectors, fat_rename_file, fat_truncate_file,
    fat_update_sfn, fat_write_file,
};

const EPERM: i32 = 1;
const ENOENT: i32 = 2;
const EIO: i32 = 5;
const EBADF: i32 = 9;
const ENOMEM: i32 = 12;
const EACCES: i32 = 13;
const EFAULT: i32 = 14;
const EEXIST: i32 = 17;
const ENODEV: i32 = 19;
const ENOTDIR: i32 = 20;
const EISDIR: i32 = 21;
const EINVAL: i32 = 22;
const EMFILE: i32 = 24;

// fcntl.h (iop/kernel/include/sys/fcntl.h).
const O_RDONLY: i32 = 0x0001;
const O_WRONLY: i32 = 0x0002;
const O_APPEND: i32 = 0x0100;
const O_CREAT: i32 = 0x0200;
const O_TRUNC: i32 = 0x0400;

const SEEK_SET: i32 = 0;
const SEEK_CUR: i32 = 1;
const SEEK_END: i32 = 2;

// iox_stat.h permission bits.
const FIO_S_IROTH: u32 = 0x0004;
const FIO_S_IWOTH: u32 = 0x0002;
const FIO_S_IXOTH: u32 = 0x0001;

// usbhdfsd-common.h ioctl commands.
const USBMASS_IOCTL_RENAME: i32 = 0x0000;

/// `enum FS_FILE_FLAG`: folder flag is zero, file flag is one.
const FS_FILE_FLAG_FOLDER: i16 = 0;
const FS_FILE_FLAG_FILE: i16 = 1;

/// `MAX_FILES`.
const MAX_FILES: usize = 128;

/// `struct fs_dirent`: common part of files and directories.
#[repr(C)]
#[derive(Clone, Copy)]
struct FsDirent {
    /// 1 for a file, 0 for a folder.
    file_flag: i16,
    /// Padding for folders; unused for files.
    size_change: i16,
    /// The decoded entry.
    fatdir: FatDir,
}

/// `fs_rec`: open-file record.
#[repr(C)]
#[derive(Clone, Copy)]
struct FsRec {
    dirent: FsDirent,
    /// Size-changed flag (upstream keeps a second one here).
    size_change: i16,
    /// Current file position.
    file_pos: u32,
    /// Open mode flags.
    mode: i32,
    /// SFN entry sector (write support).
    sfn_sector: u32,
    /// SFN entry offset (write support).
    sfn_offset: i32,
}

/// `fs_dir`: open-directory record.
#[repr(C)]
struct FsDir {
    dirent: FsDirent,
    /// Current iteration status.
    status: i32,
    /// Directory iterator.
    fatdlist: FatDirList,
    /// Entry currently returned by the iterator.
    current_fatdir: FatDir,
}

/// `iop_sema_t` (thsemap.h).
#[repr(C)]
struct IopSema {
    attr: u32,
    option: u32,
    initial: i32,
    max: i32,
}

const EMPTY_CHAIN: FatDirChainRecord = FatDirChainRecord { cluster: 0, index: 0 };

const EMPTY_FATDIR: FatDir = FatDir {
    attr: 0,
    name: [0; FAT_MAX_NAME],
    cdate: [0; 4],
    ctime: [0; 3],
    adate: [0; 4],
    atime: [0; 3],
    mdate: [0; 4],
    mtime: [0; 3],
    size: 0,
    parent_dir_cluster: 0,
    start_cluster: 0,
    last_cluster: 0,
    chain: [EMPTY_CHAIN; DIR_CHAIN_SIZE],
};

const EMPTY_REC: FsRec = FsRec {
    dirent: FsDirent {
        file_flag: -1,
        size_change: 0,
        fatdir: EMPTY_FATDIR,
    },
    size_change: 0,
    file_pos: 0,
    mode: 0,
    sfn_sector: 0,
    sfn_offset: 0,
};

/// Driver-global state (upstream file statics).
struct FsState {
    /// `fsRec[MAX_FILES]`.
    recs: [FsRec; MAX_FILES],
    /// `_lock_sema_id`.
    lock_sema_id: i32,
    /// `fs_inited`.
    inited: i32,
}

static mut FS_STATE: FsState = FsState {
    recs: [EMPTY_REC; MAX_FILES],
    lock_sema_id: -1,
    inited: 0,
};

#[inline(never)]
fn fs_state() -> *mut FsState {
    core::hint::black_box(core::ptr::addr_of_mut!(FS_STATE))
}

/// Bounded C-string copy (stops at the NUL).
unsafe fn strcpy(dst: *mut u8, src: *const u8) {
    let mut i = 0;
    loop {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            return;
        }
        i += 1;
    }
}

/// Fill an `iox_stat_t` from a directory entry.
unsafe fn fill_stat(stat: *mut IoxStat, fatdir: *const FatDir) {
    (*stat).mode = FIO_S_IROTH | FIO_S_IXOTH;
    if ((*fatdir).attr & FAT_ATTR_DIRECTORY) != 0 {
        (*stat).mode |= FIO_S_IFDIR;
    } else {
        (*stat).mode |= FIO_S_IFREG;
    }
    if ((*fatdir).attr & FAT_ATTR_READONLY) == 0 {
        (*stat).mode |= FIO_S_IWOTH;
    }

    (*stat).size = (*fatdir).size;

    // Created date: day, month, year.
    (*stat).ctime[4] = (*fatdir).cdate[0];
    (*stat).ctime[5] = (*fatdir).cdate[1];
    (*stat).ctime[6] = (*fatdir).cdate[2];
    (*stat).ctime[7] = (*fatdir).cdate[3];
    // Created time: hours, minutes, seconds.
    (*stat).ctime[3] = (*fatdir).ctime[0];
    (*stat).ctime[2] = (*fatdir).ctime[1];
    (*stat).ctime[1] = (*fatdir).ctime[2];

    // Accessed date.
    (*stat).atime[4] = (*fatdir).adate[0];
    (*stat).atime[5] = (*fatdir).adate[1];
    (*stat).atime[6] = (*fatdir).adate[2];
    (*stat).atime[7] = (*fatdir).adate[3];

    // Modified date.
    (*stat).mtime[4] = (*fatdir).mdate[0];
    (*stat).mtime[5] = (*fatdir).mdate[1];
    (*stat).mtime[6] = (*fatdir).mdate[2];
    (*stat).mtime[7] = (*fatdir).mdate[3];
    // Modified time.
    (*stat).mtime[3] = (*fatdir).mtime[0];
    (*stat).mtime[2] = (*fatdir).mtime[1];
    (*stat).mtime[1] = (*fatdir).mtime[2];
}

// --- file slots ---------------------------------------------------------

/// `fs_findFreeFileSlot`.
unsafe fn fs_find_free_file_slot() -> *mut FsRec {
    let recs = core::ptr::addr_of_mut!((*fs_state()).recs[0]);
    let mut i = 0;
    while i < MAX_FILES {
        if (*recs.add(i)).dirent.file_flag < 0 {
            return recs.add(i);
        }
        i += 1;
    }
    core::ptr::null_mut()
}

/// `fs_findFileSlotByCluster`.
unsafe fn fs_find_file_slot_by_cluster(start_cluster: u32) -> *mut FsRec {
    let recs = core::ptr::addr_of_mut!((*fs_state()).recs[0]);
    let mut i = 0;
    while i < MAX_FILES {
        let r = recs.add(i);
        if (*r).dirent.file_flag >= 0 && (*r).dirent.fatdir.start_cluster == start_cluster {
            return r;
        }
        i += 1;
    }
    core::ptr::null_mut()
}

// --- lock ---------------------------------------------------------------

/// `_fs_init_lock`.
unsafe fn fs_init_lock() -> i32 {
    let sp = IopSema {
        attr: 0,
        option: 0,
        initial: 1,
        max: 1,
    };
    let id = CreateSema(&sp as *const IopSema as *const c_void);
    (*fs_state()).lock_sema_id = id;
    if id < 0 {
        -1
    } else {
        0
    }
}

/// `_fs_lock`.
unsafe fn fs_lock() {
    WaitSema((*fs_state()).lock_sema_id);
}

/// `_fs_unlock`.
unsafe fn fs_unlock() {
    SignalSema((*fs_state()).lock_sema_id);
}

/// `fs_reset`: clear every file slot and re-create the lock semaphore.
unsafe fn fs_reset() {
    let st = fs_state();
    let recs = core::ptr::addr_of_mut!((*st).recs[0]);
    let mut i = 0;
    while i < MAX_FILES {
        (*recs.add(i)).dirent.file_flag = -1;
        i += 1;
    }
    if (*st).lock_sema_id >= 0 {
        DeleteSema((*st).lock_sema_id);
    }
    fs_init_lock();
}

// --- device operations --------------------------------------------------

/// `fs_init`.
extern "C" fn fs_init(_driver: *mut IopDevice) -> i32 {
    unsafe {
        let st = fs_state();
        if (*st).inited == 0 {
            fs_reset();
            (*st).inited = 1;
        }
    }
    1
}

/// `fs_open`.
extern "C" fn fs_open(fd: *mut IopFile, name: *const u8, flags: i32, mode: i32) -> i32 {
    let _ = mode;
    unsafe {
        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        // Check that the slot is free.
        let rec = fs_find_free_file_slot();
        if rec.is_null() {
            fs_unlock();
            return -EMFILE;
        }

        // Find the file.
        let mut cluster: u32 = 0;
        let mut ret =
            fat_get_file_start_cluster(fatd, name, &mut cluster, &mut (*rec).dirent.fatdir);
        if ret < 0 && ret != -ENOENT {
            fs_unlock();
            return ret;
        } else {
            // File exists: check whether it is already open.
            let rec2 = fs_find_file_slot_by_cluster((*rec).dirent.fatdir.start_cluster);
            if !rec2.is_null()
                && ((flags & O_WRONLY) != 0 || ((*rec2).mode & O_WRONLY) != 0)
            {
                fs_unlock();
                return -EACCES;
            }
        }

        if (flags & O_WRONLY) != 0 {
            cluster = 0; // always start from root

            let mut escape_not_exist: i8 = 1;
            if (flags & O_CREAT) != 0 {
                escape_not_exist = 0;
            }

            (*rec).sfn_sector = 0;
            (*rec).sfn_offset = 0;
            ret = fat_create_file(
                fatd,
                name,
                0,
                escape_not_exist,
                &mut cluster,
                &mut (*rec).sfn_sector,
                &mut (*rec).sfn_offset,
            );
            if ret < 0 {
                fat_flush_sectors(fatd);
                fs_unlock();
                return ret;
            }
            // The file exists but the flags ask for truncation.
            if ret == EEXIST && (flags & O_TRUNC) != 0 {
                ret = fat_truncate_file(
                    fatd,
                    cluster,
                    (*rec).sfn_sector,
                    (*rec).sfn_offset,
                );
                if ret < 0 {
                    fat_flush_sectors(fatd);
                    fs_unlock();
                    return ret;
                }
            }

            // Find the file again.
            cluster = 0;
            ret = fat_get_file_start_cluster(fatd, name, &mut cluster, &mut (*rec).dirent.fatdir);
        }

        if ret < 0 {
            fs_unlock();
            return ret;
        }

        if ((*rec).dirent.fatdir.attr & FAT_ATTR_DIRECTORY) == FAT_ATTR_DIRECTORY {
            // A directory cannot be opened with open.
            fs_unlock();
            return -EISDIR;
        }

        (*rec).dirent.file_flag = FS_FILE_FLAG_FILE;
        (*rec).mode = flags;
        (*rec).file_pos = 0;
        (*rec).size_change = 0;

        if (flags & O_APPEND) != 0 && (flags & O_WRONLY) != 0 {
            (*rec).file_pos = (*rec).dirent.fatdir.size;
        }

        // Store the slot in the user parameters.
        (*fd).privdata = rec as *mut c_void;

        fs_unlock();
    }
    1
}

/// `fs_close`.
extern "C" fn fs_close(fd: *mut IopFile) -> i32 {
    unsafe {
        let rec = (*fd).privdata as *mut FsRec;
        if rec.is_null() {
            return -EBADF;
        }

        fs_lock();

        if (*rec).dirent.file_flag != FS_FILE_FLAG_FILE {
            fs_unlock();
            return -EISDIR;
        }

        (*rec).dirent.file_flag = -1;
        (*fd).privdata = core::ptr::null_mut();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        if ((*rec).mode & O_WRONLY) != 0 {
            // Update the direntry size and time.
            if (*rec).size_change != 0 {
                fat_update_sfn(
                    fatd,
                    (*rec).dirent.fatdir.size as i32,
                    (*rec).sfn_sector,
                    (*rec).sfn_offset,
                );
            }
            fat_flush_sectors(fatd);
        }

        fs_unlock();
    }
    0
}

/// `fs_lseek`.
extern "C" fn fs_lseek(fd: *mut IopFile, offset: i32, whence: i32) -> i32 {
    unsafe {
        let rec = (*fd).privdata as *mut FsRec;
        if rec.is_null() {
            return -EBADF;
        }

        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        if (*rec).dirent.file_flag != FS_FILE_FLAG_FILE {
            fs_unlock();
            return -EISDIR;
        }

        match whence {
            SEEK_SET => (*rec).file_pos = offset as u32,
            SEEK_CUR => (*rec).file_pos = (*rec).file_pos.wrapping_add(offset as u32),
            SEEK_END => (*rec).file_pos = (*rec).dirent.fatdir.size.wrapping_add(offset as u32),
            _ => {
                fs_unlock();
                return -EPERM;
            }
        }
        if ((*rec).file_pos as i32) < 0 {
            (*rec).file_pos = 0;
        }
        if (*rec).file_pos > (*rec).dirent.fatdir.size {
            (*rec).file_pos = (*rec).dirent.fatdir.size;
        }

        let pos = (*rec).file_pos as i32;
        fs_unlock();
        pos
    }
}

/// `fs_write`.
extern "C" fn fs_write(fd: *mut IopFile, buffer: *const u8, size: i32) -> i32 {
    unsafe {
        let rec = (*fd).privdata as *mut FsRec;
        if rec.is_null() {
            return -EBADF;
        }

        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        if (*rec).dirent.file_flag != FS_FILE_FLAG_FILE {
            fs_unlock();
            return -EISDIR;
        }

        if ((*rec).mode & O_WRONLY) == 0 {
            fs_unlock();
            return -EACCES;
        }

        if size <= 0 {
            fs_unlock();
            return 0;
        }

        let mut update_cluster_indices: i32 = 0;
        let result = fat_write_file(
            fatd,
            &mut (*rec).dirent.fatdir,
            &mut update_cluster_indices,
            (*rec).file_pos,
            buffer as *mut u8,
            size as u32,
        );
        if result > 0 {
            (*rec).file_pos = (*rec).file_pos.wrapping_add(result as u32);
            if (*rec).file_pos > (*rec).dirent.fatdir.size {
                (*rec).dirent.fatdir.size = (*rec).file_pos;
                (*rec).size_change = 1;
                // Update the file cluster indices if new clusters were allocated.
                if update_cluster_indices != 0 {
                    fat_set_fat_dir_chain(fatd, &mut (*rec).dirent.fatdir);
                }
            }
        }

        fs_unlock();
        result
    }
}

/// `fs_read`.
extern "C" fn fs_read(fd: *mut IopFile, buffer: *mut u8, size: i32) -> i32 {
    unsafe {
        let rec = (*fd).privdata as *mut FsRec;
        if rec.is_null() {
            return -EBADF;
        }

        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        if (*rec).dirent.file_flag != FS_FILE_FLAG_FILE {
            fs_unlock();
            return -EISDIR;
        }

        if ((*rec).mode & O_RDONLY) == 0 {
            fs_unlock();
            return -EACCES;
        }

        if size <= 0 {
            fs_unlock();
            return 0;
        }

        let mut size = size as u32;
        if (*rec).file_pos.wrapping_add(size) > (*rec).dirent.fatdir.size {
            size = (*rec).dirent.fatdir.size.wrapping_sub((*rec).file_pos);
        }

        let result = fat_read_file(
            fatd,
            &mut (*rec).dirent.fatdir,
            (*rec).file_pos,
            buffer,
            size,
        );
        if result > 0 {
            (*rec).file_pos = (*rec).file_pos.wrapping_add(result as u32);
        }

        fs_unlock();
        result
    }
}

/// `fs_remove`.
extern "C" fn fs_remove(fd: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        let mut cluster: u32 = 0;
        let mut fatdir: FatDir = core::mem::zeroed();
        let result = fat_get_file_start_cluster(fatd, name, &mut cluster, &mut fatdir);
        if result < 0 {
            fs_unlock();
            return result;
        }

        let rec = fs_find_file_slot_by_cluster(fatdir.start_cluster);

        // An opened file cannot be deleted.
        if !rec.is_null() {
            fs_unlock();
            return -EINVAL;
        }

        let result = fat_delete_file(fatd, name, 0);
        fat_flush_sectors(fatd);

        fs_unlock();
        result
    }
}

/// `fs_mkdir`.
extern "C" fn fs_mkdir(fd: *mut IopFile, name: *const u8, mode: i32) -> i32 {
    let _ = mode;
    unsafe {
        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        let mut sfn_offset: i32 = 0;
        let mut sfn_sector: u32 = 0;
        let mut cluster: u32 = 0;
        let mut ret =
            fat_create_file(fatd, name, 1, 0, &mut cluster, &mut sfn_sector, &mut sfn_offset);

        // A directory with the same name already exists (upstream
        // compares against 2, preserved as-is).
        if ret == 2 {
            ret = -EEXIST;
        }
        fat_flush_sectors(fatd);

        fs_unlock();
        ret
    }
}

/// `fs_rmdir`.
extern "C" fn fs_rmdir(fd: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        let ret = fat_delete_file(fatd, name, 1);
        fat_flush_sectors(fatd);
        fs_unlock();
        ret
    }
}

/// `fs_dopen`.
extern "C" fn fs_dopen(fd: *mut IopFile, name: *const u8) -> i32 {
    unsafe {
        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        let mut name = name;
        let mut is_root = 0;
        if (*name == b'/' && *name.add(1) == 0)
            || (*name == b'/' && *name.add(1) == b'.' && *name.add(2) == 0)
        {
            name = b"/\0".as_ptr();
            is_root = 1;
        }

        let rec = kmalloc(core::mem::size_of::<FsDir>() as u32) as *mut FsDir;
        if rec.is_null() {
            fs_unlock();
            return -ENOMEM;
        }
        core::ptr::write_bytes(rec as *mut u8, 0, core::mem::size_of::<FsDir>());
        (*fd).privdata = rec as *mut c_void;

        (*rec).status = fat_get_first_direntry(
            fatd,
            name,
            &mut (*rec).fatdlist,
            &mut (*rec).dirent.fatdir,
            &mut (*rec).current_fatdir,
        );

        // The root directory may have no entries, nothing else may.
        if (*rec).status == 0 && is_root == 0 {
            (*rec).status = -EFAULT;
        }

        let status = (*rec).status;
        if status < 0 {
            kfree(rec as *mut c_void);
            (*fd).privdata = core::ptr::null_mut();
        }

        fs_unlock();
        status
    }
}

/// `fs_dclose`.
extern "C" fn fs_dclose(fd: *mut IopFile) -> i32 {
    unsafe {
        let rec = (*fd).privdata as *mut FsDir;
        if rec.is_null() {
            return -EBADF;
        }

        fs_lock();
        if (*rec).dirent.file_flag != FS_FILE_FLAG_FOLDER {
            fs_unlock();
            return -ENOTDIR;
        }

        kfree((*fd).privdata);
        (*fd).privdata = core::ptr::null_mut();
        fs_unlock();
    }
    0
}

/// `fs_dread`.
extern "C" fn fs_dread(fd: *mut IopFile, buffer: *mut IoxDirent) -> i32 {
    unsafe {
        let rec = (*fd).privdata as *mut FsDir;
        if rec.is_null() {
            return -EBADF;
        }

        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        if (*rec).dirent.file_flag != FS_FILE_FLAG_FOLDER {
            fs_unlock();
            return -ENOTDIR;
        }

        while (*rec).status > 0
            && (((*rec).current_fatdir.attr & FAT_ATTR_VOLUME_LABEL) != 0
                || ((*rec).current_fatdir.attr & (FAT_ATTR_HIDDEN | FAT_ATTR_SYSTEM))
                    == (FAT_ATTR_HIDDEN | FAT_ATTR_SYSTEM))
        {
            (*rec).status = fat_get_next_direntry(
                fatd,
                &mut (*rec).fatdlist,
                &mut (*rec).current_fatdir,
            );
        }

        let ret = (*rec).status;
        if (*rec).status >= 0 {
            core::ptr::write_bytes(buffer as *mut u8, 0, core::mem::size_of::<IoxDirent>());
            fill_stat(&mut (*buffer).stat, &(*rec).current_fatdir);
            strcpy(
                (*buffer).name.as_mut_ptr(),
                (*rec).current_fatdir.name.as_ptr(),
            );
        }

        if (*rec).status > 0 {
            (*rec).status = fat_get_next_direntry(
                fatd,
                &mut (*rec).fatdlist,
                &mut (*rec).current_fatdir,
            );
        }

        fs_unlock();
        ret
    }
}

/// `fs_getstat`.
extern "C" fn fs_getstat(fd: *mut IopFile, name: *const u8, stat: *mut IoxStat) -> i32 {
    unsafe {
        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        let mut cluster: u32 = 0;
        let mut fatdir: FatDir = core::mem::zeroed();
        let ret = fat_get_file_start_cluster(fatd, name, &mut cluster, &mut fatdir);
        if ret < 0 {
            fs_unlock();
            return ret;
        }

        core::ptr::write_bytes(stat as *mut u8, 0, core::mem::size_of::<IoxStat>());
        fill_stat(stat, &fatdir);

        fs_unlock();
    }
    0
}

/// `fs_ioctl`.
extern "C" fn fs_ioctl(fd: *mut IopFile, cmd: i32, data: *mut c_void) -> i32 {
    unsafe {
        let dirent = (*fd).privdata as *mut FsDirent;
        if dirent.is_null() {
            return -EBADF;
        }

        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        let ret = match cmd {
            USBMASS_IOCTL_RENAME => {
                let r = fat_rename_file(fatd, &mut (*dirent).fatdir, data as *const u8);
                fat_flush_sectors(fatd);
                r
            }
            _ => -EIO,
        };

        fs_unlock();
        ret
    }
}

/// `fs_rename`.
extern "C" fn fs_rename(fd: *mut IopFile, path: *const u8, newpath: *const u8) -> i32 {
    unsafe {
        let dirent = (*fd).privdata as *mut FsDirent;
        if dirent.is_null() {
            return -EBADF;
        }

        fs_lock();

        let fatd = fat_get_data((*fd).unit);
        if fatd.is_null() {
            fs_unlock();
            return -ENODEV;
        }

        // Find the file.
        let mut cluster: u32 = 0;
        let mut fatdir: FatDir = core::mem::zeroed();
        let ret = fat_get_file_start_cluster(fatd, path, &mut cluster, &mut fatdir);
        if ret < 0 && ret != -ENOENT {
            fs_unlock();
            return ret;
        } else {
            // File exists: check whether it is already open.
            let rec = fs_find_file_slot_by_cluster(fatdir.start_cluster);
            if !rec.is_null() {
                fs_unlock();
                return -EACCES;
            }
        }

        let ret = fat_rename_file(fatd, &mut fatdir, newpath);
        fat_flush_sectors(fatd);

        fs_unlock();
        ret
    }
}

// --- iomanX ops table ---------------------------------------------------

extern "C" fn ret_zero_dev(_d: *mut IopDevice) -> i32 {
    0
}

extern "C" fn ret_eio_format(
    _f: *mut IopFile,
    _dev: *const u8,
    _blockdev: *const u8,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}

extern "C" fn ret_eio_chstat(
    _f: *mut IopFile,
    _n: *const u8,
    _s: *mut IoxStat,
    _m: u32,
) -> i32 {
    -EIO
}

extern "C" fn ret_eio_str_str(_f: *mut IopFile, _a: *const u8, _b: *const u8) -> i32 {
    -EIO
}

extern "C" fn ret_eio_str(_f: *mut IopFile, _a: *const u8) -> i32 {
    -EIO
}

extern "C" fn ret_eio_sync(_f: *mut IopFile, _dev: *const u8, _flag: i32) -> i32 {
    -EIO
}

extern "C" fn ret_eio_mount(
    _f: *mut IopFile,
    _fs: *const u8,
    _dev: *const u8,
    _flag: i32,
    _arg: *mut c_void,
    _arglen: i32,
) -> i32 {
    -EIO
}

extern "C" fn ret_eio_lseek64(_f: *mut IopFile, _off: i64, _whence: i32) -> i64 {
    -EIO as i64
}

extern "C" fn ret_eio_devctl(
    _f: *mut IopFile,
    _name: *const u8,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EIO
}

extern "C" fn ret_eio_readlink(_f: *mut IopFile, _p: *const u8, _b: *mut u8, _l: u32) -> i32 {
    -EIO
}

extern "C" fn ret_eio_ioctl2(
    _f: *mut IopFile,
    _cmd: i32,
    _arg: *mut c_void,
    _arglen: u32,
    _buf: *mut c_void,
    _buflen: u32,
) -> i32 {
    -EIO
}

/// iomanX callback table (upstream `fs_functarray`, IEEE1394_disk build).
static FS_OPS: IopDeviceOpsX = IopDeviceOpsX {
    init: fs_init,
    deinit: ret_zero_dev,
    format: ret_eio_format,
    open: fs_open,
    close: fs_close,
    read: fs_read,
    write: fs_write,
    lseek: fs_lseek,
    ioctl: fs_ioctl,
    remove: fs_remove,
    mkdir: fs_mkdir,
    rmdir: fs_rmdir,
    dopen: fs_dopen,
    dclose: fs_dclose,
    dread: fs_dread,
    getstat: fs_getstat,
    chstat: ret_eio_chstat,
    rename: fs_rename,
    chdir: ret_eio_str,
    sync: ret_eio_sync,
    mount: ret_eio_mount,
    umount: ret_eio_str,
    lseek64: ret_eio_lseek64,
    devctl: ret_eio_devctl,
    symlink: ret_eio_str_str,
    readlink: ret_eio_readlink,
    ioctl2: ret_eio_ioctl2,
};

static mut FS_DEVICE: IopDevice = IopDevice {
    name: core::ptr::null(),
    device_type: 0,
    version: 0,
    desc: core::ptr::null(),
    ops: core::ptr::null(),
};

/// `InitFS`: register the filesystem device under `name` (upstream
/// `"sd"` for IEEE1394_disk), with `desc` as its description.
pub unsafe fn init_fs(name: *const u8, desc: *const u8) -> i32 {
    let device = core::hint::black_box(core::ptr::addr_of_mut!(FS_DEVICE));
    (*device).name = name;
    (*device).device_type = IOP_DT_FS | IOP_DT_FSEXT;
    (*device).version = 2;
    (*device).desc = desc;
    // Extended table behind the plain ops pointer: iomanX reads all
    // 27 slots because IOP_DT_FSEXT is set (see IopDeviceOpsX).
    (*device).ops = core::ptr::addr_of!(FS_OPS) as *const IopDeviceOps;

    DelDrv(name);
    if AddDrv(device as *const c_void) == 0 {
        0
    } else {
        -1
    }
}
