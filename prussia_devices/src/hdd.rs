//! HDD library client (ps2sdk `libhdd`, AFL 2.0): APA partition
//! management over the fileXio client (`hdd0:`/`pfs:` devices).
//! Requires the IOP HDD stack (DEV9/ATA + APA + PFS modules) to
//! be loaded and a DEV9 HDD present; without it, binding or the
//! status devctl fails with a typed error.
//!
//! The `hddCheckPresent`/`hddCheckFormatted` quirks of upstream
//! (status devctl thresholds) and the partition-size ladder of
//! `hddMakeFilesystem`/`hddExpandFilesystem` are ported as-is;
//! info is cached lazily exactly like libhdd's globals.

use prussia_fileio::filexio::{FileXio, IoxDirent};

use prussia_sif::{Result, SifError};

/// `HDIOC_STATUS` devctl.
pub const HDIOC_STATUS: i32 = 0x4807;
/// `HDIOC_TOTALSECTOR` devctl.
pub const HDIOC_TOTALSECTOR: i32 = 0x4802;
/// `HDIOC_MAXSECTOR` devctl.
pub const HDIOC_MAXSECTOR: i32 = 0x4801;
/// `HDIOC_FREESECTOR` devctl.
pub const HDIOC_FREESECTOR: i32 = 0x480A;
/// `PDIOC_ZONEFREE` devctl (PFS).
pub const PDIOC_ZONEFREE: i32 = 0x5002;
/// `PDIOC_ZONESZ` devctl (PFS).
pub const PDIOC_ZONESZ: i32 = 0x5001;
/// `HIOCADDSUB` ioctl2.
pub const HIOCADDSUB: i32 = 0x6801;
/// `HIOCGETSIZE` ioctl2.
pub const HIOCGETSIZE: i32 = 0x6833;

/// APA partition type: empty (`APA_TYPE_FREE`/`FS_TYPE_EMPTY`).
pub const FS_TYPE_EMPTY: u32 = 0x0000;
/// APA partition type: PFS filesystem.
pub const FS_TYPE_PFS: u32 = 0x0100;
/// Partition attribute: sub-partition (`APA_FLAG_SUB`).
pub const ATTR_SUB_PARTITION: u32 = 0x0001;

/// Filesystem group: system (`__`-prefixed partitions).
pub const FS_GROUP_SYSTEM: i32 = 0x00;
/// Filesystem group: common (`+`-prefixed partitions).
pub const FS_GROUP_COMMON: i32 = 0x01;
/// Filesystem group: application partitions.
pub const FS_GROUP_APPLICATION: i32 = 0x02;

/// `t_hddFilesystem` (libhdd.h): one APA filesystem entry.
#[derive(Clone, Copy, Debug)]
pub struct Filesystem {
    /// Filesystem name (32 bytes).
    pub name: [u8; 32],
    /// Filename usable with mount/open (`hdd0:<partition>`).
    pub filename: [u8; 40],
    /// Total filesystem size in megabytes.
    pub size_mb: u32,
    /// 1 when formatted (PFS mountable), else 0.
    pub formatted: i32,
    /// Reported free space in megabytes.
    pub free_space_mb: u32,
    /// Filesystem group (`FS_GROUP_*`).
    pub group: i32,
}

impl Default for Filesystem {
    fn default() -> Self {
        let mut v = core::mem::MaybeUninit::<Filesystem>::uninit();
        unsafe {
            core::ptr::write_bytes(v.as_mut_ptr() as *mut u8, 0, core::mem::size_of::<Filesystem>());
            v.assume_init()
        }
    }
}

impl Filesystem {
    /// Filesystem name as a string slice.
    pub fn name_str(&self) -> &str {
        let end = self.name.iter().position(|&b| b == 0).unwrap_or(32);
        core::str::from_utf8(&self.name[..end]).unwrap_or("")
    }

    /// Mount filename as a string slice.
    pub fn filename_str(&self) -> &str {
        let end = self.filename.iter().position(|&b| b == 0).unwrap_or(40);
        core::str::from_utf8(&self.filename[..end]).unwrap_or("")
    }
}

/// `t_hddInfo` (libhdd.h): whole-drive summary.
#[derive(Clone, Copy, Default, Debug)]
pub struct HddInfo {
    /// Total HDD size in megabytes.
    pub size_mb: u32,
    /// Free space in megabytes.
    pub free_mb: u32,
    /// Maximum single-partition size in megabytes.
    pub max_partition_mb: u32,
}

const SIZES_STR: [&str; 9] = [
    "128M", "256M", "512M", "1G", "2G", "4G", "8G", "16G", "32G",
];
const SIZES_MB: [i32; 9] = [128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768];
const PFS_ZONE_SIZE: u32 = 8192;

const EACCES: i32 = 13;
const EINVAL: i32 = 22;
const EFBIG: i32 = 27;
const ENOSPC: i32 = 28;

fn copy_str(dst: &mut [u8], src: &str) {
    let n = core::cmp::min(src.len(), dst.len() - 1);
    dst[..n].copy_from_slice(&src.as_bytes()[..n]);
    dst[n] = 0;
}

/// HDD client over the fileXio server.
pub struct Hdd {
    fx: FileXio,
    status_current: bool,
    size_mb: u32,
    free_mb: u32,
    max_partition_mb: u32,
}

impl Hdd {
    /// Bind the fileXio server (no HDD state fetched yet).
    pub fn init() -> Result<Self> {
        Ok(Self {
            fx: FileXio::init()?,
            status_current: false,
            size_mb: 0,
            free_mb: 0,
            max_partition_mb: 0,
        })
    }

    fn update_info(&mut self) -> Result<()> {
        let total = self.fx.devctl("hdd0:", HDIOC_TOTALSECTOR, &[], &mut [])?;
        self.size_mb = (total as u32) / 2048;
        let hdd_fd = self.fx.dopen("hdd0:")?;
        if hdd_fd < 0 {
            return Ok(());
        }
        let mut used: u32 = 0;
        let mut ent = IoxDirent::default();
        let mut rv = self.fx.dread(hdd_fd, &mut ent)?;
        while rv > 0 {
            if ent.stat.mode != FS_TYPE_EMPTY {
                used += ent.stat.size / 2048;
            }
            rv = self.fx.dread(hdd_fd, &mut ent)?;
        }
        let _ = self.fx.dclose(hdd_fd);
        self.free_mb = self.size_mb.wrapping_sub(used);
        let max = self.fx.devctl("hdd0:", HDIOC_MAXSECTOR, &[], &mut [])?;
        self.max_partition_mb = (max as u32) / 2048;
        self.status_current = true;
        Ok(())
    }

    fn ensure_info(&mut self) -> Result<()> {
        if !self.status_current {
            self.update_info()?;
        }
        Ok(())
    }

    /// Whether an HDD is present (`hddCheckPresent` semantics:
    /// status devctl result >= 3 or < 0 means absent).
    pub fn check_present(&mut self) -> Result<bool> {
        self.ensure_info()?;
        let rv = self.fx.devctl("hdd0:", HDIOC_STATUS, &[], &mut [])?;
        Ok(!(rv >= 3 || rv < 0))
    }

    /// Whether the HDD is formatted (`hddCheckFormatted`
    /// semantics: status devctl result >= 1 or < 0 means not).
    pub fn check_formatted(&mut self) -> Result<bool> {
        self.ensure_info()?;
        let rv = self.fx.devctl("hdd0:", HDIOC_STATUS, &[], &mut [])?;
        Ok(!(rv >= 1 || rv < 0))
    }

    /// Whole-drive summary (`hddGetInfo`), refreshing the cache.
    pub fn info(&mut self) -> Result<HddInfo> {
        self.update_info()?;
        Ok(HddInfo {
            size_mb: self.size_mb,
            free_mb: self.free_mb,
            max_partition_mb: self.max_partition_mb,
        })
    }

    /// Format the whole HDD (APA) and the four system PFS
    /// partitions (`hddFormat`). Destructive.
    pub fn format(&mut self) -> Result<()> {
        self.ensure_info()?;
        let mut rv = self.fx.format("hdd0:", None, &[])?;
        if rv < 0 {
            return Err(SifError(rv));
        }
        const PARTS: [&str; 4] = ["hdd0:__net", "hdd0:__system", "hdd0:__sysconf", "hdd0:__common"];
        let arg = PFS_ZONE_SIZE.to_ne_bytes();
        for part in PARTS {
            rv = self.fx.format("pfs:", Some(part), &arg)?;
            if rv < 0 {
                return Err(SifError(rv));
            }
        }
        self.update_info()?;
        Ok(())
    }

    /// Enumerate filesystems (`hddGetFilesystemList`): main,
    /// non-empty, non-system partitions that open successfully,
    /// with sizes and PFS free space. Returns the entry count.
    pub fn get_filesystem_list(&mut self, out: &mut [Filesystem]) -> Result<usize> {
        self.ensure_info()?;
        let hdd_fd = self.fx.dopen("hdd0:")?;
        if hdd_fd < 0 {
            return Err(SifError(hdd_fd));
        }
        let mut count = 0usize;
        let mut ent = IoxDirent::default();
        let mut rv = self.fx.dread(hdd_fd, &mut ent)?;
        while rv > 0 && count < out.len() {
            let name = ent.name_str();
            if (ent.stat.attr & ATTR_SUB_PARTITION) != 0 || ent.stat.mode == FS_TYPE_EMPTY {
                rv = self.fx.dread(hdd_fd, &mut ent)?;
                continue;
            }
            let (group, display_name): (i32, &str) = if name.starts_with("__") {
                (FS_GROUP_SYSTEM, &name[2..])
            } else if name.starts_with('+') {
                (FS_GROUP_COMMON, &name[1..])
            } else {
                (FS_GROUP_APPLICATION, name)
            };
            // Upstream omits system partitions from the list.
            if group == FS_GROUP_SYSTEM {
                rv = self.fx.dread(hdd_fd, &mut ent)?;
                continue;
            }
            let mut fs = Filesystem::default();
            fs.group = group;
            copy_str(&mut fs.name, display_name);
            // snprintf(filename, "hdd0:%.34s", name)
            fs.filename = format_filename(name);
            let part_fd = self.fx.open(fs.filename_str(), prussia_fileio::O_RDONLY, 0)?;
            if part_fd < 0 {
                rv = self.fx.dread(hdd_fd, &mut ent)?;
                continue;
            }
            let mut size: u32 = 0;
            for i in 0..=ent.stat.private_0 {
                let arg = i.to_ne_bytes();
                let rv2 = self.fx.ioctl2(part_fd, HIOCGETSIZE, &arg, &mut [])?;
                if rv2 > 0 {
                    size += (rv2 as u32) / 2048;
                }
            }
            let _ = self.fx.close(part_fd);
            fs.size_mb = size;
            if ent.stat.mode == FS_TYPE_PFS {
                let mnt = self.fx.mount("pfs0:", fs.filename_str(), prussia_fileio::filexio::MOUNT_RDONLY)?;
                if mnt == 0 {
                    let zone_free = self.fx.devctl("pfs0:", PDIOC_ZONEFREE, &[], &mut [])?;
                    let zone_size = self.fx.devctl("pfs0:", PDIOC_ZONESZ, &[], &mut [])?;
                    fs.free_space_mb = (((zone_free as u64) * (zone_size as u64)) / 1024 / 1024) as u32;
                    fs.formatted = 1;
                    let _ = self.fx.umount("pfs0:");
                }
            }
            out[count] = fs;
            count += 1;
            rv = self.fx.dread(hdd_fd, &mut ent)?;
        }
        let _ = self.fx.dclose(hdd_fd);
        Ok(count)
    }

    fn size_index_for(&self, max_partition_mb: u32, size_mb: i32) -> (i32, i32) {
        let mut max_index: i32 = 8;
        while max_index > 0 && SIZES_MB[max_index as usize] > max_partition_mb as i32 {
            max_index -= 1;
        }
        let mut use_index = max_index;
        while SIZES_MB[use_index as usize] > size_mb {
            use_index -= 1;
        }
        (max_index, use_index)
    }

    /// Allocate sub-partitions on `part_fd` until `left` MB are
    /// placed or sizes run out; returns remaining MB. Port of
    /// the shared loop in make/expand filesystem.
    fn alloc_subs(&mut self, part_fd: i32, mut left: i32, mut max_index: i32, mut use_index: i32) -> i32 {
        let mut part_size = SIZES_MB[use_index as usize];
        while left > 0 {
            if left < part_size {
                while SIZES_MB[use_index as usize] > left {
                    use_index -= 1;
                }
                part_size = SIZES_MB[use_index as usize];
                max_index = use_index;
            }
            let size_str = SIZES_STR[use_index as usize];
            let mut arg = [0u8; 8];
            arg[..size_str.len()].copy_from_slice(size_str.as_bytes());
            let arglen = size_str.len() + 1;
            let ret = match self.fx.ioctl2(part_fd, HIOCADDSUB, &arg[..arglen], &mut []) {
                Ok(v) => v,
                Err(_) => break,
            };
            if ret == -ENOSPC {
                use_index -= 1;
                if use_index < 0 {
                    break;
                }
                part_size = SIZES_MB[use_index as usize];
                max_index = use_index;
                continue;
            } else if ret == -EFBIG {
                break;
            } else if ret < 0 {
                break;
            }
            left -= SIZES_MB[use_index as usize];
        }
        let _ = max_index;
        left
    }

    /// Create a PFS filesystem partition (`hddMakeFilesystem`);
    /// returns the megabytes actually allocated.
    pub fn make_filesystem(&mut self, size_mb: i32, name: &str, group: i32) -> Result<i32> {
        self.ensure_info()?;
        if size_mb <= 0 || size_mb % 128 != 0 {
            return Err(SifError(-EINVAL));
        }
        let fs_name = match group {
            FS_GROUP_SYSTEM => {
                let mut s = [0u8; 256];
                s[..2].copy_from_slice(b"__");
                let n = core::cmp::min(name.len(), 253);
                s[2..2 + n].copy_from_slice(&name.as_bytes()[..n]);
                s
            }
            FS_GROUP_COMMON => {
                let mut s = [0u8; 256];
                s[0] = b'+';
                let n = core::cmp::min(name.len(), 254);
                s[1..1 + n].copy_from_slice(&name.as_bytes()[..n]);
                s
            }
            _ => {
                let mut s = [0u8; 256];
                let n = core::cmp::min(name.len(), 255);
                s[..n].copy_from_slice(&name.as_bytes()[..n]);
                s
            }
        };
        let fs_name_str = core::str::from_utf8(&fs_name).unwrap_or("").trim_end_matches('\0');
        let mut open_buf = [0u8; 256];
        let open_len = build_str(&mut open_buf, &["hdd0:", fs_name_str]);
        let open_string = core::str::from_utf8(&open_buf[..open_len]).unwrap_or("");
        // Already exists?
        let probe = self.fx.open(open_string, prussia_fileio::O_RDONLY, 0)?;
        if probe > 0 || probe == -EACCES {
            if probe > 0 {
                let _ = self.fx.close(probe);
            }
            return Err(SifError(-1));
        }
        let (mut max_index, mut use_index) = self.size_index_for(self.max_partition_mb, size_mb);
        let mut part_size = SIZES_MB[use_index as usize];
        let mut part_fd = -1;
        let mut left = size_mb;
        while use_index >= 0 {
            part_size = SIZES_MB[use_index as usize];
            let mut create_buf = [0u8; 256];
            let create_len = build_str(&mut create_buf, &["hdd0:", fs_name_str, ",,,", SIZES_STR[use_index as usize], ",PFS"]);
            let create = core::str::from_utf8(&create_buf[..create_len]).unwrap_or("");
            match self.fx.open(create, prussia_fileio::O_RDWR | prussia_fileio::O_CREAT, 0) {
                Ok(fd) if fd >= 0 => {
                    part_fd = fd;
                    break;
                }
                Ok(fd) if fd == -ENOSPC => {
                    use_index -= 1;
                }
                Ok(fd) => return Err(SifError(fd)),
                Err(e) => return Err(e),
            }
        }
        if use_index < 0 || part_fd < 0 {
            return Err(SifError(-ENOSPC));
        }
        left -= part_size;
        left = self.alloc_subs(part_fd, left, max_index, use_index);
        let _ = self.fx.close(part_fd);
        let arg = PFS_ZONE_SIZE.to_ne_bytes();
        let rv = self.fx.format("pfs:", Some(open_string), &arg)?;
        if rv < 0 {
            return Err(SifError(rv));
        }
        self.update_info()?;
        let _ = max_index;
        Ok(size_mb - left)
    }

    /// Remove a filesystem (`hddRemoveFilesystem`).
    pub fn remove_filesystem(&mut self, fs: &Filesystem) -> Result<i32> {
        self.ensure_info()?;
        let rv = self.fx.remove(fs.filename_str())?;
        self.update_info()?;
        Ok(rv)
    }

    /// Grow a filesystem by allocation of sub-partitions
    /// (`hddExpandFilesystem`); returns MB actually added.
    pub fn expand_filesystem(&mut self, fs: &Filesystem, extra_mb: i32) -> Result<i32> {
        self.ensure_info()?;
        if extra_mb <= 0 || extra_mb % 128 != 0 {
            return Err(SifError(-EINVAL));
        }
        let (max_index, use_index) = self.size_index_for(self.max_partition_mb, extra_mb);
        let part_fd = self.fx.open(fs.filename_str(), prussia_fileio::O_RDWR, 0)?;
        if part_fd < 0 {
            return Err(SifError(part_fd));
        }
        let left = self.alloc_subs(part_fd, extra_mb, max_index, use_index);
        let _ = self.fx.close(part_fd);
        self.update_info()?;
        Ok(extra_mb - left)
    }
}

fn build_str(dst: &mut [u8], parts: &[&str]) -> usize {
    let mut len = 0usize;
    for part in parts {
        let n = core::cmp::min(part.len(), dst.len() - len);
        dst[len..len + n].copy_from_slice(&part.as_bytes()[..n]);
        len += n;
    }
    len
}

fn format_filename(name: &str) -> [u8; 40] {
    // "hdd0:%.34s" into a 40-byte field.
    let mut out = [0u8; 40];
    out[..5].copy_from_slice(b"hdd0:");
    let n = core::cmp::min(name.len(), 34);
    out[5..5 + n].copy_from_slice(&name.as_bytes()[..n]);
    out
}
