//! FAT helper structures (`fat.h`).

/// FAT12 marker.
pub const FAT12: u8 = 0x0C;
/// FAT16 marker.
pub const FAT16: u8 = 0x10;
/// FAT32 marker.
pub const FAT32: u8 = 0x20;

/// Maximum long file name length.
pub const FAT_MAX_PATH: u32 = 260;

/// BIOS parameter block of a FAT12/FAT16 boot sector (`fat_raw_bpb`).
#[repr(C)]
pub struct FatRawBpb {
    pub jump: [u8; 3],
    pub oem: [u8; 8],
    pub sector_size: [u8; 2],
    pub cluster_size: u8,
    pub res_sectors: [u8; 2],
    pub fat_count: u8,
    pub root_size: [u8; 2],
    pub sector_count_o: [u8; 2],
    pub media_desc: u8,
    pub fat_size: [u8; 2],
    pub track_size: [u8; 2],
    pub head_count: [u8; 2],
    pub hidden_count_l: [u8; 2],
    pub hidden_count_h: [u8; 2],
    pub sector_count: [u8; 4],
    pub drive_number: u8,
    pub reserved: u8,
    pub signature: u8,
    pub serial_number: [u8; 4],
    pub volume_label: [u8; 11],
    pub fat_id: [u8; 8],
}

/// BIOS parameter block of a FAT32 boot sector (`fat32_raw_bpb`).
#[repr(C)]
pub struct Fat32RawBpb {
    pub jump: [u8; 3],
    pub oem: [u8; 8],
    pub sector_size: [u8; 2],
    pub cluster_size: u8,
    pub res_sectors: [u8; 2],
    pub fat_count: u8,
    pub root_size: [u8; 2],
    pub sector_count_o: [u8; 2],
    pub media_desc: u8,
    pub fat_size: [u8; 2],
    pub track_size: [u8; 2],
    pub head_count: [u8; 2],
    pub hidden_count_l: [u8; 2],
    pub hidden_count_h: [u8; 2],
    pub sector_count: [u8; 4],
    pub fat_size32: [u8; 4],
    pub fat_status: [u8; 2],
    pub revision: [u8; 2],
    pub root_dir_cluster: [u8; 4],
    pub fs_info_sector: [u8; 2],
    pub boot_sector_copy: [u8; 2],
    pub reserved1: [u8; 12],
    pub pdn: u8,
    pub reserved2: u8,
    pub signature: u8,
    pub serial_number: [u8; 4],
    pub volume_label: [u8; 11],
    pub fat_id: [u8; 8],
    pub machine_code: [u8; 8],
    pub boot_signature: [u8; 2],
}

/// Short-file-name directory entry (`fat_direntry_sfn`).
#[derive(Clone, Copy)]
#[repr(C)]
pub struct FatDirentrySfn {
    pub name: [u8; 8],
    pub ext: [u8; 3],
    pub attr: u8,
    pub reserved_nt: u8,
    pub seconds: u8,
    pub time_create: [u8; 2],
    pub date_create: [u8; 2],
    pub date_access: [u8; 2],
    pub cluster_h: [u8; 2],
    pub time_write: [u8; 2],
    pub date_write: [u8; 2],
    pub cluster_l: [u8; 2],
    pub size: [u8; 4],
}

/// Long-file-name directory entry (`fat_direntry_lfn`).
#[derive(Clone, Copy)]
#[repr(C)]
pub struct FatDirentryLfn {
    pub entry_seq: u8,
    pub name1: [u8; 10],
    pub rshv: u8,
    pub reserved1: u8,
    pub checksum: u8,
    pub name2: [u8; 12],
    pub reserved2: [u8; 2],
    pub name3: [u8; 4],
}

/// Directory entry union (`fat_direntry`, 32 bytes).
#[repr(C)]
pub union FatDirentry {
    pub sfn: FatDirentrySfn,
    pub lfn: FatDirentryLfn,
}

/// Decoded directory entry (`fat_direntry_summary`).
#[repr(C)]
pub struct FatDirentrySummary {
    pub attr: u8,
    pub name: [u8; FAT_MAX_NAME],
    pub sname: [u8; 13],
    pub size: u32,
    pub cluster: u32,
}

/// Maximum name length (`FAT_MAX_NAME` in `fat_driver.h`).
pub const FAT_MAX_NAME: usize = 256;

const _: () = assert!(core::mem::size_of::<FatDirentry>() == 32);
const _: () = assert!(core::mem::size_of::<FatRawBpb>() == 62);
const _: () = assert!(core::mem::size_of::<Fat32RawBpb>() == 100);
