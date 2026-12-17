//! DEV5 SPEED and FPGA register layouts (`xatapi.c`).
//!
//! The C code casts fixed MMIO addresses to structs of `vu16` fields.
//! Here the structs keep the same layout with plain `u16` fields, and
//! every access goes through the `srd!`/`swr!`/`frd!`/`fwr!` macros
//! (defined in the crate root), which use `read_volatile`/
//! `write_volatile` on `addr_of!` of the field. Volatile access is
//! required: the ATA busy loops would otherwise be optimized away.

/// SPEED registers at `0xBF410000` (`struct dev5_speed_regs_`).
#[repr(C)]
pub struct Dev5SpeedRegs {
    pub unv00: u16,
    pub r_spd_rev_1: u16,
    pub r_spd_rev_3: u16,
    pub unv06: u16,
    pub unv08: u16,
    pub unv0a: u16,
    pub unv0c: u16,
    pub r_spd_rev_8: u16,
    pub unv10: u16,
    pub unv12: u16,
    pub unv14: u16,
    pub unv16: u16,
    pub unv18: u16,
    pub unv1a: u16,
    pub unv1c: u16,
    pub unv1e: u16,
    pub unv20: u16,
    pub unv22: u16,
    pub r_spd_dma_ctrl: u16,
    pub unv26: u16,
    pub r_spd_intr_stat: u16,
    pub r_spd_intr_mask: u16,
    pub unv2c: u16,
    pub r_spd_pio_data: u16,
    pub unv30: u16,
    pub r_spd_xfr_ctrl: u16,
    pub unv34: u16,
    pub m_spd_unk36: u16,
    pub r_spd_dbuf_stat: u16,
    pub unv3a: u16,
    pub unv3c: u16,
    pub unv3e: u16,
    pub r_spd_ata_data: u16,
    pub r_spd_ata_error: u16,
    pub r_spd_ata_nsector: u16,
    pub r_spd_ata_sector: u16,
    pub r_spd_ata_lcyl: u16,
    pub r_spd_ata_hcyl: u16,
    pub r_spd_ata_select: u16,
    pub r_spd_ata_status: u16,
    pub unv50: u16,
    pub unv52: u16,
    pub unv54: u16,
    pub unv56: u16,
    pub unv58: u16,
    pub unv5a: u16,
    pub r_spd_ata_control: u16,
    pub unv5e: u16,
    pub unv60: u16,
    pub unv62: u16,
    pub r_spd_if_ctrl: u16,
    pub unv66: u16,
    pub unv68: u16,
    pub unv6a: u16,
    pub unv6c: u16,
    pub unv6e: u16,
    pub r_spd_pio_mode: u16,
    pub r_spd_mwdma_mode: u16,
    pub r_spd_udma_mode: u16,
}

/// `USE_DEV5_SPEED_REGS()` base address.
pub const DEV5_SPEED_REGS: *mut Dev5SpeedRegs = 0xBF41_0000 as *mut Dev5SpeedRegs;

/// FPGA registers at `0xBF414000` (`struct dev5_fpga_regs_`).
#[repr(C)]
pub struct Dev5FpgaRegs {
    pub r_fpga_layer1: u16,
    pub r_fpga_xfrdir: u16,
    pub r_fpga_xfren: u16,
    pub r_fpga_layer2: u16,
    pub r_fpga_sl3bufe: u16,
    pub r_fpga_sl3bufd: u16,
    pub unv0c: u16,
    pub unv0e: u16,
    pub unv10: u16,
    pub r_fpga_exbufd: u16,
    pub r_fpga_exbufe: u16,
    pub unv16: u16,
    pub unv18: u16,
    pub unv1a: u16,
    pub unv1c: u16,
    pub unv1e: u16,
    pub unv20: u16,
    pub unv22: u16,
    pub unv24: u16,
    pub unv26: u16,
    pub unv28: u16,
    pub unv2a: u16,
    pub unv2c: u16,
    pub unv2e: u16,
    pub r_fpga_unk30: u16,
    pub r_fpga_spckmode: u16,
    pub r_fpga_spckcnt: u16,
    pub unvpad: [u16; 2013],
    pub r_fpga_revision: u16,
}

/// `USE_DEV5_FPGA_REGS()` base address.
pub const DEV5_FPGA_REGS: *mut Dev5FpgaRegs = 0xBF41_4000 as *mut Dev5FpgaRegs;

/// DEV9 power register (`g_dev9_reg_power`, `0xBF80146C`).
pub const DEV9_REG_POWER: *mut u16 = 0xBF80_146C as *mut u16;
/// DEV9 register `0xBF801460` (`g_dev9_reg_1460`).
pub const DEV9_REG_1460: *mut u16 = 0xBF80_1460 as *mut u16;
