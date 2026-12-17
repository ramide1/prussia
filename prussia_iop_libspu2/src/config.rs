//! SPU2 IOP configuration (`config.c`): the register tables applied at
//! cold, typical, hot and pre-compatibility initialization.

use crate::regs::{or32, w16, w32};

/// `_spu2_config_iop`: base addresses and IOP-side SPU2 wiring.
pub unsafe fn spu2_config_iop() {
    w32(0xBF80_1404, 0xBF90_0000);
    w32(0xBF80_140C, 0xBF90_0800);
    or32(0xBF80_10F0, 0x80000);
    or32(0xBF80_1570, 8);
    w32(0xBF80_1014, 0x200B_31E1);
    w32(0xBF80_1414, 0x200B_31E1);
}

/// `_spu2_config_SPDIF`.
unsafe fn spu2_config_spdif(flag: i32) {
    w16(0xBF90_07C6, 2304);
    w16(0xBF90_07C8, 512);
    if flag != 0 {
        w16(0xBF90_07C8, 0);
    }
    w16(0xBF90_07CA, 8);
}

/// `_spu2_config_initialize`.
pub unsafe fn spu2_config_initialize() {
    spu2_config_iop();
    spu2_config_spdif(0);
}

/// `_spu2_config_initialize_typically`.
pub unsafe fn spu2_config_initialize_typically() {
    w16(0xBF90_07C0, 0xC032);
    w16(0xBF90_019A, 0xC000);
    w16(0xBF90_059A, 0xC001);
    w16(0xBF90_0188, 0xFFFF);
    w16(0xBF90_018A, 0xFF);
    w16(0xBF90_0190, 0xFFFF);
    w16(0xBF90_0192, 0xFF);
    w16(0xBF90_018C, 0xFFFF);
    w16(0xBF90_018E, 0xFF);
    w16(0xBF90_0194, 0xFFFF);
    w16(0xBF90_0196, 0xFF);
    w16(0xBF90_0588, 0xFFFF);
    w16(0xBF90_058A, 0xFF);
    w16(0xBF90_0590, 0xFFFF);
    w16(0xBF90_0592, 0xFF);
    w16(0xBF90_058C, 0xFFFF);
    w16(0xBF90_058E, 0xFF);
    w16(0xBF90_0594, 0xFFFF);
    w16(0xBF90_0596, 0xFF);
    w16(0xBF90_0198, 0xFFF);
    w16(0xBF90_0598, 0xFFF);
    w16(0xBF90_0760, 0);
    w16(0xBF90_0762, 0);
    w16(0xBF90_0788, 0);
    w16(0xBF90_078A, 0);
    w16(0xBF90_0764, 0);
    w16(0xBF90_0766, 0);
    w16(0xBF90_078C, 0);
    w16(0xBF90_078E, 0);
    w16(0xBF90_0768, 0);
    w16(0xBF90_076A, 0);
    w16(0xBF90_0790, 0x7FFF);
    w16(0xBF90_0792, 0x7FFF);
    w16(0xBF90_076C, 0);
    w16(0xBF90_076E, 0);
    w16(0xBF90_0794, 0);
    w16(0xBF90_0796, 0);
    w16(0xBF90_033C, 0xE);
    w16(0xBF90_073C, 0xF);
}

/// `_spu2_config_initialize_hot`.
pub unsafe fn spu2_config_initialize_hot() {
    w16(0xBF90_07C0, 0xC032);
    w16(0xBF90_019A, 0xC080);
    w16(0xBF90_059A, 0xC081);
    w16(0xBF90_0188, 0xFFFF);
    w16(0xBF90_018A, 0xFF);
    w16(0xBF90_0190, 0xFFFF);
    w16(0xBF90_0192, 0xFF);
    w16(0xBF90_018C, 0xFFFF);
    w16(0xBF90_018E, 0xFF);
    w16(0xBF90_0194, 0xFFFF);
    w16(0xBF90_0196, 0xFF);
    w16(0xBF90_0588, 0xFFFF);
    w16(0xBF90_058A, 0xFF);
    w16(0xBF90_0590, 0xFFFF);
    w16(0xBF90_0592, 0xFF);
    w16(0xBF90_058C, 0xFFFF);
    w16(0xBF90_058E, 0xFF);
    w16(0xBF90_0594, 0xFFFF);
    w16(0xBF90_0596, 0xFF);
    w16(0xBF90_0198, 0xFFF);
    w16(0xBF90_0598, 0xFFF);
    w16(0xBF90_0768, 0);
    w16(0xBF90_076A, 0);
    w16(0xBF90_0790, 0x7FFF);
    w16(0xBF90_0792, 0x7FFF);
    w16(0xBF90_076C, 0);
    w16(0xBF90_076E, 0);
    w16(0xBF90_0794, 0);
    w16(0xBF90_0796, 0);
}

/// `_spu2_config_before_compatible`.
pub unsafe fn spu2_config_before_compatible() {
    w16(0xBF90_07C0, 0xC032);
    w16(0xBF90_0188, 0xFFFF);
    w16(0xBF90_018A, 0xFF);
    w16(0xBF90_0190, 0xFFFF);
    w16(0xBF90_0192, 0xFF);
    w16(0xBF90_018C, 0xFFFF);
    w16(0xBF90_018E, 0xFF);
    w16(0xBF90_0194, 0xFFFF);
    w16(0xBF90_0196, 0xFF);
    w16(0xBF90_0198, 0xFFF);
    w16(0xBF90_033C, 3);
    spu2_config_spdif(1);
}
