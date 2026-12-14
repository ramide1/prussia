//! "Blink" IOP module: on load, DMAs a magic marker word to EE RAM at
//! `0x1800000`, waits for the transfer to complete, and stays resident.
//! The EE-side sample (`iop_blink_sample`) verifies the marker landed.

#![no_std]
#![no_main]

extern crate panic_halt;

use prussia_iop_rt::imports::{sceSifDmaStat, sceSifSetDma, SifDmaTransfer};
use prussia_iop_rt::{irx_id, MODULE_RESIDENT_END};

irx_id!("PrussiaBlink", 1, 1);

/// EE RAM address the marker is DMA'd to (read back uncached by the EE).
const EE_MARKER_DEST: *mut u8 = 0x0180_0000 as *mut u8;
/// Marker value written on module load.
const MARKER: u32 = 0xB1B1_B1B1;

static mut MARKER_WORD: u32 = MARKER;

fn dma_marker(value: u32) {
    unsafe {
        let word = core::hint::black_box(&raw mut MARKER_WORD);
        *word = value;
        let dmat = SifDmaTransfer {
            src: word as *mut u8,
            dest: EE_MARKER_DEST,
            size: 4,
            attr: 0,
        };
        let mut qid = sceSifSetDma(&dmat, 1);
        while qid == 0 {
            qid = sceSifSetDma(&dmat, 1);
        }
        while sceSifDmaStat(qid) >= 0 {}
    }
}

#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    dma_marker(MARKER);
    MODULE_RESIDENT_END
}
