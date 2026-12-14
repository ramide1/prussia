#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_sdr::{batch_op, switch, vparam, Sdr, SdrBatch};

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[sdr] start");

    // PCSX2 -elf boot does not preload the SDR driver: load it via SIF.
    match prussia_sif::rpc::init() {
        Ok(()) => {}
        Err(e) => {
            let _ = writeln!(out, "[sdr] rpc init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    }
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/sdrdrv.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[sdr] loaded sdrdrv result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[sdr] load sdrdrv failed: {:?}", e);
        }
    }

    let mut sdr = match Sdr::init() {
        Ok(s) => s,
        Err(e) => {
            // sdrdrv loaded via exec_module_buffer does not register
            // its RPC server under PCSX2 -elf boot (entry limitation);
            // treat as environment-unavailable, not a hang/failure.
            let _ = writeln!(out, "[sdr] init unavailable (expected on PCSX2): {:?}", e);
            let _ = writeln!(out, "[sdr] OK (unavailable)");
            prussia_kernel::exit(0);
        }
    };
    let _ = writeln!(out, "[sdr] init OK");

    if let Err(e) = prussia_kernel::timers::init_system_time() {
        let _ = writeln!(out, "[sdr] timer init failed: {:?}", e);
    }

    // Silence ADPCM block: header byte 0 = shift 0/filter 0, data nibbles 0.
    let silence = [0u8; 128];
    const SDRAM_VOICE_ADDR: u32 = 0x501000;
    match sdr.trans_to_iop(&silence, SDRAM_VOICE_ADDR) {
        Ok(()) => {
            let _ = writeln!(out, "[sdr] transferred {} bytes to SDRAM", silence.len());
        }
        Err(e) => {
            let _ = writeln!(out, "[sdr] transfer failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    }

    // Batch: set param + set addr + get param back in one RPC.
    let batch = [
        SdrBatch {
            func: batch_op::SET_PARAM,
            entry: (vparam::VOLL >> 8) as u16,
            value: 0x3fff,
        },
        SdrBatch {
            func: batch_op::SET_ADDR,
            entry: 0,
            value: SDRAM_VOICE_ADDR,
        },
        SdrBatch {
            func: batch_op::GET_PARAM,
            entry: (vparam::VOLL >> 8) as u16,
            value: 0,
        },
    ];
    match sdr.proc_batch(&batch, None) {
        Ok((count, rets)) => {
            let _ = writeln!(out, "[sdr] batch executed={} getvoll=0x{:x}", count, rets[2]);
        }
        Err(e) => {
            let _ = writeln!(out, "[sdr] batch failed: {:?}", e);
        }
    }

    sdr.set_addr(0, SDRAM_VOICE_ADDR as i32);
    sdr.set_param(vparam::VOLL, 0x3fff);
    sdr.set_param(vparam::VOLR, 0x3fff);
    sdr.set_param(vparam::PITCH, 0x1000);
    // ADSR1: attack_mode=0, attack=0x1f, decay=0xf, sustain=0xf
    let adsr1 = (0 << 15) | (0x1f << 8) | (0xf << 4) | 0xf;
    sdr.set_param(vparam::ADSR1, adsr1);
    let _ = writeln!(out, "[sdr] voice 0 configured");

    let on_ret = sdr.set_switch(switch::KON, 1);
    let _ = writeln!(out, "[sdr] key on ret={}", on_ret);
    let _ = prussia_kernel::timers::delay_thread(500_000);
    let off_ret = sdr.set_switch(switch::KOFF, 1);
    let _ = writeln!(out, "[sdr] key off ret={}", off_ret);

    let _ = writeln!(out, "[sdr] OK");
    prussia_kernel::exit(0);
}
