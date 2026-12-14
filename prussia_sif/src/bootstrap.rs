//! IOP bootstrap: loadfile and iopheap RPC clients, IOP reset.
//! Port of ps2sdk `loadfile.c`/`iopheap.c`/`iopcontrol.c` client sides.

use crate::cmd::SifCmdHeader;
use crate::rpc::{self, Client};
use crate::{Result, SifError, E_RPC_BIND};
use core::ptr;
use prussia_kernel::sifdma;

const LF_ARG_MAX: usize = 252;
const LF_F_MOD_LOAD: i32 = 0;
const LF_F_GET_ADDR: i32 = 3;

/// Read a 32-bit word from IOP memory (`SifIopGetVal`, LF_VAL_LONG).
pub fn iop_get_val(addr: usize) -> Result<i32> {
    #[repr(C, align(16))]
    struct ValArg {
        p: i32,
        ty: i32,
        val: i32,
        _pad: i32,
    }
    let client = loadfile_client()?;
    let mut arg = ValArg {
        p: addr as i32,
        ty: 2, // LF_VAL_LONG
        val: 0,
        _pad: 0,
    };
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ValArg as *const u8, core::mem::size_of::<ValArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ValArg as *mut u8, 4)
    };
    client.call(LF_F_GET_ADDR, send, recv)?;
    Ok(arg.p)
}
const LF_F_MOD_BUF_LOAD: i32 = 6;
const LF_F_MOD_STOP: i32 = 7;
const LF_F_MOD_UNLOAD: i32 = 8;

const LOADFILE_SID: i32 = 0x8000_0006u32 as i32;
const IOPHEAP_SID: i32 = 0x8000_0003u32 as i32;

static mut LOADFILE_CLIENT: Option<Client> = None;
static mut IOPHEAP_CLIENT: Option<Client> = None;
static mut REBOOT_COUNT: u32 = 0;

/// Number of IOP resets performed through [`iop_reset`].
pub fn reboot_count() -> u32 {
    unsafe { REBOOT_COUNT }
}

fn bind_with_retry(sid: i32) -> Result<Client> {
    rpc::init()?;
    for _ in 0..2000 {
        let client = Client::bind(sid)?;
        if client.server_bound() {
            return Ok(client);
        }
    }
    Err(SifError(E_RPC_BIND))
}

fn loadfile_client() -> Result<&'static mut Client> {
    let slot = unsafe { &mut *ptr::addr_of_mut!(LOADFILE_CLIENT) };
    if let Some(c) = slot.as_ref() {
        if c.server_bound() {
            return Ok(slot.as_mut().unwrap());
        }
    }
    let client = bind_with_retry(LOADFILE_SID)?;
    *slot = Some(client);
    Ok(slot.as_mut().unwrap())
}

fn iopheap_client() -> Result<&'static mut Client> {
    let slot = unsafe { &mut *ptr::addr_of_mut!(IOPHEAP_CLIENT) };
    if let Some(c) = slot.as_ref() {
        if c.server_bound() {
            return Ok(slot.as_mut().unwrap());
        }
    }
    let client = bind_with_retry(IOPHEAP_SID)?;
    *slot = Some(client);
    Ok(slot.as_mut().unwrap())
}

/// `struct _lf_module_load_arg` (loadfile-common.h).
#[repr(C, align(16))]
struct ModuleLoadArg {
    p: i32, // arg_len before, result after
    modres: i32,
    path: [u8; LF_ARG_MAX],
    args: [u8; LF_ARG_MAX],
}

/// `struct _lf_module_buffer_load_arg`.
#[repr(C, align(16))]
struct ModuleBufferLoadArg {
    p: usize, // IOP ptr before, result after (low word)
    q: i32,   // arg_len before, modres after
    _unused: [u8; LF_ARG_MAX],
    args: [u8; LF_ARG_MAX],
}

/// `struct _lf_module_stop_arg`.
#[repr(C, align(16))]
struct ModuleStopArg {
    p: i32, // id before, result after
    q: i32, // arg_len before, modres after
    _dummy: [u8; LF_ARG_MAX],
    args: [u8; LF_ARG_MAX],
}

/// `union _lf_module_unload_arg`.
#[repr(C, align(16))]
struct ModuleUnloadArg {
    id_result: i32,
    _pad: [u8; 12],
}

fn copy_bytes(dst: &mut [u8], src: &[u8]) -> usize {
    let n = core::cmp::min(dst.len().saturating_sub(1), src.len());
    dst[..n].copy_from_slice(&src[..n]);
    dst[n] = 0;
    n
}



/// Load and start a module from a path on the IOP (`SifLoadModule`).
/// Returns `(result, modres)`; result >= 0 is the module id.
pub fn load_module(path: &str, args: &[u8]) -> Result<(i32, i32)> {
    let client = loadfile_client()?;
    let mut arg = ModuleLoadArg {
        p: 0,
        modres: 0,
        path: [0; LF_ARG_MAX],
        args: [0; LF_ARG_MAX],
    };
    copy_bytes(&mut arg.path, path.as_bytes());
    let arg_len = copy_bytes(&mut arg.args, args);
    arg.p = arg_len as i32;
    // SAFETY: same buffer for send/recv as in ps2sdk; DMA phases are sequential.
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ModuleLoadArg as *const u8, core::mem::size_of::<ModuleLoadArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ModuleLoadArg as *mut u8, 8)
    };
    client.call(LF_F_MOD_LOAD, send, recv)?;
    Ok((arg.p, arg.modres))
}

/// Load and start a module already copied to IOP memory at `iop_addr`
/// (`_SifLoadModuleBuffer`; see [`exec_module_buffer`] for the EE-buffer form).
pub fn load_start_module_buffer(iop_addr: usize, args: &[u8]) -> Result<(i32, i32)> {
    let client = loadfile_client()?;
    let mut arg = ModuleBufferLoadArg {
        p: iop_addr,
        q: 0,
        _unused: [0; LF_ARG_MAX],
        args: [0; LF_ARG_MAX],
    };
    let arg_len = copy_bytes(&mut arg.args, args);
    arg.q = arg_len as i32;
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ModuleBufferLoadArg as *const u8, core::mem::size_of::<ModuleBufferLoadArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ModuleBufferLoadArg as *mut u8, 8)
    };
    client.call(LF_F_MOD_BUF_LOAD, send, recv)?;
    Ok((arg.p as i32, arg.q))
}

/// Stop a loaded module (`SifStopModule`); returns `(result, modres)`.
pub fn stop_module(id: i32, args: &[u8]) -> Result<(i32, i32)> {
    let client = loadfile_client()?;
    let mut arg = ModuleStopArg {
        p: id,
        q: 0,
        _dummy: [0; LF_ARG_MAX],
        args: [0; LF_ARG_MAX],
    };
    let arg_len = copy_bytes(&mut arg.args, args);
    arg.q = arg_len as i32;
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ModuleStopArg as *const u8, core::mem::size_of::<ModuleStopArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ModuleStopArg as *mut u8, 8)
    };
    client.call(LF_F_MOD_STOP, send, recv)?;
    Ok((arg.p, arg.q))
}

/// Unload a stopped module (`SifUnloadModule`); returns its result.
pub fn unload_module(id: i32) -> Result<i32> {
    let client = loadfile_client()?;
    let mut arg = ModuleUnloadArg {
        id_result: id,
        _pad: [0; 12],
    };
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ModuleUnloadArg as *const u8, core::mem::size_of::<ModuleUnloadArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ModuleUnloadArg as *mut u8, 4)
    };
    client.call(LF_F_MOD_UNLOAD, send, recv)?;
    Ok(arg.id_result)
}

/// Allocate memory on the IOP heap (`SifAllocIopHeap`); returns IOP address.
pub fn alloc_iop_heap(size: usize) -> Result<usize> {
    let client = iopheap_client()?;
    let mut arg: i32 = size as i32;
    let send = unsafe { core::slice::from_raw_parts(&arg as *const i32 as *const u8, 4) };
    let recv = unsafe { core::slice::from_raw_parts_mut(&mut arg as *mut i32 as *mut u8, 4) };
    client.call(1, send, recv)?;
    if arg == 0 {
        Err(SifError(-400)) // E_IOP_NO_MEMORY
    } else {
        Ok(arg as u32 as usize)
    }
}

/// Free IOP heap memory (`SifFreeIopHeap`).
pub fn free_iop_heap(addr: usize) -> Result<i32> {
    let client = iopheap_client()?;
    let mut arg: i32 = addr as i32;
    let send = unsafe { core::slice::from_raw_parts(&arg as *const i32 as *const u8, 4) };
    let recv = unsafe { core::slice::from_raw_parts_mut(&mut arg as *mut i32 as *mut u8, 4) };
    client.call(2, send, recv)?;
    Ok(arg)
}

/// Load a module from an EE buffer (`SifExecModuleBuffer`): copies the
/// image to IOP heap memory over SIF DMA, loads+starts it, frees the
/// staging buffer. Returns `(result, modres)`.
pub fn exec_module_buffer(data: &[u8], args: &[u8]) -> Result<(i32, i32)> {
    let size = (data.len() + 15) & !15usize;
    let iop_addr = alloc_iop_heap(size)?;
    let dmat = sifdma::SifDmaTransfer {
        src: data.as_ptr() as usize,
        dest: iop_addr,
        size: size as i32,
        attr: 0,
    };
    prussia_kernel::sync_dcache(data.as_ptr(), unsafe { data.as_ptr().add(data.len()) });
    let qid = sifdma::set_dma(&[dmat]).map_err(|_| SifError(-1))?;
    if qid == 0 {
        let _ = free_iop_heap(iop_addr);
        return Err(SifError(-1));
    }
    while sifdma::dma_stat(qid) >= 0 {}
    // Unblock the module thread's sceSifInitCmd wait (eventflag 0x100).
    crate::cmd::reinit_hint();
    let res = load_start_module_buffer(iop_addr, args);
    let _ = free_iop_heap(iop_addr);
    res
}

/// `SifCmdResetData_t`.
#[repr(C, align(64))]
struct ResetPkt {
    header: SifCmdHeader,
    arglen: i32,
    mode: i32,
    arg: [u8; 80],
}

static mut RESET_PKT: ResetPkt = ResetPkt {
    header: SifCmdHeader {
        word0: 0,
        dest: core::ptr::null_mut(),
        cid: 0,
        opt: 0,
    },
    arglen: 0,
    mode: 0,
    arg: [0; 80],
};

/// Reboot the IOP (`SifIopReset`): stops SIF DMA, sends the reset packet
/// and flag sequence. Existing RPC clients are invalidated; re-init RPC
/// (binds re-run) before further calls. `arg` is truncated to 79 bytes.
pub fn iop_reset(arg: Option<&[u8]>, mode: i32) -> bool {
    unsafe {
        REBOOT_COUNT += 1;
    }
    sifdma::stop_dma();
    let pkt = unsafe { &mut *ptr::addr_of_mut!(RESET_PKT) };
    let arglen = match arg {
        Some(a) => {
            let n = core::cmp::min(a.len(), 79);
            pkt.arg[..n].copy_from_slice(&a[..n]);
            n
        }
        None => 0,
    };
    pkt.arglen = arglen as i32;
    pkt.mode = mode;
    pkt.header.set_sizes(core::mem::size_of::<ResetPkt>(), 0);
    pkt.header.cid = crate::cmd::CMD_RESET_CMD;
    pkt.header.dest = core::ptr::null_mut();
    let dmat = sifdma::SifDmaTransfer {
        src: pkt as *const ResetPkt as usize,
        dest: sifdma::get_reg(sifdma::sysreg::SUBADDR) as u32 as usize,
        size: core::mem::size_of::<ResetPkt>() as i32,
        attr: 0x40 | 0x04,
    };
    prussia_kernel::sync_dcache(pkt as *const ResetPkt as *const u8, unsafe {
        (pkt as *const ResetPkt as *const u8).add(core::mem::size_of::<ResetPkt>())
    });
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x40000); // SIF_STAT_BOOTEND
    let qid = match sifdma::set_dma(&[dmat]) {
        Ok(id) => id,
        Err(_) => return false,
    };
    if qid == 0 {
        // RPC state was already torn down by stop; still invalidate clients.
        rpc::exit();
        unsafe {
            LOADFILE_CLIENT = None;
            IOPHEAP_CLIENT = None;
        }
        return false;
    }
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x10000); // SIF_STAT_SIFINIT
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x20000); // SIF_STAT_CMDINIT
    sifdma::set_reg(sifdma::sysreg::RPCINIT, 0);
    sifdma::set_reg(sifdma::sysreg::SUBADDR, 0);
    rpc::exit();
    unsafe {
        LOADFILE_CLIENT = None;
        IOPHEAP_CLIENT = None;
    }
    true
}

/// Whether the IOP reports itself alive (`SifIopIsAlive`).
pub fn iop_is_alive() -> bool {
    sifdma::get_reg(sifdma::sysreg::REG_SMFLAG) & 0x10000 != 0
}

/// Whether IOP boot completed (`SifIopSync`).
pub fn iop_sync() -> bool {
    sifdma::get_reg(sifdma::sysreg::REG_SMFLAG) & 0x40000 != 0
}
