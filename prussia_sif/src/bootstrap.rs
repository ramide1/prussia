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
const LF_F_SET_ADDR: i32 = 2;

/// Write a value to IOP memory (`SifIopSetVal`): `ty` is
/// `LF_VAL_BYTE` (0), `LF_VAL_SHORT` (1) or `LF_VAL_LONG` (2);
/// the value is masked to the type width server-side (upstream
/// masks client-side too — mirrored here). Returns the IOP
/// result word.
pub fn iop_set_val(addr: usize, val: i32, ty: i32) -> Result<i32> {
    #[repr(C, align(16))]
    struct ValArg {
        p: i32,
        ty: i32,
        val: i32,
        _pad: i32,
    }
    let masked = match ty {
        0 => val & 0xff,
        1 => val & 0xffff,
        2 => val,
        _ => return Err(SifError(-0xd606)), // -E_LIB_INVALID_ARG (ps2lib_err.h)
    };
    let client = loadfile_client()?;
    let mut arg = ValArg {
        p: addr as i32,
        ty,
        val: masked,
        _pad: 0,
    };
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ValArg as *const u8, core::mem::size_of::<ValArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ValArg as *mut u8, 4)
    };
    client.call(LF_F_SET_ADDR, send, recv)?;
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
    // Overall ~2 s budget: normally the first bind succeeds;
    // the count loop only covers slow server registration.
    let deadline = prussia_kernel::timers::cpu_ticks().wrapping_add(294_912_000);
    for _ in 0..2000 {
        if prussia_kernel::timers::cpu_ticks().wrapping_sub(deadline) < 0x8000_0000 {
            break;
        }
        match Client::bind(sid) {
            Ok(client) => {
                if client.server_bound() {
                    return Ok(client);
                }
            }
            // A timed-out bind (lost reply) retries like an
            // unbound one instead of aborting the whole init.
            Err(_) => continue,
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



const LF_F_ELF_LOAD: i32 = 1;
const LF_F_MG_MOD_LOAD: i32 = 4;
const LF_F_MG_ELF_LOAD: i32 = 5;

fn load_module_fno(path: &str, args: &[u8], fno: i32) -> Result<(i32, i32)> {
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
    client.call(fno, send, recv)?;
    Ok((arg.p, arg.modres))
}

/// Load and start a module from a path on the IOP (`SifLoadModule`).
/// Returns `(result, modres)`; result >= 0 is the module id.
pub fn load_module(path: &str, args: &[u8]) -> Result<(i32, i32)> {
    load_module_fno(path, args, LF_F_MOD_LOAD)
}

/// Load and start an encrypted (MG) module from a path
/// (`SifLoadModuleEncrypted`): same packet, `LF_F_MG_MOD_LOAD`.
/// The IOP-side loadfile decrypts with the kernel MG keys;
/// on non-DESR hardware the IOP returns an error (typed here).
/// Returns `(result, modres)`; result >= 0 is the module id.
pub fn load_module_encrypted(path: &str, args: &[u8]) -> Result<(i32, i32)> {
    load_module_fno(path, args, LF_F_MG_MOD_LOAD)
}

/// `t_ExecData` (loadfile-common.h): ELF entry/gp/stack returned
/// by the ELF-part loads.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct ExecData {
    /// Entry point.
    pub epc: u32,
    /// GP value.
    pub gp: u32,
    /// Stack pointer.
    pub sp: u32,
    /// Dummy/reserved.
    pub dummy: u32,
}

/// `struct _lf_elf_load_arg` (loadfile-common.h).
#[repr(C, align(16))]
struct ElfLoadArg {
    epc: u32,
    gp: u32,
    path: [u8; LF_ARG_MAX],
    secname: [u8; LF_ARG_MAX],
}

const _: () = assert!(core::mem::size_of::<ElfLoadArg>() == 512);

fn load_elf_part_fno(path: &str, secname: &str, fno: i32) -> Result<ExecData> {
    let client = loadfile_client()?;
    let mut arg = ElfLoadArg {
        epc: 0,
        gp: 0,
        path: [0; LF_ARG_MAX],
        secname: [0; LF_ARG_MAX],
    };
    copy_bytes(&mut arg.path, path.as_bytes());
    copy_bytes(&mut arg.secname, secname.as_bytes());
    // SAFETY: same buffer for send/recv as upstream (recv is
    // sizeof(t_ExecData) over the epc/gp head of the arg).
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const ElfLoadArg as *const u8, core::mem::size_of::<ElfLoadArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut ElfLoadArg as *mut u8, core::mem::size_of::<ExecData>())
    };
    client.call(fno, send, recv)?;
    if arg.epc != 0 {
        Ok(ExecData {
            epc: arg.epc,
            gp: arg.gp,
            sp: 0,
            dummy: 0,
        })
    } else {
        Err(SifError(-0xd613)) // no ELF part matched (upstream -SCE_ELOADMISS)
    }
}

/// Load one named section ("part") of an ELF from a path on the
/// IOP (`SifLoadElfPart`): the IOP loadfile reads the file and
/// stages the section; returns its entry/gp.
pub fn load_elf_part(path: &str, secname: &str) -> Result<ExecData> {
    load_elf_part_fno(path, secname, LF_F_ELF_LOAD)
}

/// Load a whole ELF (`SifLoadElf`, section name `"all"`).
pub fn load_elf(path: &str) -> Result<ExecData> {
    load_elf_part_fno(path, "all", LF_F_ELF_LOAD)
}

/// Load a whole encrypted ELF (`SifLoadElfEncrypted`,
/// `LF_F_MG_ELF_LOAD`); see [`load_module_encrypted`] for the
/// DESR/MG runtime caveat.
pub fn load_elf_encrypted(path: &str) -> Result<ExecData> {
    load_elf_part_fno(path, "all", LF_F_MG_ELF_LOAD)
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

/// `LF_F_SEARCH_MOD_BY_NAME` (loadfile-common.h value 9).
const LF_F_SEARCH_MOD_BY_NAME: i32 = 9;
/// `LF_F_SEARCH_MOD_BY_ADDRESS` (loadfile-common.h value 10).
const LF_F_SEARCH_MOD_BY_ADDRESS: i32 = 10;

/// `struct _lf_search_module_by_name_arg`.
#[repr(C, align(16))]
struct SearchByNameArg {
    id: i32,
    _dummy1: i32,
    name: [u8; LF_ARG_MAX],
    _dummy2: [u8; LF_ARG_MAX],
}

/// `struct _lf_search_module_by_address_arg`.
#[repr(C, align(16))]
struct SearchByAddressArg {
    p: u32,
    _pad: [u8; 12],
}

/// Find a loaded IOP module by name (`SifSearchModuleByName`);
/// returns its module id, or a negative id when not found (the IOP
/// loadfile server writes the id field either way).
pub fn search_module_by_name(name: &str) -> Result<i32> {
    let client = loadfile_client()?;
    let mut arg = SearchByNameArg {
        id: 0,
        _dummy1: 0,
        name: [0; LF_ARG_MAX],
        _dummy2: [0; LF_ARG_MAX],
    };
    copy_bytes(&mut arg.name, name.as_bytes());
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const SearchByNameArg as *const u8, core::mem::size_of::<SearchByNameArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut SearchByNameArg as *mut u8, 4)
    };
    client.call(LF_F_SEARCH_MOD_BY_NAME, send, recv)?;
    Ok(arg.id)
}

/// Find a loaded IOP module by IOP address (`SifSearchModuleByAddress`);
/// returns its module id, or a negative id when not found.
pub fn search_module_by_address(ptr: usize) -> Result<i32> {
    let client = loadfile_client()?;
    let mut arg = SearchByAddressArg {
        p: ptr as u32,
        _pad: [0; 12],
    };
    let send = unsafe {
        core::slice::from_raw_parts(&arg as *const SearchByAddressArg as *const u8, core::mem::size_of::<SearchByAddressArg>())
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg as *mut SearchByAddressArg as *mut u8, 4)
    };
    client.call(LF_F_SEARCH_MOD_BY_ADDRESS, send, recv)?;
    Ok(arg.p as i32)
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

/// Load an IOP-side file into IOP heap memory (`SifLoadIopHeap`,
/// iopheap RPC fno 3): the IOP reads `path` (e.g. `"rom:ROMVER"`)
/// and copies it to the previously allocated heap block at
/// `addr`. Returns the RPC result (0 on success upstream).
pub fn load_iop_heap(path: &str, addr: usize) -> Result<i32> {
    #[repr(C, align(16))]
    struct LoadHeapArg {
        p: i32, // addr before, result after
        path: [u8; 252],
    }
    let client = iopheap_client()?;
    let mut arg = LoadHeapArg {
        p: addr as i32,
        path: [0; 252],
    };
    copy_bytes(&mut arg.path, path.as_bytes());
    let send = unsafe {
        core::slice::from_raw_parts(
            &arg as *const LoadHeapArg as *const u8,
            core::mem::size_of::<LoadHeapArg>(),
        )
    };
    let recv = unsafe {
        core::slice::from_raw_parts_mut(&mut arg.p as *mut i32 as *mut u8, 4)
    };
    client.call(3, send, recv)?;
    Ok(arg.p)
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

/// One ROMDIR directory entry in an IOPRP image (16 bytes).
#[repr(C, align(64))]
struct RomdirEntry {
    name: [u8; 10],
    extinfo_size: u16,
    size: u32,
}

fn romdir_entry_name(entry: &RomdirEntry) -> &[u8] {
    let end = entry.name.iter().position(|&c| c == 0).unwrap_or(10);
    &entry.name[..end]
}

fn make_romdir_entry(name: &str, extinfo_size: u16, size: u32) -> RomdirEntry {
    let mut entry = RomdirEntry {
        name: [0; 10],
        extinfo_size,
        size,
    };
    let bytes = name.as_bytes();
    let n = core::cmp::min(bytes.len(), 10);
    entry.name[..n].copy_from_slice(&bytes[..n]);
    entry
}

/// Validate an IOPRP image header walk and report whether it
/// contains an `IOPBTCONF` entry (unsupported by [`iop_reboot`]:
/// regenerating the boot-config image and renaming the original
/// entry, as ps2sdk's `SifIopRebootBuffer` does, is not needed
/// for images produced by `tools/ioprpgen`, which never emits
/// one). `Err` means the header itself is malformed.

fn ioprp_scan(image: &[u8]) -> core::result::Result<bool, ()> {
    let mut data_off: usize = 0;
    let mut idx = 0usize;
    loop {
        let off = idx * 16;
        if off + 16 > image.len() {
            return Err(());
        }
        let mut name = [0u8; 10];
        name.copy_from_slice(&image[off..off + 10]);
        let entry = RomdirEntry {
            name,
            extinfo_size: u16::from_le_bytes([image[off + 10], image[off + 11]]),
            size: u32::from_le_bytes([
                image[off + 12],
                image[off + 13],
                image[off + 14],
                image[off + 15],
            ]),
        };
        let name = romdir_entry_name(&entry);
        if idx == 0 && name != b"RESET" {
            return Err(());
        }
        if idx == 1 && name != b"ROMDIR" {
            return Err(());
        }
        if name == b"IOPBTCONF" {
            return Ok(true);
        }
        if name.is_empty() {
            return Ok(false);
        }
        data_off = data_off
            .checked_add((entry.size as usize + 15) & !15)
            .ok_or(())?;
        if data_off > image.len() {
            return Err(());
        }
        idx += 1;
        if idx > 1024 {
            return Err(());
        }
    }
}

/// Reboot the IOP with a generated IOPRP image
/// (`SifIopRebootBuffer` flow): resets the IOP, stages the image
///
/// Environment note: PCSX2's HLE kernel does not boot the IOP
/// back after the reset DMA (SMFLAG never rises; verified with
/// both the ps2sdk SUBADDR destination and dest=0), so this
/// returns false there after the bounded sync wait. On hardware
/// with a retail BIOS the UDNL boot completes normally.
/// as rom1:0 in IOP RAM through ROMDRV's mount table, loads
/// `rom:UDNL` with `rom1:0`/`rom1:1` arguments, and restores the
/// SIF boot flags. The staging allocation intentionally leaks
/// (rom1: must stay valid), mirroring ps2sdk.
///
/// Images containing an `IOPBTCONF` entry are rejected before
/// the IOP is touched (see [`ioprp_scan`]). Returns true when
/// the reboot sequence completed; check [`iop_is_alive`] and
/// rebind clients (loadfile/iopheap rebind lazily) afterwards.
pub fn iop_reboot(image: &[u8]) -> bool {
    match ioprp_scan(image) {
        Ok(false) => {}
        _ => return false,
    }
    let _ = rpc::init();
    rpc::exit();
    if !iop_reset(Some(b""), 0) {
        return false;
    }
    // Bounded wait for the IOP boot-complete flag (~2 emulated
    // seconds by COP0 timer). PCSX2's HLE kernel never raises it
    // after a reset (documented environment limitation), so the
    // bound matters there; on hardware UDNL sets it at boot end.
    let t0 = prussia_rt::cop0::TimerCount::load().value();
    while !iop_sync() {
        if prussia_rt::cop0::TimerCount::load()
            .value()
            .wrapping_sub(t0)
            > 600_000_000
        {
            return false;
        }
    }

    // Fake rom1: ROMDIR image pointing at the staged payloads.
    let mut payload_img = [
        make_romdir_entry("RESET", 0, 0),
        make_romdir_entry("ROMDIR", 0, 80),
        make_romdir_entry("0", 0, image.len() as u32),
        make_romdir_entry("1", 0, 0),
        make_romdir_entry("", 0, 0),
    ];
    let img_size = core::mem::size_of_val(&payload_img);
    let total = match img_size.checked_add(image.len()) {
        Some(v) => v,
        None => return false,
    };
    let iop_dest = match alloc_iop_heap(total) {
        Ok(a) => a,
        Err(_) => return false,
    };
    let transfers = [
        sifdma::SifDmaTransfer {
            src: payload_img.as_mut_ptr() as *mut RomdirEntry as usize,
            dest: iop_dest,
            size: img_size as i32,
            attr: 0,
        },
        sifdma::SifDmaTransfer {
            src: image.as_ptr() as usize,
            dest: iop_dest + img_size,
            size: image.len() as i32,
            attr: 0,
        },
    ];
    prussia_kernel::sync_dcache(
        payload_img.as_ptr() as *const u8,
        unsafe { (payload_img.as_ptr() as *const u8).add(img_size) },
    );
    prussia_kernel::sync_dcache(image.as_ptr(), unsafe { image.as_ptr().add(image.len()) });
    let qid = match sifdma::set_dma(&transfers) {
        Ok(id) => id,
        Err(_) => {
            let _ = free_iop_heap(iop_dest);
            return false;
        }
    };
    if qid == 0 {
        let _ = free_iop_heap(iop_dest);
        return false;
    }
    while sifdma::dma_stat(qid) >= 0 {}
    if crate::sbv::patch_romdrv_set_rom1_info(iop_dest as u32, img_size as u32).is_err() {
        return false;
    }
    // Load UDNL against the staged rom1: image (dontwait in C;
    // our client call is synchronous and its result is ignored
    // there too).
    let _ = load_module("rom:UDNL", b"rom1:0\0rom1:1");

    rpc::exit();
    unsafe {
        LOADFILE_CLIENT = None;
        IOPHEAP_CLIENT = None;
    }
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x10000); // SIF_STAT_SIFINIT
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x20000); // SIF_STAT_CMDINIT
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x40000); // SIF_STAT_BOOTEND
    sifdma::set_reg(sifdma::sysreg::RPCINIT, 0);
    sifdma::set_reg(sifdma::sysreg::SUBADDR, 0);
    true
}

/// Reboot the IOP with an encrypted UDNL image
/// (`SifIopRebootBufferEncrypted`, iopreboot): same rom1 staging
/// as [`iop_reboot`], then loads `rom1:0` — plain when the image
/// starts with the ELF magic, encrypted (MG) otherwise. The
/// encrypted path needs the MG keys in the IOP kernel (DESR);
/// the IOP-side loadfile returns an error elsewhere (typed
/// here through the ignored load result, exactly as upstream
/// ignores it too). Returns true when the sequence completed.
pub fn iop_reboot_buffer_encrypted(udnl: &[u8]) -> bool {
    let _ = rpc::init();
    rpc::exit();
    if !iop_reset(Some(b""), 0) {
        return false;
    }
    // Bounded sync wait (see iop_reboot environment note).
    let t0 = prussia_rt::cop0::TimerCount::load().value();
    while !iop_sync() {
        if prussia_rt::cop0::TimerCount::load()
            .value()
            .wrapping_sub(t0)
            > 600_000_000
        {
            return false;
        }
    }

    let udnl_rounded = (udnl.len() + 15) & !15;
    let mut payload_img = [
        make_romdir_entry("RESET", 0, 0),
        make_romdir_entry("ROMDIR", 0, 80),
        make_romdir_entry("0", 0, udnl_rounded as u32),
        make_romdir_entry("1", 0, 0),
        make_romdir_entry("", 0, 0),
    ];
    let img_size = core::mem::size_of_val(&payload_img);
    let total = match img_size.checked_add(udnl.len()) {
        Some(v) => v,
        None => return false,
    };
    let iop_dest = match alloc_iop_heap(total) {
        Ok(a) => a,
        Err(_) => return false,
    };
    let transfers = [
        sifdma::SifDmaTransfer {
            src: payload_img.as_mut_ptr() as *mut RomdirEntry as usize,
            dest: iop_dest,
            size: img_size as i32,
            attr: 0,
        },
        sifdma::SifDmaTransfer {
            src: udnl.as_ptr() as usize,
            dest: iop_dest + img_size,
            size: udnl.len() as i32,
            attr: 0,
        },
    ];
    prussia_kernel::sync_dcache(
        payload_img.as_ptr() as *const u8,
        unsafe { (payload_img.as_ptr() as *const u8).add(img_size) },
    );
    if !udnl.is_empty() {
        prussia_kernel::sync_dcache(udnl.as_ptr(), unsafe { udnl.as_ptr().add(udnl.len()) });
    }
    let qid = match sifdma::set_dma(&transfers) {
        Ok(id) => id,
        Err(_) => {
            let _ = free_iop_heap(iop_dest);
            return false;
        }
    };
    if qid == 0 {
        let _ = free_iop_heap(iop_dest);
        return false;
    }
    while sifdma::dma_stat(qid) >= 0 {}
    if crate::sbv::patch_romdrv_set_rom1_info(iop_dest as u32, img_size as u32).is_err() {
        return false;
    }
    // ELF magic 0x464c457f -> plain load; otherwise encrypted.
    let is_elf = udnl.len() >= 4 && udnl[..4] == [0x7f, b'E', b'L', b'F'];
    if is_elf {
        let _ = load_module("rom1:0", b"");
    } else {
        let _ = load_module_encrypted("rom1:0", b"");
    }

    rpc::exit();
    unsafe {
        LOADFILE_CLIENT = None;
        IOPHEAP_CLIENT = None;
    }
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x10000); // SIF_STAT_SIFINIT
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x20000); // SIF_STAT_CMDINIT
    sifdma::set_reg(sifdma::sysreg::REG_SMFLAG, 0x40000); // SIF_STAT_BOOTEND
    sifdma::set_reg(sifdma::sysreg::RPCINIT, 0);
    sifdma::set_reg(sifdma::sysreg::SUBADDR, 0);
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
