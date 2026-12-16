//! EE kernel syscalls for the Sony PlayStation 2.
//!
//! Typed wrappers over the raw syscall table (numbers from ps2sdk's
//! `syscallnr.h`), with safe ownership types for threads and semaphores.
//! Interrupt-context (`i*`) variants require an [`InInterrupt`] token,
//! which only handler trampolines in this crate can mint.

#![no_std]
#![deny(missing_docs)]
#![feature(asm_experimental_arch)]

#[cfg(feature = "spawn")]
extern crate alloc;

use core::arch::asm;
use core::fmt;

pub mod alarm;
/// EE hardware breakpoints (`ee/debug` hwbp + eedebug registers).
pub mod hwbp;
/// EEDEBUG dispatcher tables and BPC helpers (`ee/eedebug`).
pub mod eedebug;
pub mod eventflag;
pub mod handlers;
pub mod osd_config;
pub mod sema;
pub mod sifdma;
pub mod thread;
pub mod timers;

pub(crate) mod syscall;

use syscall::*;

/// EE kernel error: the raw (usually `0x8000_xxxx`) return code, preserved.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct KernelError(pub i32);

impl fmt::Debug for KernelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "KernelError(0x{:08x})", self.0 as u32)
    }
}

impl fmt::Display for KernelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "EE kernel error 0x{:08x}", self.0 as u32)
    }
}

/// Result of an EE kernel call.
pub type Result<T> = core::result::Result<T, KernelError>;

pub(crate) fn check(ret: i32) -> Result<i32> {
    if ret < 0 {
        Err(KernelError(ret))
    } else {
        Ok(ret)
    }
}

/// Proof of being inside an interrupt handler, required by `i*` syscalls.
///
/// Constructible only by this crate's handler trampolines; user handlers
/// receive one as a parameter.
pub struct InInterrupt {
    _private: (),
}

impl InInterrupt {
    pub(crate) fn new() -> Self {
        Self { _private: () }
    }
}

/// Exit the program and return to the PS2 browser (`KExit`).
///
/// Does not return to PS2Link; see `prussia_bios::exit` history.
pub fn exit(code: i32) -> ! {
    unsafe { syscall1_noreturn(NR_KEXIT, code) }
}

/// Reset the Emotion Engine (`ResetEE`); `init_bitfield` as in ps2sdk.
pub fn reset_ee(init_bitfield: u32) {
    unsafe { syscall1(NR_RESET_EE, init_bitfield as i32) };
}

/// Configure the GS display controller (`SetGsCrt`); see `prussia_bios`
/// for the typed [`VideoMode`] enums.
pub fn set_gs_crt(interlace: i16, mode: i16, field_frame: i16) {
    unsafe { syscall3(NR_SET_GS_CRT, interlace as i32, mode as i32, field_frame as i32) };
}

/// Register the heap region with the kernel (`SetupHeap`) and return its
/// end (`EndOfHeap` pairs with it). The region itself is owned by the
/// caller (e.g. a static array), exactly as in ps2sdk's `_sbrk` model.
pub fn setup_heap(start: *mut u8, size: i32) {
    unsafe { syscall2(NR_SETUP_HEAP, start as i32, size) };
}

/// End of the heap region registered with [`setup_heap`] (`EndOfHeap`).
pub fn end_of_heap() -> *mut u8 {
    unsafe { syscall0(NR_END_OF_HEAP) as usize as *mut u8 }
}

/// Write the GS interrupt mask register (`GsPutIMR`, syscall 0x71).
pub fn gs_put_imr(val: u64) {
    unsafe {
        syscall2(
            syscall::NR_GS_PUT_IMR,
            val as i32,
            (val >> 32) as i32,
        )
    };
}

/// Read the GS interrupt mask register (`GsGetIMR`, syscall 0x70).
pub fn gs_get_imr() -> u64 {
    let (lo, hi) = unsafe { syscall::syscall0_u64(syscall::NR_GS_GET_IMR) };
    (lo as u32 as u64) | ((hi as u32 as u64) << 32)
}

/// `iGsPutIMR`: like [`gs_put_imr`], callable from interrupt context.
pub fn i_gs_put_imr(_token: &InInterrupt, val: u64) {
    unsafe {
        syscall2(
            syscall::NR_I_GS_PUT_IMR,
            val as i32,
            (val >> 32) as i32,
        )
    };
}

/// `iGsGetIMR`: like [`gs_get_imr`], callable from interrupt context.
pub fn i_gs_get_imr(_token: &InInterrupt) -> u64 {
    let (lo, hi) = unsafe { syscall::syscall0_u64(syscall::NR_I_GS_GET_IMR) };
    (lo as u32 as u64) | ((hi as u32 as u64) << 32)
}

/// Data cache selector for [`enable_cache`]/[`disable_cache`].
pub const CPU_DATA_CACHE: i32 = 1;
/// Instruction cache selector for [`enable_cache`]/[`disable_cache`].
pub const CPU_INSTRUCTION_CACHE: i32 = 2;

/// Enable caches (`EnableCache`): bitmask of `CPU_DATA_CACHE` |
/// `CPU_INSTRUCTION_CACHE`. Returns the previous state.
pub fn enable_cache(cache: i32) -> i32 {
    unsafe { syscall1(NR_ENABLE_CACHE, cache) }
}

/// Disable caches (`DisableCache`). Returns the previous state.
pub fn disable_cache(cache: i32) -> i32 {
    unsafe { syscall1(NR_DISABLE_CACHE, cache) }
}

/// `KSeg0` syscall (0x60): kernel segment-mode helper
/// (upstream returns void).
pub fn k_seg0(arg: i32) {
    unsafe { syscall1(NR_KSEG0, arg) };
}

/// Console machine type (`MachineType`).
pub fn machine_type() -> i32 {
    unsafe { syscall0(NR_MACHINE_TYPE) }
}

/// Main memory size in bytes (`GetMemorySize`).
pub fn get_memory_size() -> i32 {
    unsafe { syscall0(NR_GET_MEMORY_SIZE) }
}

/// Set the DESR memory mode (`SetMemoryMode`, DESR kernels only):
/// mode != 1 selects 64 MiB, mode 1 selects 32 MiB; binding at the
/// next TLB init. Returns the previous mode.
pub fn set_memory_mode(mode: i32) -> i32 {
    unsafe { syscall1(NR_SET_MEMORY_MODE, mode) }
}

/// Get the DESR memory mode (`GetMemoryMode`, DESR kernels only).
pub fn get_memory_mode() -> i32 {
    unsafe { syscall0(NR_GET_MEMORY_MODE) }
}

/// Register the vsync flag/timer cell (`SetVSyncFlag`): the kernel
/// updates `*flag` and `*timer` from its vsync accounting.
pub fn set_vsync_flag(flag: *mut u32, timer: *mut u64) {
    unsafe { syscall2(NR_SET_VSYNC_FLAG, flag as i32, timer as i32) };
}

/// Register the GIF path handler (`SetPgifHandler`): a kernel
/// callback invoked with `(cause, arg)` on GS GIF interrupts.
/// The kernel owns the calling convention; prefer
/// [`handlers::add_intc_handler`] for typed INTC handlers.
pub fn set_pgif_handler(handler: *mut core::ffi::c_void) {
    unsafe { syscall1(NR_SET_PGIF_HANDLER, handler as i32) };
}

/// Read GS horizontal parameters (`GetGsHParam`): the kernel writes
/// three `u32` values (used by libgs for display offsets).
pub fn get_gs_h_param(addr1: *mut u32, addr2: *mut u32, addr3: *mut u32) {
    unsafe {
        syscall3(
            NR_GET_GS_HPARAM,
            addr1 as i32,
            addr2 as i32,
            addr3 as i32,
        )
    };
}

/// Read the GS display offsets for a video mode
/// (`_GetGsDxDyOffset`, syscall 0x80): the kernel writes the
/// mode's `dx`/`dy` offsets and `dw`/`dh` display size through
/// the four pointers (libgs `draw.c` queries this for
/// non-NTSC/PAL output modes).
pub fn get_gs_dxdy_offset(mode: i32, dx: *mut i32, dy: *mut i32, dw: *mut i32, dh: *mut i32) {
    unsafe {
        syscall5(
            NR_GET_GS_DXDY_OFFSET,
            mode,
            dx as i32,
            dy as i32,
            dw as i32,
            dh as i32,
        )
    };
}

/// Write GS horizontal parameters (`SetGsHParam`).
pub fn set_gs_h_param(addr1: *mut u32, addr2: *mut u32, addr3: *mut u32, addr4: *mut u32) {
    unsafe {
        syscall4(
            NR_SET_GS_HPARAM,
            addr1 as i32,
            addr2 as i32,
            addr3 as i32,
            addr4 as i32,
        )
    };
}

/// Read the GS vertical parameter (`GetGsVParam`).
pub fn get_gs_v_param() -> i32 {
    unsafe { syscall0(NR_GET_GS_VPARAM) }
}

/// Write the GS vertical parameter (`SetGsVParam`).
pub fn set_gs_v_param(arg: i32) {
    unsafe { syscall1(NR_SET_GS_VPARAM, arg) };
}

/// Current `$gp` value (`GetGP`), for use as a thread's `gp_reg`.
pub fn get_gp() -> usize {
    let gp: usize;
    unsafe { asm!("move {}, $gp", out(reg) gp, options(nostack, pure, nomem)) };
    gp
}

/// Replace `$gp` (`SetGP`). The caller is responsible for restoring
/// it (see [`change_gp`]); thread code must not call this casually.
pub fn set_gp(gp: usize) {
    unsafe {
        asm!("move $28, {}", in(reg) gp, options(nostack, nomem));
    }
}

/// Replace `$gp` and return the previous value (`ChangeGP`).
pub fn change_gp(new_gp: usize) -> usize {
    let old: usize;
    unsafe {
        asm!(
            "move {old}, $28",
            "move $28, {new}",
            old = out(reg) old,
            new = in(reg) new_gp,
            options(nostack, nomem)
        );
    }
    old
}

fn cop0_status_read() -> u32 {
    let v: u32;
    unsafe { asm!("mfc0 {}, $12", out(reg) v, options(nostack, nomem, pure)) };
    v
}

fn cop0_status_write(v: u32) {
    unsafe {
        asm!("mtc0 {}, $12", in(reg) v, options(nostack, nomem));
        asm!("sync", options(nostack, nomem));
    }
}

/// Current EE operating mode (COP0 Status KSU bits, `ee_get_opmode`).
pub fn ee_get_opmode() -> u32 {
    (cop0_status_read() >> 3) & 3
}

/// Set the EE operating mode (`ee_set_opmode`, kernel.h inline);
/// returns the previous KSU bits (unshifted, as upstream).
pub fn ee_set_opmode(opmode: u32) -> u32 {
    let old = cop0_status_read();
    cop0_status_write((old & !0x18) | opmode);
    old & 0x18
}

/// Enter kernel mode (`ee_kmode_enter`); returns the full previous
/// COP0 Status register.
pub fn ee_kmode_enter() -> u32 {
    let status = cop0_status_read();
    cop0_status_write(status & !0x18);
    status
}

/// Leave kernel mode (`ee_kmode_exit`); returns the modified status.
pub fn ee_kmode_exit() -> u32 {
    let status = cop0_status_read() | 0x10;
    cop0_status_write(status);
    status
}

/// Current `$gp` value, for use as a thread's `gp_reg`.
pub(crate) fn current_gp() -> *mut u8 {
    let gp: usize;
    unsafe { asm!("move {}, $gp", out(reg) gp, options(nostack, pure, nomem)) };
    gp as *mut u8
}

/// Flush caches wholesale (`FlushCache`): 0 = writeback D, 1 = invalidate D,
/// 2 = invalidate I, 3 = invalidate both (ps2sdk `kernel.h` modes).
pub fn flush_cache(operation: u32) {
    unsafe { syscall1(NR_FLUSH_CACHE, operation as i32) };
}

// NOTE: ps2sdk implements SyncDCache/InvalidDCache as per-line `cache`
// asm; LLVM rejects that instruction for this target spec ("requires a
// CPU feature not currently enabled"), so we use the FlushCache syscalls
// (whole-cache) instead — a correct superset for our buffer sizes.
fn dcache_op(op: u32) {
    prussia_rt::interrupts::free(|| flush_cache(op));
}

/// Write back the D-cache (`SyncDCache` semantics via `FlushCache(0)`).
pub fn sync_dcache(_start: *const u8, _end: *const u8) {
    dcache_op(0);
}

/// Invalidate the D-cache (`InvalidDCache` semantics via `FlushCache(1)`).
pub fn invalid_dcache(_start: *const u8, _end: *const u8) {
    dcache_op(1);
}

/// `iSyncDCache`: like [`sync_dcache`], callable from interrupt context.
pub fn i_sync_dcache(_token: &InInterrupt, _start: *const u8, _end: *const u8) {
    unsafe { syscall1(NR_I_FLUSH_CACHE, 0) };
}

/// Initialise TLB handling (`_InitTLB`, syscall 0x82). Most programs
/// must never call this (the BIOS sets it up); exposed for parity.
pub fn init_tlb() -> Result<i32> {
    check(unsafe { syscall0(NR_INIT_TLB) })
}

/// Install a TLB entry (`PutTLBEntry`).
pub fn put_tlb_entry(page_mask: u32, entry_hi: u32, entry_lo0: u32, entry_lo1: u32) -> Result<i32> {
    check(unsafe {
        syscall4(
            NR_PUT_TLB_ENTRY,
            page_mask as i32,
            entry_hi as i32,
            entry_lo0 as i32,
            entry_lo1 as i32,
        )
    })
}

/// `iPutTLBEntry`: from interrupt context.
pub fn i_put_tlb_entry(token: &InInterrupt, page_mask: u32, entry_hi: u32, entry_lo0: u32, entry_lo1: u32) -> Result<i32> {
    let _ = token;
    check(unsafe {
        syscall4(
            NR_I_PUT_TLB_ENTRY,
            page_mask as i32,
            entry_hi as i32,
            entry_lo0 as i32,
            entry_lo1 as i32,
        )
    })
}

/// Install a TLB entry by index (`_SetTLBEntry`, five arguments
/// via the stack-arg stub [`syscall5`]).
pub fn set_tlb_entry(index: u32, page_mask: u32, entry_hi: u32, entry_lo0: u32, entry_lo1: u32) -> Result<i32> {
    check(unsafe {
        syscall5(
            NR_SET_TLB_ENTRY,
            index as i32,
            page_mask as i32,
            entry_hi as i32,
            entry_lo0 as i32,
            entry_lo1 as i32,
        )
    })
}

/// Read a TLB entry by index (`GetTLBEntry`); returns
/// (mask, hi, lo0, lo1). All five arguments (index + four output
/// pointers) go through [`syscall5`], so `entry_lo1` is real
/// (an earlier 4-arg form zeroed it — fixed in the 2026-12-16
/// mechanical audit).
pub fn get_tlb_entry(index: u32) -> Result<(u32, u32, u32, u32)> {
    let mut out = [0u32; 4];
    let ret = unsafe {
        syscall5(
            NR_GET_TLB_ENTRY,
            index as i32,
            out.as_mut_ptr() as i32,
            out.as_mut_ptr().add(1) as i32,
            out.as_mut_ptr().add(2) as i32,
            out.as_mut_ptr().add(3) as i32,
        )
    };
    check(ret)?;
    Ok((out[0], out[1], out[2], out[3]))
}

/// `iGetTLBEntry`: from interrupt context.
pub fn i_get_tlb_entry(_token: &InInterrupt, index: u32) -> Result<(u32, u32, u32, u32)> {
    let mut out = [0u32; 4];
    let ret = unsafe {
        syscall5(
            NR_I_GET_TLB_ENTRY,
            index as i32,
            out.as_mut_ptr() as i32,
            out.as_mut_ptr().add(1) as i32,
            out.as_mut_ptr().add(2) as i32,
            out.as_mut_ptr().add(3) as i32,
        )
    };
    check(ret)?;
    Ok((out[0], out[1], out[2], out[3]))
}

/// Probe for a TLB entry matching `entry_hi` (`ProbeTLBEntry`);
/// returns the entry index (or the kernel error code via `Err`)
/// and fills (mask, lo0, lo1) through the out-pointers' values.
pub fn probe_tlb_entry(entry_hi: u32) -> Result<(i32, u32, u32, u32)> {
    let mut out = [0u32; 3];
    let ret = unsafe {
        syscall4(
            NR_PROBE_TLB_ENTRY,
            entry_hi as i32,
            out.as_mut_ptr() as i32,
            out.as_mut_ptr().add(1) as i32,
            out.as_mut_ptr().add(2) as i32,
        )
    };
    check(ret)?;
    Ok((ret, out[0], out[1], out[2]))
}

/// `iProbeTLBEntry`: from interrupt context.
pub fn i_probe_tlb_entry(_token: &InInterrupt, entry_hi: u32) -> Result<(i32, u32, u32, u32)> {
    let mut out = [0u32; 3];
    let ret = unsafe {
        syscall4(
            NR_I_PROBE_TLB_ENTRY,
            entry_hi as i32,
            out.as_mut_ptr() as i32,
            out.as_mut_ptr().add(1) as i32,
            out.as_mut_ptr().add(2) as i32,
        )
    };
    check(ret)?;
    Ok((ret, out[0], out[1], out[2]))
}

/// Expand the scratchpad by `page` pages (`ExpandScratchPad`).
pub fn expand_scratch_pad(page: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_EXPAND_SCRATCH_PAD, page as i32) })
}

/// Read a COP0 register by id (`GetCop0`).
pub fn get_cop0(reg_id: i32) -> u32 {
    unsafe { syscall1(NR_GET_COP0, reg_id) as u32 }
}

/// `iGetCop0`: from interrupt context.
pub fn i_get_cop0(_token: &InInterrupt, reg_id: i32) -> u32 {
    unsafe { syscall1(NR_I_GET_COP0, reg_id) as u32 }
}

/// Query/configure CPU config register (`CpuConfig`).
pub fn cpu_config(config: u32) -> u32 {
    unsafe { syscall1(NR_CPU_CONFIG, config as i32) as u32 }
}

/// `iCpuConfig`: from interrupt context.
pub fn i_cpu_config(_token: &InInterrupt, config: u32) -> u32 {
    unsafe { syscall1(NR_I_CPU_CONFIG, config as i32) as u32 }
}

/// Read OSD config parameters (`GetOsdConfigParam`).
pub fn get_osd_config_param(addr: *mut u8) {
    unsafe { syscall1(NR_GET_OSD_CONFIG_PARAM, addr as i32) };
}

/// Write OSD config parameters (`SetOsdConfigParam`).
pub fn set_osd_config_param(addr: *const u8) {
    unsafe { syscall1(NR_SET_OSD_CONFIG_PARAM, addr as i32) };
}

/// Patch OSD config parameters at an offset (`SetOsdConfigParam2`).
pub fn set_osd_config_param2(config: *const u8, size: i32, offset: i32) {
    unsafe { syscall3(NR_SET_OSD_CONFIG_PARAM2, config as i32, size, offset) };
}

/// Enable an INTC handler dispatch (`EnableIntcHandler`).
pub fn enable_intc_handler(cause: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_ENABLE_INTC_HANDLER, cause as i32) })
}

/// `iEnableIntcHandler`: from interrupt context.
pub fn i_enable_intc_handler(_token: &InInterrupt, cause: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_ENABLE_INTC_HANDLER, cause as i32) })
}

/// Disable an INTC handler dispatch (`DisableIntcHandler`).
pub fn disable_intc_handler(cause: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_DISABLE_INTC_HANDLER, cause as i32) })
}

/// `iDisableIntcHandler`: from interrupt context.
pub fn i_disable_intc_handler(_token: &InInterrupt, cause: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_DISABLE_INTC_HANDLER, cause as i32) })
}

/// Enable a DMAC handler dispatch (`EnableDmacHandler`).
pub fn enable_dmac_handler(channel: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_ENABLE_DMAC_HANDLER, channel as i32) })
}

/// `iEnableDmacHandler`: from interrupt context.
pub fn i_enable_dmac_handler(_token: &InInterrupt, channel: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_ENABLE_DMAC_HANDLER, channel as i32) })
}

/// Disable a DMAC handler dispatch (`DisableDmacHandler`).
pub fn disable_dmac_handler(channel: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_DISABLE_DMAC_HANDLER, channel as i32) })
}

/// `iDisableDmacHandler`: from interrupt context.
pub fn i_disable_dmac_handler(_token: &InInterrupt, channel: u32) -> Result<i32> {
    check(unsafe { syscall1(NR_I_DISABLE_DMAC_HANDLER, channel as i32) })
}

/// Install a VTLB refill handler (`SetVTLBRefillHandler`).
pub fn set_vtlb_refill_handler(handler_num: i32, handler: *const u8) {
    unsafe { syscall2(NR_SET_VTLB_REFILL_HANDLER, handler_num, handler as i32) };
}

/// Install a common exception handler (`SetVCommonHandler`).
pub fn set_vcommon_handler(handler_num: i32, handler: *const u8) {
    unsafe { syscall2(NR_SET_V_COMMON_HANDLER, handler_num, handler as i32) };
}

/// Install an interrupt exception handler (`SetVInterruptHandler`).
pub fn set_vinterrupt_handler(handler_num: i32, handler: *const u8) {
    unsafe { syscall2(NR_SET_V_INTERRUPT_HANDLER, handler_num, handler as i32) };
}

/// Jump to an already-loaded EE entry point (`_ExecPS2`): returns only
/// if the target yields back through the kernel exec path.
pub fn exec_ps2(entry: *const u8, gp: *const u8, args: &[*const u8]) -> Result<i32> {
    check(unsafe {
        syscall4(
            NR_EXEC_PS2,
            entry as i32,
            gp as i32,
            args.len() as i32,
            args.as_ptr() as i32,
        )
    })
}

/// Load and execute an EE ELF, never returning (`_LoadExecPS2`).
pub fn load_exec_ps2(path: &str, args: &[*const u8]) -> ! {
    unsafe {
        syscall3(
            NR_LOAD_EXEC_PS2,
            path.as_ptr() as i32,
            args.len() as i32,
            args.as_ptr() as i32,
        )
    };
    loop {}
}

/// Execute the OSD (browser), never returning (`_ExecOSD(int
/// num_args, char *args[])`): both arguments reach the kernel
/// (`$4` = count, `$5` = argv pointer, null when empty).
pub fn exec_osd(args: &[*const u8]) -> ! {
    let argv = if args.is_empty() {
        0
    } else {
        args.as_ptr() as i32
    };
    unsafe { syscall2(NR_EXEC_OSD, args.len() as i32, argv) };
    loop {}
}
