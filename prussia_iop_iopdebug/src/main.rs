//! `iopdebug` IOP module (ps2sdk `iop/debug/iopdebug` port, v1.1):
//! IOP debugging library — installs COP0 hardware breakpoint helpers
//! (`iop_dbg_get/set_dcic|bpc|bpcm|bda|bdam`, `iop_dbg_set_bpr/bpw/
//! bpx`, `iop_dbg_clr_bp*`) and routes IOP exceptions through a
//! 16-slot dispatcher (`iop_dbg_get/set_handler`,
//! `iop_exception_dispatcher`).
//!
//! Transliteration of `iop_debug.c`, `main.c`, `iop_dbg_low.S` and
//! `iop_exceptions.S`. The two `.S` files are assembled by `build.rs`
//! (GNU as, `-march=mips1`, as `prussia_iop_rt` does for `start.S`)
//! and linked as `libprussia-iopdebug-asm.a`; exception frame
//! offsets, the stock-vector save slots (0x400/0x410/0x420/0x430) and
//! the branch-delay-slot ordering are preserved exactly.
//!
//! Deviations: none behavioural. Upstream's `iop_dbg_remove` is
//! effectively a no-op because no `orig_iop_*` handler is ever saved
//! (that needs EXCEPMAN export 3, still a TODO upstream); the same
//! dead-restore paths are kept here for 1:1 behaviour.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, FlushDcache, FlushIcache, RegisterDefaultExceptionHandler,
    RegisterPriorityExceptionHandler, RegisterLibraryEntries,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("iopdebug", 1, 0);

// ---- upstream iop_cop0_defs.h / ps2_debug.h constants -------------------

/// `M_IOP_GET_CAUSE_EXCODE`.
const fn cause_excode(cause: u32) -> i32 {
    ((cause >> 2) & 0x1F) as i32
}

/// `IOP_DCIC_TR` (trap enable).
const DCIC_TR: u32 = 0x8000_0000;
/// `IOP_DCIC_DR` (data breakpoints on read).
const DCIC_DR: u32 = 0x0400_0000;
/// `IOP_DCIC_DW` (data breakpoints on write).
const DCIC_DW: u32 = 0x0800_0000;
/// `IOP_DCIC_DAE` (data address breakpoints).
const DCIC_DAE: u32 = 0x0200_0000;
/// `IOP_DCIC_PCE` (instruction breakpoints).
const DCIC_PCE: u32 = 0x0100_0000;
/// `IOP_DCIC_DE` (debug enable).
const DCIC_DE: u32 = 0x0080_0000;

/// `IOP_EXCEPTION_BP` (excepman.h).
const IOP_EXCEPTION_BP: i32 = 9;
/// `IOP_EXCEPTION_HDB` (excepman.h).
const IOP_EXCEPTION_HDB: i32 = 15;

/// `_EX_DEF_STACK_SIZE` / `_EX_DBG_STACK_SIZE` (iopdebug_defs.h).
const EX_STACK_SIZE: usize = 4 * 1024;

// ---- assembly entry points (src/iop_dbg_low.S, src/iop_exceptions.S) ---

extern "C" {
    /// `iop_dbg_get_dcic` (iop_dbg_low.S).
    fn iop_dbg_get_dcic() -> u32;
    /// `iop_dbg_set_dcic` (iop_dbg_low.S).
    fn iop_dbg_set_dcic(v: u32);
    /// `iop_dbg_get_bpc` (iop_dbg_low.S).
    fn iop_dbg_get_bpc() -> u32;
    /// `iop_dbg_set_bpc` (iop_dbg_low.S).
    fn iop_dbg_set_bpc(v: u32);
    /// `iop_dbg_get_bpcm` (iop_dbg_low.S).
    fn iop_dbg_get_bpcm() -> u32;
    /// `iop_dbg_set_bpcm` (iop_dbg_low.S).
    fn iop_dbg_set_bpcm(v: u32);
    /// `iop_dbg_get_bda` (iop_dbg_low.S).
    fn iop_dbg_get_bda() -> u32;
    /// `iop_dbg_set_bda` (iop_dbg_low.S).
    fn iop_dbg_set_bda(v: u32);
    /// `iop_dbg_get_bdam` (iop_dbg_low.S).
    fn iop_dbg_get_bdam() -> u32;
    /// `iop_dbg_set_bdam` (iop_dbg_low.S).
    fn iop_dbg_set_bdam(v: u32);
    /// `_iop_dbg_set_bpda` (iop_dbg_low.S).
    fn _iop_dbg_set_bpda(addr: u32, mask: u32, user_mask: u32);
    /// `_iop_dbg_set_bpx` (iop_dbg_low.S).
    fn _iop_dbg_set_bpx(addr: u32, mask: u32, user_mask: u32);
    /// `_iop_ex_def_handler` (iop_exceptions.S).
    fn _iop_ex_def_handler();
    /// `_iop_ex_break_handler` (iop_exceptions.S).
    fn _iop_ex_break_handler();
    /// `_iop_ex_dbg_handler` (iop_exceptions.S).
    fn _iop_ex_dbg_handler();
}

/// `struct IOP_RegFrame` (ps2_debug.h): 0xAC bytes of COP0-visible state.
#[repr(C)]
struct IopRegFrame {
    /// 0x00
    zero: u32,
    /// 0x04
    at: u32,
    /// 0x08
    v0: u32,
    /// 0x0C
    v1: u32,
    /// 0x10
    a0: u32,
    /// 0x14
    a1: u32,
    /// 0x18
    a2: u32,
    /// 0x1C
    a3: u32,
    /// 0x20
    t0: u32,
    /// 0x24
    t1: u32,
    /// 0x28
    t2: u32,
    /// 0x2C
    t3: u32,
    /// 0x30
    t4: u32,
    /// 0x34
    t5: u32,
    /// 0x38
    t6: u32,
    /// 0x3C
    t7: u32,
    /// 0x40
    s0: u32,
    /// 0x44
    s1: u32,
    /// 0x48
    s2: u32,
    /// 0x4C
    s3: u32,
    /// 0x50
    s4: u32,
    /// 0x54
    s5: u32,
    /// 0x58
    s6: u32,
    /// 0x5C
    s7: u32,
    /// 0x60
    t8: u32,
    /// 0x64
    t9: u32,
    /// 0x68
    k0: u32,
    /// 0x6C
    k1: u32,
    /// 0x70
    gp: u32,
    /// 0x74
    sp: u32,
    /// 0x78
    fp: u32,
    /// 0x7C
    ra: u32,
    /// 0x80
    hi: u32,
    /// 0x84
    lo: u32,
    /// 0x88
    bpc: u32,
    /// 0x8C
    bda: u32,
    /// 0x90
    dcic: u32,
    /// 0x94
    badvaddr: u32,
    /// 0x98
    bdam: u32,
    /// 0x9C
    bpcm: u32,
    /// 0xA0
    status: u32,
    /// 0xA4
    cause: u32,
    /// 0xA8
    epc: u32,
}

/// `typedef void (IOP_ExceptionHandler)(IOP_RegFrame *)` (iopdebug.h).
type IopExceptionHandler = extern "C" fn(*const IopRegFrame);

// ---- module state -------------------------------------------------------

#[no_mangle]
static mut iop_exception_handlers: [Option<IopExceptionHandler>; 16] = [None; 16];

/// `u32 _iop_ex_def_stack[_EX_DEF_STACK_SIZE / 4]` (iop_debug.c). The
/// two handler stacks live in BSS and are referenced by absolute
/// address from the assembly trampolines.
#[no_mangle]
static mut _iop_ex_def_stack_buf: [u32; EX_STACK_SIZE / 4] = [0; EX_STACK_SIZE / 4];
/// `u32 _iop_ex_dbg_stack[_EX_DBG_STACK_SIZE / 4]` (iop_debug.c).
#[no_mangle]
static mut _iop_ex_dbg_stack_buf: [u32; EX_STACK_SIZE / 4] = [0; EX_STACK_SIZE / 4];

/// `static int _is_iop_dbg_installed`.
static mut IS_IOP_DBG_INSTALLED: i32 = 0;

/// `IOP_RegFrame _iop_ex_def_frame` (iop_debug.c): written by
/// `_iop_ex_def_handler`/`_iop_ex_break_handler`, exposed through
/// `iop_dbg_get_reg_frames`.
#[no_mangle]
static mut _iop_ex_def_frame: IopRegFrame = unsafe { core::mem::zeroed() };
/// `IOP_RegFrame _iop_ex_dbg_frame` (iop_debug.c): written by
/// `_iop_ex_dbg_handler`.
#[no_mangle]
static mut _iop_ex_dbg_frame: IopRegFrame = unsafe { core::mem::zeroed() };
/// `u32 _iop_ex_def_stack[_EX_DEF_STACK_SIZE / 4]` (iop_debug.c): the
/// default-handler stack, top address taken by `_iop_ex_def_handler`.
#[no_mangle]
static mut _iop_ex_def_stack: [u32; EX_STACK_SIZE / 4] = [0; EX_STACK_SIZE / 4];
/// `u32 _iop_ex_dbg_stack[_EX_DBG_STACK_SIZE / 4]` (iop_debug.c): the
/// hardware-debug handler stack.
#[no_mangle]
static mut _iop_ex_dbg_stack: [u32; EX_STACK_SIZE / 4] = [0; EX_STACK_SIZE / 4];

/// `black_box` accessor for `_is_iop_dbg_installed`: keeping the
/// address materialization in its own `#[inline(never)]` function makes
/// the compiler emit exactly one HI16/LO16 pair, which srxfixup's IRX1
/// mode requires (a read+write of the same static otherwise reuses the
/// `lui` and leaves a bare LO16).
#[inline(never)]
fn installed_ptr() -> *mut i32 {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(IS_IOP_DBG_INSTALLED)) }
}

/// `static void *orig_iop_def_ex_handler` (never assigned: upstream's
/// "todo: preserve original exception handlers here!").
static mut ORIG_IOP_DEF_EX_HANDLER: *mut c_void = core::ptr::null_mut();
/// `static void *orig_iop_break_ex_handler`.
static mut ORIG_IOP_BREAK_EX_HANDLER: *mut c_void = core::ptr::null_mut();
/// `static void *orig_iop_dbg_ex_handler`.
static mut ORIG_IOP_DBG_EX_HANDLER: *mut c_void = core::ptr::null_mut();

// ---- high-level library code (iop_debug.c) ------------------------------

/// `IOP_ExceptionHandler *iop_dbg_get_handler(int cause)`.
#[no_mangle]
pub extern "C" fn iop_dbg_get_handler(cause: i32) -> Option<IopExceptionHandler> {
    if cause < 0 || cause > 15 {
        return None;
    }
    unsafe { iop_exception_handlers[cause as usize] }
}

/// `IOP_ExceptionHandler *iop_dbg_set_handler(int cause, IOP_ExceptionHandler *handler)`.
#[no_mangle]
pub extern "C" fn iop_dbg_set_handler(
    cause: i32,
    handler: Option<IopExceptionHandler>,
) -> Option<IopExceptionHandler> {
    if cause < 0 || cause > 15 {
        return None;
    }
    let old_state = EnterCritical();
    let old = unsafe {
        let slot = &mut iop_exception_handlers[cause as usize];
        let prev = *slot;
        *slot = handler;
        prev
    };
    ExitCritical(old_state);
    old
}

/// `void iop_exception_dispatcher(IOP_RegFrame *frame)` — called by the
/// IOP debug/exception handlers (`_iop_ex_cmn`).
#[no_mangle]
pub extern "C" fn iop_exception_dispatcher(frame: *const IopRegFrame) {
    unsafe {
        let excode = cause_excode((*frame).cause);
        let handler = iop_exception_handlers[excode as usize];
        if let Some(h) = handler {
            h(frame);
        }
    }
}

/// `void iop_dbg_set_bpr(u32 addr, u32 mask, u32 user_mask)`.
#[no_mangle]
pub extern "C" fn iop_dbg_set_bpr(addr: u32, mask: u32, user_mask: u32) {
    unsafe { _iop_dbg_set_bpda(addr, mask, DCIC_DR | user_mask) }
}

/// `void iop_dbg_set_bpw(u32 addr, u32 mask, u32 user_mask)`.
#[no_mangle]
pub extern "C" fn iop_dbg_set_bpw(addr: u32, mask: u32, user_mask: u32) {
    unsafe { _iop_dbg_set_bpda(addr, mask, DCIC_DW | user_mask) }
}

/// `void iop_dbg_set_bpx(u32 addr, u32 mask, u32 user_mask)`.
#[no_mangle]
pub extern "C" fn iop_dbg_set_bpx(addr: u32, mask: u32, user_mask: u32) {
    unsafe { _iop_dbg_set_bpx(addr, mask, user_mask) }
}

/// `void iop_dbg_clr_bpda(void)`.
#[no_mangle]
pub extern "C" fn iop_dbg_clr_bpda() {
    unsafe {
        let mut dcic = iop_dbg_get_dcic();
    dcic &= !(DCIC_DW | DCIC_DR | DCIC_DAE);
        if dcic & DCIC_PCE == 0 {
            dcic = 0;
        }
        iop_dbg_set_dcic(dcic);
    }
}

/// `void iop_dbg_clr_bpx(void)`.
#[no_mangle]
pub extern "C" fn iop_dbg_clr_bpx() {
    unsafe {
        let mut dcic = iop_dbg_get_dcic();
    dcic &= !DCIC_PCE;
        if dcic & DCIC_DAE == 0 {
            dcic = 0;
        }
        iop_dbg_set_dcic(dcic);
    }
}

/// `void iop_dbg_clr_bps(void)`.
#[no_mangle]
pub extern "C" fn iop_dbg_clr_bps() {
    unsafe {
        iop_dbg_set_dcic(0);
        iop_dbg_set_bda(0);
        iop_dbg_set_bdam(0);
        iop_dbg_set_bpc(0);
        iop_dbg_set_bpcm(0);
    }
}

/// `int iop_dbg_install(void)`.
#[no_mangle]
pub extern "C" fn iop_dbg_install() -> i32 {
    unsafe {
        // if already installed, return with an error.
        if *installed_ptr() != 0 {
            return -1;
        }

        // initialize our exception handler pointers.
        for i in 0..16 {
            iop_exception_handlers[i] = None;
        }

        // todo: preserve original exception handlers here!
        // This will require using "EXCEPMAN" export 3..

        // register our "default" exception handler.
        if RegisterDefaultExceptionHandler(_iop_ex_def_handler as *mut c_void) < 0 {
            ORIG_IOP_DEF_EX_HANDLER = core::ptr::null_mut();
            return -2;
        }

        // register our "BREAK" instruction exception handler.
        if RegisterPriorityExceptionHandler(
            IOP_EXCEPTION_BP,
            0,
            _iop_ex_break_handler as *mut c_void,
        ) < 0
        {
            RegisterDefaultExceptionHandler(ORIG_IOP_DEF_EX_HANDLER);
            ORIG_IOP_DEF_EX_HANDLER = core::ptr::null_mut();
            ORIG_IOP_BREAK_EX_HANDLER = core::ptr::null_mut();
            return -3;
        }

        // register our "Hardware DeBug"(aka "Hardware BreakPoint") exception handler.
        if RegisterPriorityExceptionHandler(IOP_EXCEPTION_HDB, 0, _iop_ex_dbg_handler as *mut c_void)
            < 0
        {
            RegisterDefaultExceptionHandler(ORIG_IOP_DEF_EX_HANDLER);
            ORIG_IOP_DEF_EX_HANDLER = core::ptr::null_mut();

            RegisterPriorityExceptionHandler(IOP_EXCEPTION_BP, 0, ORIG_IOP_BREAK_EX_HANDLER);
            ORIG_IOP_BREAK_EX_HANDLER = core::ptr::null_mut();

            ORIG_IOP_DBG_EX_HANDLER = core::ptr::null_mut();
            return -4;
        }

        *installed_ptr() = 1;
    }
    0
}

/// `int iop_dbg_remove(void)`.
#[no_mangle]
pub extern "C" fn iop_dbg_remove() -> i32 {
    unsafe {
        // if not installed, return with an error.
        if *installed_ptr() == 0 {
            return -1;
        }

        if !ORIG_IOP_DEF_EX_HANDLER.is_null() {
            RegisterDefaultExceptionHandler(ORIG_IOP_DEF_EX_HANDLER);
            ORIG_IOP_DEF_EX_HANDLER = core::ptr::null_mut();
        }

        if !ORIG_IOP_BREAK_EX_HANDLER.is_null() {
            RegisterPriorityExceptionHandler(IOP_EXCEPTION_BP, 0, ORIG_IOP_BREAK_EX_HANDLER);
            ORIG_IOP_BREAK_EX_HANDLER = core::ptr::null_mut();
        }

        if !ORIG_IOP_DBG_EX_HANDLER.is_null() {
            RegisterPriorityExceptionHandler(IOP_EXCEPTION_HDB, 0, ORIG_IOP_DBG_EX_HANDLER);
            ORIG_IOP_DBG_EX_HANDLER = core::ptr::null_mut();
        }

        *installed_ptr() = 0;
    }
    0
}

/// `void iop_dbg_get_reg_frames(IOP_RegFrame **def_frame_ptr, IOP_RegFrame **dbg_frame_ptr)`.
#[no_mangle]
pub extern "C" fn iop_dbg_get_reg_frames(
    def_frame_ptr: *mut *const IopRegFrame,
    dbg_frame_ptr: *mut *const IopRegFrame,
) {
    unsafe {
        if !def_frame_ptr.is_null() {
            *def_frame_ptr = core::ptr::addr_of!(_iop_ex_def_frame) as *const IopRegFrame;
        }
        if !dbg_frame_ptr.is_null() {
            *dbg_frame_ptr = core::ptr::addr_of!(_iop_ex_dbg_frame) as *const IopRegFrame;
        }
    }
}

/// `static inline void EnterCritical(u32 *old_state)` (iopdebug_priv.h).
fn EnterCritical() -> u32 {
    let mut state: i32 = 0;
    unsafe {
        CpuSuspendIntr(&mut state);
    }
    state as u32
}

/// `static inline void ExitCritical(u32 old_state)` (iopdebug_priv.h).
fn ExitCritical(old_state: u32) {
    unsafe {
        CpuResumeIntr(old_state as i32);
    }
}

// ---- module entry (main.c) ----------------------------------------------

extern "C" {
    /// `iopdebug` v1.1 export table (defined in asm below).
    static _exp_iopdebug: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_iopdebug))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _start(int argc, char *argv[])`.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        // install IOP debug system.
        if iop_dbg_install() != 0 {
            return MODULE_NO_RESIDENT_END;
        }

        // register our IRX exports.
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            iop_dbg_remove();
            return MODULE_NO_RESIDENT_END;
        }

        FlushIcache();
        FlushDcache();
    }
    MODULE_RESIDENT_END
}

/// `int _stop(int argc, char *argv[])` — export 3, the unload request
/// path (`argc < 0` in ps2sdk's `_start` ABI).
#[no_mangle]
pub extern "C" fn _stop(_argc: i32, _argv: *mut u8) -> i32 {
    if iop_dbg_remove() != 0 {
        // "Failed removing IOP debug handlers!" (upstream printf)
    }
    MODULE_NO_RESIDENT_END
}

// iopdebug v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_iopdebug\n",
    "_exp_iopdebug:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"iopdebug\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _stop\n",
    ".word _retonly\n",
    ".word _retonly\n",
    // 5
    ".word iop_dbg_install\n",
    ".word iop_dbg_remove\n",
    ".word iop_dbg_get_handler\n",
    ".word iop_dbg_set_handler\n",
    ".word iop_dbg_get_reg_frames\n",
    // 10
    ".word iop_dbg_get_dcic\n",
    ".word iop_dbg_set_dcic\n",
    ".word iop_dbg_get_bpc\n",
    ".word iop_dbg_set_bpc\n",
    ".word iop_dbg_get_bpcm\n",
    // 15
    ".word iop_dbg_set_bpcm\n",
    ".word iop_dbg_get_bda\n",
    ".word iop_dbg_set_bda\n",
    ".word iop_dbg_get_bdam\n",
    ".word iop_dbg_set_bdam\n",
    // 20
    ".word iop_dbg_set_bpr\n",
    ".word iop_dbg_set_bpw\n",
    ".word iop_dbg_set_bpx\n",
    ".word iop_dbg_clr_bps\n",
    ".word iop_dbg_clr_bpda\n",
    // 25
    ".word iop_dbg_clr_bpx\n",
    ".word 0\n",
);