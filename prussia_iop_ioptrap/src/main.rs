//! `ioptrap_driver` IOP module (ps2sdk `iop/debug/ioptrap` port, v1.1):
//! IOP exception trap driver. Registers a default exception handler and a
//! hardware-debug (breakpoint) handler that save the full register frame
//! into `__trap_frame`, print it, then dispatch to a per-cause handler
//! table; `dbg_setjmp` turns the next exception into a `longjmp` back to
//! the caller. Exports (`ioptrap` v1.1): `_start` (0), `shutdown` (2),
//! `get_exception_name` (4), `dbg_setjmp` (5), `set_exception_handler`
//! (6), `get_exception_handler` (7), `set_dba`/`set_dbam`/`set_dcic`/
//! `get_dba`/`get_dbam`/`get_dcic` (8..13).
//!
//! Transliteration of `ioptrap.c`, `breakpoint.c` and `handler.S`
//! (AFL 2.0, ps2dev); `handler.S` is assembled by `build.rs`.
//!
//! Deviations: `dbg_setjmp` is a small assembly routine that saves
//! PC/SP/FP/S0-S7/GP in the layout `trap` expects (the old MIPS setjmp
//! layout this module was written against; today's newlib setjmp uses a
//! different order, so importing it would mismatch `trap` anyway); it
//! behaves as upstream intended. `memset` of the handler table is a
//! plain loop (no sysclib import).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    RegisterDefaultExceptionHandler, RegisterPriorityExceptionHandler, RegisterLibraryEntries,
};
use prussia_iop_rt::imports::{printf, IrxExportTable};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("ioptrap_driver", 1, 1);

/// `MODNAME`.
const MODNAME: &[u8] = b"ioptrap_driver";

/// Exception type (`exception_type_t`, ioptrap.h; R3000 table 3.5).
type ExceptionType = i32;

const EXCEPTION_INT: ExceptionType = 0;
const EXCEPTION_MOD: ExceptionType = 1;
const EXCEPTION_TLBL: ExceptionType = 2;
const EXCEPTION_TLBS: ExceptionType = 3;
const EXCEPTION_ADEL: ExceptionType = 4;
const EXCEPTION_ADES: ExceptionType = 5;
const EXCEPTION_IBE: ExceptionType = 6;
const EXCEPTION_DBE: ExceptionType = 7;
const EXCEPTION_SYSCALL: ExceptionType = 8;
const EXCEPTION_BP: ExceptionType = 9;
const EXCEPTION_RI: ExceptionType = 10;
const EXCEPTION_CPU: ExceptionType = 11;
const EXCEPTION_OV: ExceptionType = 12;
const EXCEPTION_RESERVED13: ExceptionType = 13;
const EXCEPTION_RESERVED14: ExceptionType = 14;

/// `struct exception_frame` (ioptrap.h).
#[repr(C)]
pub struct ExceptionFrame {
    /// EPC at the time of the exception.
    pub epc: u32,
    /// Cause register.
    pub cause: u32,
    /// BadVaddr.
    pub badvaddr: u32,
    /// Status register.
    pub sr: u32,
    /// $0..$31.
    pub regs: [u32; 32],
    /// HI.
    pub hi: u32,
    /// LO.
    pub lo: u32,
    /// DCIC (hardware-debug handler only).
    pub dcic: u32,
}

/// `typedef void (*trap_exception_handler_t)(exception_type_t, exception_frame_t *)`.
type TrapExceptionHandler = extern "C" fn(ExceptionType, *mut ExceptionFrame);

/// `static const char *exception_type_name[]`.
static EXCEPTION_TYPE_NAME: [&[u8]; 15] = [
    b"Interrupt\0",
    b"TLB Modification\0",
    b"TLB Miss Load\0",
    b"TLB Miss Store\0",
    b"Address Error Load\0",
    b"Address Error Store\0",
    b"Instruction Bus Error\0",
    b"Data Bus Error\0",
    b"Syscall\0",
    b"Breakpoint\0",
    b"Reserved Instruction\0",
    b"Coprocessor Unusable\0",
    b"Overflow\0",
    b"Reserved 13\0",
    b"Reserved 14\0",
];

/// `exception_frame_t __trap_frame` (filled by handler.S).
#[no_mangle]
static mut __trap_frame: ExceptionFrame = ExceptionFrame {
    epc: 0,
    cause: 0,
    badvaddr: 0,
    sr: 0,
    regs: [0; 32],
    hi: 0,
    lo: 0,
    dcic: 0,
};

extern "C" {
    /// Default exception handler trampoline (handler.S).
    fn def_exc_handler();
    /// Hardware-debug/breakpoint exception handler trampoline (handler.S).
    fn bp_exc_handler();
    /// Export table (defined in asm below).
    static _exp_ioptrap: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_ioptrap))
}

/// `int dbg_jmp_buf_setup`.
#[no_mangle]
static mut dbg_jmp_buf_setup: i32 = 0;
/// `jmp_buf dbg_jmp_buf` (12 words; layout expected by `trap`).
#[no_mangle]
static mut dbg_jmp_buf: [u32; 12] = [0; 12];

/// `black_box` accessor for `dbg_jmp_buf` (one HI16/LO16 pair per use).
#[inline(never)]
fn jmp_buf_ptr() -> *mut [u32; 12] {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(dbg_jmp_buf)) }
}

/// `JUMP_BUF_PC` (index of `$ra` in the saved buffer).
const JUMP_BUF_PC: usize = 0;
/// `JUMP_BUF_SP`.
const JUMP_BUF_SP: usize = 1;
/// `JUMP_BUF_FP`.
const JUMP_BUF_FP: usize = 2;
/// `JUMP_BUF_S0`.
const JUMP_BUF_S0: usize = 3;
/// `JUMP_BUF_S1`.
const JUMP_BUF_S1: usize = 4;
/// `JUMP_BUF_S2`.
const JUMP_BUF_S2: usize = 5;
/// `JUMP_BUF_S3`.
const JUMP_BUF_S3: usize = 6;
/// `JUMP_BUF_S4`.
const JUMP_BUF_S4: usize = 7;
/// `JUMP_BUF_S5`.
const JUMP_BUF_S5: usize = 8;
/// `JUMP_BUF_S6`.
const JUMP_BUF_S6: usize = 9;
/// `JUMP_BUF_S7`.
const JUMP_BUF_S7: usize = 10;
/// `JUMP_BUF_GP`.
const JUMP_BUF_GP: usize = 11;

extern "C" {
    /// Save the caller's registers into `dbg_jmp_buf`, return 0 (asm below).
    fn dbg_setjmp_asm() -> i32;
}

/// `exception_type_t dbg_setjmp()`.
#[no_mangle]
pub extern "C" fn dbg_setjmp() -> ExceptionType {
    let v = unsafe { dbg_setjmp_asm() };
    unsafe {
        if v == 0 {
            dbg_jmp_buf_setup = 1;
        } else {
            dbg_jmp_buf_setup = 0;
        }
    }
    v
}

/// `static trap_exception_handler_t handlers[16]`.
static mut HANDLERS: [Option<TrapExceptionHandler>; 16] = [None; 16];

/// `trap_exception_handler_t set_exception_handler(...)`.
#[no_mangle]
pub extern "C" fn set_exception_handler(
    r#type: ExceptionType,
    handler: Option<TrapExceptionHandler>,
) -> Option<TrapExceptionHandler> {
    unsafe {
        let old = HANDLERS[r#type as usize];
        HANDLERS[r#type as usize] = handler;
        old
    }
}

/// `trap_exception_handler_t get_exception_handler(...)`.
#[no_mangle]
pub extern "C" fn get_exception_handler(r#type: ExceptionType) -> Option<TrapExceptionHandler> {
    unsafe { HANDLERS[r#type as usize] }
}

/// `const char *get_exception_name(exception_type_t type)`.
#[no_mangle]
pub extern "C" fn get_exception_name(r#type: ExceptionType) -> *const u8 {
    EXCEPTION_TYPE_NAME[r#type as usize].as_ptr()
}

/// `TRAP_PRINTF` (variadic `printf`). The zero-argument form goes
/// through `"%s"` so LLVM cannot turn it into a `puts` call (not
/// imported).
macro_rules! trap_printf {
    ($fmt:expr) => {
        // two %s keeps LLVM from folding printf into puts (not imported)
        unsafe { printf(b"%s%s\0".as_ptr(), $fmt.as_ptr(), b"\0".as_ptr()) }
    };
    ($fmt:expr, $($arg:expr),+ $(,)?) => {
        unsafe { printf($fmt.as_ptr(), $($arg),+) }
    };
}

/// `void trap(exception_type_t type, struct exception_frame *ex)` (called
/// from handler.S; must stay `#[no_mangle] extern "C"`).
#[no_mangle]
pub extern "C" fn trap(r#type: ExceptionType, ex: *mut ExceptionFrame) {
    unsafe {
        let ex = &mut *ex;
        if dbg_jmp_buf_setup != 0 {
            let p = &*jmp_buf_ptr();
            // simulate longjmp
            ex.epc = p[JUMP_BUF_PC];
            ex.regs[29] = p[JUMP_BUF_SP];
            ex.regs[30] = p[JUMP_BUF_FP];
            ex.regs[16] = p[JUMP_BUF_S0];
            ex.regs[17] = p[JUMP_BUF_S1];
            ex.regs[18] = p[JUMP_BUF_S2];
            ex.regs[19] = p[JUMP_BUF_S3];
            ex.regs[20] = p[JUMP_BUF_S4];
            ex.regs[21] = p[JUMP_BUF_S5];
            ex.regs[22] = p[JUMP_BUF_S6];
            ex.regs[23] = p[JUMP_BUF_S7];
            ex.regs[28] = p[JUMP_BUF_GP];
            ex.regs[2] = r#type as u32; // return value from setjmp
            return;
        }

        trap_printf!(
            b"ioptrap_driver: IOP Exception : %s\n\0",
            EXCEPTION_TYPE_NAME[r#type as usize].as_ptr(),
        );
        trap_printf!(
            b"ioptrap_driver: EPC=%08x CAUSE=%08x SR=%08x BADVADDR=%08x DCIC=%08x\n\0",
            ex.epc,
            ex.cause,
            ex.sr,
            ex.badvaddr,
            ex.dcic,
        );

        // IOPTRAP_PRINT_MODULE_NAME
        let mut r_addr: u32 = 0;
        let mut module = exception_get_module_name(ex.epc, &mut r_addr);
        if module.is_null() {
            module = exception_get_module_name(ex.regs[31], &mut r_addr);
            if !module.is_null() {
                trap_printf!(
                    b"ioptrap_driver: ra module %s at unreloc offset %08x\n\0",
                    module as u32,
                    r_addr,
                );
            }
        } else {
            trap_printf!(
                b"ioptrap_driver: module %s at unreloc offset %08x\n\0",
                module as u32,
                r_addr,
            );
            module = exception_get_module_name(ex.regs[31], &mut r_addr);
            if !module.is_null() {
                trap_printf!(
                    b"ioptrap_driver: ra module %s at unreloc offset %08x\n\0",
                    module as u32,
                    r_addr,
                );
            }
        }

        let mut i = 0;
        while i != 32 {
            trap_printf!(
                b"ioptrap_driver: r[%02d]=%08x r[%02d]=%08x r[%02d]=%08x r[%02d]=%08x\0",
                i,
                ex.regs[i],
                i + 1,
                ex.regs[i + 1],
                i + 2,
                ex.regs[i + 2],
                i + 3,
                ex.regs[i + 3],
            );
            i += 4;
        }

        if let Some(h) = HANDLERS[r#type as usize] {
            h(r#type, ex);
        }

        if r#type == EXCEPTION_BP {
            ex.dcic = 0;
        } else if ex.cause & (1 << 31) != 0 {
            ex.cause &= !(1u32 << 31); // clear BD
        } else {
            ex.epc += 4;
        }
    }
}

/// `smod_mod_info_t` (ps2link module info entry, at IOP address 0x800).
#[repr(C)]
struct SmodModInfo {
    next: *mut SmodModInfo,
    name: *mut u8,
    version: u16,
    newflags: u16,
    id: u16,
    flags: u16,
    entry: u32,
    gp: u32,
    text_start: u32,
    text_size: u32,
    data_size: u32,
    bss_size: u32,
    unused1: u32,
    unused2: u32,
}

/// `smod_get_next_mod`.
fn smod_get_next_mod(cur_mod: *mut SmodModInfo) -> *mut SmodModInfo {
    if cur_mod.is_null() {
        0x800 as *mut SmodModInfo
    } else {
        unsafe { (*cur_mod).next }
    }
}

/// `ExceptionGetModuleName`.
#[inline(never)]
fn exception_get_module_name(epc: u32, r_epc: &mut u32) -> *mut u8 {
    let mut mod_info: *mut SmodModInfo = core::ptr::null_mut();
    loop {
        mod_info = smod_get_next_mod(mod_info);
        if mod_info.is_null() {
            break;
        }
        unsafe {
            if epc >= (*mod_info).text_start
                && epc <= (*mod_info).text_start.wrapping_add((*mod_info).text_size)
            {
                *r_epc = epc - (*mod_info).text_start;
                return (*mod_info).name;
            }
        }
    }
    core::ptr::null_mut()
}

/// `int shutdown()` (export 2).
#[no_mangle]
pub extern "C" fn shutdown() -> i32 {
    0
}

/// `_retonly` export slot.
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _start(int argc, char *argv[])`.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut u8) -> i32 {
    unsafe {
        if RegisterLibraryEntries(exp_ptr()) != 0 {
            return MODULE_NO_RESIDENT_END;
        }

        for h in HANDLERS.iter_mut() {
            *h = None;
        }

        trap_printf!(b"ioptrap_driver: ioptrap starts.\n\0", 0, 0, 0, 0, 0, 0, 0);
        let mut rv = RegisterDefaultExceptionHandler(def_exc_handler as *mut c_void);
        if rv < 0 {
            trap_printf!(
                b"ioptrap_driver: RegisterDefaultExceptionHandler failed, rv=%d\n\0",
                rv as u32,
                0,
                0,
                0,
                0,
                0,
                0,
            );
            return MODULE_NO_RESIDENT_END;
        }
        rv = RegisterPriorityExceptionHandler(15, 0, bp_exc_handler as *mut c_void);
        if rv < 0 {
            // shouldn't we release the default exception handler here... ?
            trap_printf!(
                b"ioptrap_driver: RegisterDefaultExceptionHandler failed, rv=%d\n\0",
                rv as u32,
                0,
                0,
                0,
                0,
                0,
                0,
            );
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

// COP0 accessors (upstream breakpoint.c with mipscopaccess.h), the
// dbg_setjmp register save, and the ioptrap v1.1 export table.
core::arch::global_asm!(
    ".set push\n",
    ".set noreorder\n",
    ".set noat\n",
    // void set_dba(u32 v)
    ".globl set_dba\nset_dba:\nmtc0 $a0, $5\njr $ra\nnop\n",
    // void set_dbam(u32 v)
    ".globl set_dbam\nset_dbam:\nmtc0 $a0, $9\njr $ra\nnop\n",
    // void set_dcic(u32 v)
    ".globl set_dcic\nset_dcic:\nmtc0 $a0, $7\njr $ra\nnop\n",
    // u32 get_dba(void)
    ".globl get_dba\nget_dba:\nmfc0 $v0, $5\njr $ra\nnop\n",
    // u32 get_dbam(void)
    ".globl get_dbam\nget_dbam:\nmfc0 $v0, $9\njr $ra\nnop\n",
    // u32 get_dcic(void)
    ".globl get_dcic\nget_dcic:\nmfc0 $v0, $7\njr $ra\nnop\n",
    // int dbg_setjmp_asm(void): save PC/SP/FP/S0-S7/GP in the layout
    // `trap` expects, return 0. A later exception rewrites the saved
    // frame so the handler returns here with $v0 = exception type.
    ".globl dbg_setjmp_asm\ndbg_setjmp_asm:\n",
    "lui $t0, %hi(dbg_jmp_buf)\naddiu $t0, $t0, %lo(dbg_jmp_buf)\n",
    "sw $ra, 0($t0)\n",
    "sw $sp, 4($t0)\n",
    "sw $fp, 8($t0)\n",
    "sw $s0, 12($t0)\n",
    "sw $s1, 16($t0)\n",
    "sw $s2, 20($t0)\n",
    "sw $s3, 24($t0)\n",
    "sw $s4, 28($t0)\n",
    "sw $s5, 32($t0)\n",
    "sw $s6, 36($t0)\n",
    "sw $s7, 40($t0)\n",
    "sw $gp, 44($t0)\n",
    "jr $ra\nmove $v0, $zero\n",
    ".set pop\n",
);

// ioptrap v1.1 export table (upstream src/exports.tab).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_ioptrap\n",
    "_exp_ioptrap:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"ioptrap\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word shutdown\n",
    ".word _retonly\n",
    // 4
    ".word get_exception_name\n",
    ".word dbg_setjmp\n",
    ".word set_exception_handler\n",
    ".word get_exception_handler\n",
    ".word set_dba\n",
    ".word set_dbam\n",
    // 10
    ".word set_dcic\n",
    ".word get_dba\n",
    ".word get_dbam\n",
    ".word get_dcic\n",
    ".word 0\n",
);