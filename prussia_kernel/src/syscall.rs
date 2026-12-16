//! Raw EE kernel syscall wrappers.
//!
//! Numbers mirror `__NR_*` in ps2sdk's `ee/kernel/include/syscallnr.h`
//! (Academic Free License 2.0). Calling convention (see ps2sdk
//! `ee/kernel/src/kernel.S`): number in `$3` (`v1`), arguments in
//! `$4..=$7` (`a0..a3`), result in `$2` (`v0`). Negative numbers are the
//! `i*` variants, callable only from interrupt context.

use core::arch::asm;

/// `ResetEE`
pub(crate) const NR_RESET_EE: i32 = 0x01;
/// `SetGsCrt`
pub(crate) const NR_SET_GS_CRT: i32 = 0x02;
/// `KExit`
pub(crate) const NR_KEXIT: i32 = 0x04;
/// `LoadExecPS2`
pub(crate) const NR_LOAD_EXEC_PS2: i32 = 0x06;
/// `ExecPS2`
pub(crate) const NR_EXEC_PS2: i32 = 0x07;
/// `AddSbusIntcHandler`
pub(crate) const NR_ADD_SBUS_INTC_HANDLER: i32 = 0x0a;
/// `RemoveSbusIntcHandler`
pub(crate) const NR_REMOVE_SBUS_INTC_HANDLER: i32 = 0x0b;
/// `Interrupt2Iop`
pub(crate) const NR_INTERRUPT2_IOP: i32 = 0x0c;
/// `SetVTLBRefillHandler`
pub(crate) const NR_SET_VTLB_REFILL_HANDLER: i32 = 0x0d;
/// `SetVCommonHandler`
pub(crate) const NR_SET_V_COMMON_HANDLER: i32 = 0x0e;
/// `SetVInterruptHandler`
pub(crate) const NR_SET_V_INTERRUPT_HANDLER: i32 = 0x0f;
/// `AddIntcHandler`
pub(crate) const NR_ADD_INTC_HANDLER: i32 = 0x10;
/// `RemoveIntcHandler`
pub(crate) const NR_REMOVE_INTC_HANDLER: i32 = 0x11;
/// `AddDmacHandler`
pub(crate) const NR_ADD_DMAC_HANDLER: i32 = 0x12;
/// `RemoveDmacHandler`
pub(crate) const NR_REMOVE_DMAC_HANDLER: i32 = 0x13;
/// `_EnableIntc`
pub(crate) const NR_ENABLE_INTC: i32 = 0x14;
/// `_DisableIntc`
pub(crate) const NR_DISABLE_INTC: i32 = 0x15;
/// `_EnableDmac`
pub(crate) const NR_ENABLE_DMAC: i32 = 0x16;
/// `_DisableDmac`
pub(crate) const NR_DISABLE_DMAC: i32 = 0x17;
/// `_SetAlarm`
pub(crate) const NR_SET_ALARM: i32 = 0x18;
/// `_ReleaseAlarm`
pub(crate) const NR_RELEASE_ALARM: i32 = 0x19;
/// `_iEnableIntc`
pub(crate) const NR_I_ENABLE_INTC: i32 = -0x1a;
/// `_iDisableIntc`
pub(crate) const NR_I_DISABLE_INTC: i32 = -0x1b;
/// `_iEnableDmac`
pub(crate) const NR_I_ENABLE_DMAC: i32 = -0x1c;
/// `_iDisableDmac`
pub(crate) const NR_I_DISABLE_DMAC: i32 = -0x1d;
/// `CreateThread`
pub(crate) const NR_CREATE_THREAD: i32 = 0x20;
/// `DeleteThread`
pub(crate) const NR_DELETE_THREAD: i32 = 0x21;
/// `StartThread`
pub(crate) const NR_START_THREAD: i32 = 0x22;
/// `ExitThread`
pub(crate) const NR_EXIT_THREAD: i32 = 0x23;
/// `ExitDeleteThread`
pub(crate) const NR_EXIT_DELETE_THREAD: i32 = 0x24;
/// `TerminateThread`
pub(crate) const NR_TERMINATE_THREAD: i32 = 0x25;
/// `iTerminateThread`
pub(crate) const NR_I_TERMINATE_THREAD: i32 = -0x26;
/// `ChangeThreadPriority`
pub(crate) const NR_CHANGE_THREAD_PRIORITY: i32 = 0x29;
/// `iChangeThreadPriority`
pub(crate) const NR_I_CHANGE_THREAD_PRIORITY: i32 = -0x2a;
/// `RotateThreadReadyQueue`
pub(crate) const NR_ROTATE_THREAD_READY_QUEUE: i32 = 0x2b;
/// `_iRotateThreadReadyQueue`
pub(crate) const NR_I_ROTATE_THREAD_READY_QUEUE: i32 = -0x2c;
/// `ReleaseWaitThread`
pub(crate) const NR_RELEASE_WAIT_THREAD: i32 = 0x2d;
/// `iReleaseWaitThread`
pub(crate) const NR_I_RELEASE_WAIT_THREAD: i32 = -0x2e;
/// `GetThreadId`
pub(crate) const NR_GET_THREAD_ID: i32 = 0x2f;
/// `ReferThreadStatus`
pub(crate) const NR_REFER_THREAD_STATUS: i32 = 0x30;
/// `iReferThreadStatus`
pub(crate) const NR_I_REFER_THREAD_STATUS: i32 = -0x31;
/// `SleepThread`
pub(crate) const NR_SLEEP_THREAD: i32 = 0x32;
/// `WakeupThread`
pub(crate) const NR_WAKEUP_THREAD: i32 = 0x33;
/// `_iWakeupThread`
pub(crate) const NR_I_WAKEUP_THREAD: i32 = -0x34;
/// `CancelWakeupThread`
pub(crate) const NR_CANCEL_WAKEUP_THREAD: i32 = 0x35;
/// `iCancelWakeupThread`
pub(crate) const NR_I_CANCEL_WAKEUP_THREAD: i32 = -0x36;
/// `SuspendThread`
pub(crate) const NR_SUSPEND_THREAD: i32 = 0x37;
/// `iSuspendThread`
pub(crate) const NR_I_SUSPEND_THREAD: i32 = -0x38;
/// `ResumeThread`
pub(crate) const NR_RESUME_THREAD: i32 = 0x39;
/// `iResumeThread`
pub(crate) const NR_I_RESUME_THREAD: i32 = -0x3a;
/// `SetupThread`
pub(crate) const NR_SETUP_THREAD: i32 = 0x3c;
/// `SetupHeap`
pub(crate) const NR_SETUP_HEAP: i32 = 0x3d;
/// `EndOfHeap`
pub(crate) const NR_END_OF_HEAP: i32 = 0x3e;
/// `CreateSema`
pub(crate) const NR_CREATE_SEMA: i32 = 0x40;
/// `DeleteSema`
pub(crate) const NR_DELETE_SEMA: i32 = 0x41;
/// `SignalSema`
pub(crate) const NR_SIGNAL_SEMA: i32 = 0x42;
/// `iSignalSema`
pub(crate) const NR_I_SIGNAL_SEMA: i32 = -0x43;
/// `WaitSema`
pub(crate) const NR_WAIT_SEMA: i32 = 0x44;
/// `PollSema`
pub(crate) const NR_POLL_SEMA: i32 = 0x45;
/// `iPollSema`
pub(crate) const NR_I_POLL_SEMA: i32 = -0x46;
/// `ReferSemaStatus`
pub(crate) const NR_REFER_SEMA_STATUS: i32 = 0x47;
/// `iReferSemaStatus`
pub(crate) const NR_I_REFER_SEMA_STATUS: i32 = -0x48;
/// `iDeleteSema`
pub(crate) const NR_I_DELETE_SEMA: i32 = -0x49;
/// `CreateEventFlag`
pub(crate) const NR_CREATE_EVENT_FLAG: i32 = 0x50;
/// `DeleteEventFlag`
pub(crate) const NR_DELETE_EVENT_FLAG: i32 = 0x51;
/// `SetEventFlag`
pub(crate) const NR_SET_EVENT_FLAG: i32 = 0x52;
/// `iSetEventFlag`
// ps2sdk's syscallnr.h defines __NR_iSetEventFlag as positive 0x53
// (unlike other i-variants); the EE kernel dispatches it as the
// interrupt-context variant, so match the header value exactly.
pub(crate) const NR_I_SET_EVENT_FLAG: i32 = 0x53;
/// `SetOsdConfigParam`
pub(crate) const NR_SET_OSD_CONFIG_PARAM: i32 = 0x4a;
/// `GetOsdConfigParam`
pub(crate) const NR_GET_OSD_CONFIG_PARAM: i32 = 0x4b;
/// `PutTLBEntry`
pub(crate) const NR_PUT_TLB_ENTRY: i32 = 0x55;
/// `iPutTLBEntry`
pub(crate) const NR_I_PUT_TLB_ENTRY: i32 = -0x55;
/// `_SetTLBEntry`
pub(crate) const NR_SET_TLB_ENTRY: i32 = 0x56;
/// `iSetTLBEntry`
pub(crate) const NR_I_SET_TLB_ENTRY: i32 = -0x56;
/// `GetTLBEntry`
pub(crate) const NR_GET_TLB_ENTRY: i32 = 0x57;
/// `iGetTLBEntry`
pub(crate) const NR_I_GET_TLB_ENTRY: i32 = -0x57;
/// `ProbeTLBEntry`
pub(crate) const NR_PROBE_TLB_ENTRY: i32 = 0x58;
/// `iProbeTLBEntry`
pub(crate) const NR_I_PROBE_TLB_ENTRY: i32 = -0x58;
/// `ExpandScratchPad`
pub(crate) const NR_EXPAND_SCRATCH_PAD: i32 = 0x59;
/// `EnableIntcHandler`
pub(crate) const NR_ENABLE_INTC_HANDLER: i32 = 0x5c;
/// `iEnableIntcHandler`
pub(crate) const NR_I_ENABLE_INTC_HANDLER: i32 = -0x5c;
/// `DisableIntcHandler`
pub(crate) const NR_DISABLE_INTC_HANDLER: i32 = 0x5d;
/// `iDisableIntcHandler`
pub(crate) const NR_I_DISABLE_INTC_HANDLER: i32 = -0x5d;
/// `EnableDmacHandler`
pub(crate) const NR_ENABLE_DMAC_HANDLER: i32 = 0x5e;
/// `iEnableDmacHandler`
pub(crate) const NR_I_ENABLE_DMAC_HANDLER: i32 = -0x5e;
/// `DisableDmacHandler`
pub(crate) const NR_DISABLE_DMAC_HANDLER: i32 = 0x5f;
/// `iDisableDmacHandler`
pub(crate) const NR_I_DISABLE_DMAC_HANDLER: i32 = -0x5f;
/// `GetCop0`
pub(crate) const NR_GET_COP0: i32 = 0x63;
/// `CpuConfig`
pub(crate) const NR_CPU_CONFIG: i32 = 0x66;
/// `iGetCop0`
pub(crate) const NR_I_GET_COP0: i32 = -0x67;
/// `iCpuConfig`
pub(crate) const NR_I_CPU_CONFIG: i32 = -0x6a;
/// `SetOsdConfigParam2`
pub(crate) const NR_SET_OSD_CONFIG_PARAM2: i32 = 0x6e;
/// `_InitTLB`
pub(crate) const NR_INIT_TLB: i32 = 0x82;
/// `_ExecOSD`
pub(crate) const NR_EXEC_OSD: i32 = 0x7b;
/// `GsGetIMR`
pub(crate) const NR_GS_GET_IMR: i32 = 0x70;
/// `GsPutIMR`
pub(crate) const NR_GS_PUT_IMR: i32 = 0x71;
/// `sceSifStopDma`
pub(crate) const NR_SIF_STOP_DMA: i32 = 0x6b;
/// `sceSifDmaStat`
pub(crate) const NR_SIF_DMA_STAT: i32 = 0x76;
/// `isceSifDmaStat`
pub(crate) const NR_I_SIF_DMA_STAT: i32 = -0x76;
/// `sceSifSetDma`
pub(crate) const NR_SIF_SET_DMA: i32 = 0x77;
/// `isceSifSetDma`
pub(crate) const NR_I_SIF_SET_DMA: i32 = -0x77;
/// `sceSifSetDChain`
pub(crate) const NR_SIF_SET_DCHAIN: i32 = 0x78;
/// `isceSifSetDChain`
pub(crate) const NR_I_SIF_SET_DCHAIN: i32 = -0x78;
/// `sceSifSetReg`
pub(crate) const NR_SIF_SET_REG: i32 = 0x79;
/// `sceSifGetReg`
pub(crate) const NR_SIF_GET_REG: i32 = 0x7a;
/// `FlushCache`
pub(crate) const NR_FLUSH_CACHE: i32 = 0x64;
/// `iFlushCache`
pub(crate) const NR_I_FLUSH_CACHE: i32 = -0x68;
/// `GetGsHParam`
pub(crate) const NR_GET_GS_HPARAM: i32 = 0x4c;
/// `GetGsVParam`
pub(crate) const NR_GET_GS_VPARAM: i32 = 0x4d;
/// `_GetGsDxDyOffset`
pub(crate) const NR_GET_GS_DXDY_OFFSET: i32 = 0x80;
/// `SetGsHParam`
pub(crate) const NR_SET_GS_HPARAM: i32 = 0x4e;
/// `SetGsVParam`
pub(crate) const NR_SET_GS_VPARAM: i32 = 0x4f;
/// `KSeg0`
pub(crate) const NR_KSEG0: i32 = 0x60;
/// `EnableCache`
pub(crate) const NR_ENABLE_CACHE: i32 = 0x61;
/// `DisableCache`
pub(crate) const NR_DISABLE_CACHE: i32 = 0x62;
/// `SetCPUTimerHandler`
pub(crate) const NR_SET_CPU_TIMER_HANDLER: i32 = 0x6c;
/// `SetCPUTimer`
pub(crate) const NR_SET_CPU_TIMER: i32 = 0x6d;
/// `GetOsdConfigParam2`
pub(crate) const NR_GET_OSD_CONFIG_PARAM2: i32 = 0x6f;
/// `iGsGetIMR`
pub(crate) const NR_I_GS_GET_IMR: i32 = -0x70;
/// `iGsPutIMR`
pub(crate) const NR_I_GS_PUT_IMR: i32 = -0x71;
/// `SetPgifHandler`
pub(crate) const NR_SET_PGIF_HANDLER: i32 = 0x72;
/// `SetVSyncFlag`
pub(crate) const NR_SET_VSYNC_FLAG: i32 = 0x73;
/// `SetSyscall`
pub(crate) const NR_SET_SYSCALL: i32 = 0x74;
/// `PSMode`
pub(crate) const NR_PS_MODE: i32 = 0x7d;
/// `MachineType`
pub(crate) const NR_MACHINE_TYPE: i32 = 0x7e;
/// `GetMemorySize`
pub(crate) const NR_GET_MEMORY_SIZE: i32 = 0x7f;
/// `SetMemoryMode` (DESR kernels only)
pub(crate) const NR_SET_MEMORY_MODE: i32 = 0x85;
/// `GetMemoryMode` (DESR kernels only)
pub(crate) const NR_GET_MEMORY_MODE: i32 = 0x86;

// The kernel syscall handler clobbers caller-saved registers beyond the
// result in `$2` (observed: `$4` trashed across `SetupHeap`). Every
// wrapper therefore declares all caller-saved MIPS registers as
// clobbered outputs, and argument registers as inout.

/// Syscall with no arguments; result in `$2`.
#[inline]
pub(crate) unsafe fn syscall0(nr: i32) -> i32 {
    let ret: i32;
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder",
        inout("$3") nr => _,
        out("$2") ret,
        out("$4") _, out("$5") _, out("$6") _, out("$7") _,
        out("$8") _, out("$9") _, out("$10") _, out("$11") _,
        out("$12") _, out("$13") _, out("$14") _, out("$15") _,
        out("$24") _, out("$25") _,
        );
    ret
}

/// Syscall with one argument (`$4`); result in `$2`.
#[inline]
pub(crate) unsafe fn syscall1(nr: i32, a0: i32) -> i32 {
    let ret: i32;
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder",
        inout("$3") nr => _,
        inout("$4") a0 => _,
        out("$2") ret,
        out("$5") _, out("$6") _, out("$7") _,
        out("$8") _, out("$9") _, out("$10") _, out("$11") _,
        out("$12") _, out("$13") _, out("$14") _, out("$15") _,
        out("$24") _, out("$25") _,
        );
    ret
}

/// Syscall with two arguments (`$4`, `$5`); result in `$2`.
#[inline]
pub(crate) unsafe fn syscall2(nr: i32, a0: i32, a1: i32) -> i32 {
    let ret: i32;
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder",
        inout("$3") nr => _,
        inout("$4") a0 => _, inout("$5") a1 => _,
        out("$2") ret,
        out("$6") _, out("$7") _,
        out("$8") _, out("$9") _, out("$10") _, out("$11") _,
        out("$12") _, out("$13") _, out("$14") _, out("$15") _,
        out("$24") _, out("$25") _,
        );
    ret
}

/// Syscall with three arguments (`$4..$6`); result in `$2`.
#[inline]
pub(crate) unsafe fn syscall3(nr: i32, a0: i32, a1: i32, a2: i32) -> i32 {
    let ret: i32;
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder",
        inout("$3") nr => _,
        inout("$4") a0 => _, inout("$5") a1 => _, inout("$6") a2 => _,
        out("$2") ret,
        out("$7") _,
        out("$8") _, out("$9") _, out("$10") _, out("$11") _,
        out("$12") _, out("$13") _, out("$14") _, out("$15") _,
        out("$24") _, out("$25") _,
        );
    ret
}

/// Five-argument syscall entry stub (asm below): a real o32
/// function so the compiler places the fifth argument on the
/// stack (`sp+16`) exactly as the kernel handlers expect —
/// placing it from inline asm corrupts the caller's frame or
/// lands at the wrong offset (verified: BIOS handler TLB-missed
/// storing through a misread pointer). Signature mirrors the
/// stub's own o32 frame: `(nr, a0, a1, a2, a3, a4)`.
extern "C" {
    fn _syscall5(nr: i32, a0: i32, a1: i32, a2: i32, a3: i32, a4: i32) -> i32;
}

core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _syscall5\n",
    "_syscall5:\n",
    ".set noreorder\n",
    "addiu $sp, $sp, -16\n",
    "sw $gp, 4($sp)\n",
    "sw $at, 0($sp)\n",
    "lw $8, 32($sp)\n",
    "sw $8, 16($sp)\n",
    "move $3, $4\n",
    "move $4, $5\n",
    "move $5, $6\n",
    "move $6, $7\n",
    "move $7, $8\n",
    "syscall\n",
    "lw $at, 0($sp)\n",
    "lw $gp, 4($sp)\n",
    "addiu $sp, $sp, 16\n",
    "jr $ra\n",
    "nop\n",
    ".set reorder\n",
);

/// Syscall with five arguments; result in `$2` (see `_syscall5`).
#[inline]
pub(crate) unsafe fn syscall5(nr: i32, a0: i32, a1: i32, a2: i32, a3: i32, a4: i32) -> i32 {
    unsafe { _syscall5(nr, a0, a1, a2, a3, a4) }
}

/// Syscall with four arguments (`$4..$7`); result in `$2`.
#[inline]
pub(crate) unsafe fn syscall4(nr: i32, a0: i32, a1: i32, a2: i32, a3: i32) -> i32 {
    let ret: i32;
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder",
        inout("$3") nr => _,
        inout("$4") a0 => _, inout("$5") a1 => _, inout("$6") a2 => _, inout("$7") a3 => _,
        out("$2") ret,
        out("$8") _, out("$9") _, out("$10") _, out("$11") _,
        out("$12") _, out("$13") _, out("$14") _, out("$15") _,
        out("$24") _, out("$25") _,
        );
    ret
}

/// Syscall with no arguments returning a 64-bit value in `$2/$3`.
#[inline]
pub(crate) unsafe fn syscall0_u64(nr: i32) -> (i32, i32) {
    let lo: i32;
    let hi: i32;
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder",
        inout("$3") nr => hi,
        out("$2") lo,
        out("$4") _, out("$5") _, out("$6") _, out("$7") _,
        out("$8") _, out("$9") _, out("$10") _, out("$11") _,
        out("$12") _, out("$13") _, out("$14") _, out("$15") _,
        out("$24") _, out("$25") _);
    (lo, hi)
}

/// Syscall that never returns.
#[inline]
pub(crate) unsafe fn syscall1_noreturn(nr: i32, a0: i32) -> ! {
    asm!(".set noreorder; addiu $sp, $sp, -16; sw $gp, 4($sp); sw $at, 0($sp); syscall; lw $at, 0($sp); lw $gp, 4($sp); addiu $sp, $sp, 16; .set reorder", in("$3") nr, in("$4") a0, options(noreturn));
}
