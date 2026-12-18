//! Raw IOP kernel/library imports (IRX import tables + `extern "C"`
//! declarations). Every function here is the C ps2sdk kernel function
//! of the same name; the safe wrappers in sibling modules document
//! the mapping. Ordinals and table versions mirror the ps2sdk
//! headers (`iop/system/{threadman,intrman,loadcore,sysmem}/include`).

use core::ffi::{c_char, c_int, c_uint, c_void};

/// `iop_sys_clock_t` (thbase.h): 64-bit kernel system clock.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct SysClock {
    /// Low word.
    pub lo: u32,
    /// High word.
    pub hi: u32,
}

/// `struct irx_import_table` (irx.h): a consumer's import
/// table as linked into IOP memory by loadcore.
#[repr(C)]
pub struct IrxImportTable {
    /// Table magic.
    pub magic: u32,
    /// Next table in the library's caller chain.
    pub next: *mut IrxImportTable,
    /// Table version word.
    pub version: u16,
    /// Mode word.
    pub mode: u16,
    /// Library name (8 bytes).
    pub name: [u8; 8],
    // Import stubs follow (`irx_import_stub` pairs).
}

/// `struct irx_import_stub` (irx.h): one import stub word
/// pair (`jump` instruction + ordinal).
#[repr(C)]
pub struct IrxImportStub {
    /// Jump instruction word (patched by loadcore/relirk).
    pub jump: u32,
    /// Export ordinal.
    pub fno: u16,
    /// `ori_zero` halfword (constant 0).
    pub ori_zero: u16,
}

/// `struct _iop_library` (loadcore.h): a registered library
/// entry in the loader's chains.
#[repr(C)]
pub struct IopLibrary {
    /// Previous library in the chain.
    pub prev: *mut IopLibrary,
    /// Import tables of consumers linked against this library.
    pub caller: *mut IrxImportTable,
    /// Version word (`(major << 8) | minor`).
    pub version: u16,
    /// Flags word.
    pub flags: u16,
    /// Library name (8 bytes, NUL-padded).
    pub name: [u8; 8],
    // Export function pointers follow.
}

/// `ModuleInfo_t` (loadcore.h): one loaded module image entry.
#[repr(C)]
pub struct ModuleInfo {
    /// Next module in the chain.
    pub next: *mut ModuleInfo,
    /// Module name.
    pub name: *const c_char,
    /// Version word.
    pub version: u16,
    /// Newer flags word.
    pub newflags: u16,
    /// Module id.
    pub id: u16,
    /// Flags word.
    pub flags: u16,
    /// `_start` address.
    pub entry: u32,
    /// `gp` value.
    pub gp: u32,
    /// Text segment start.
    pub text_start: u32,
    /// Text segment size.
    pub text_size: u32,
    /// Data segment size.
    pub data_size: u32,
    /// BSS size.
    pub bss_size: u32,
    /// Unused words.
    pub unused1: u32,
    /// Unused words.
    pub unused2: u32,
}

/// `lc_internals_t` (loadcore.h): loader internal chains
/// (only the leading fields are stable across versions).
#[repr(C)]
pub struct LcInternals {
    /// Tail of the library-entry chain.
    pub let_next: *mut IopLibrary,
    /// Head of the library-entry chain.
    pub let_prev: *mut IopLibrary,
    /// Tail of the module-description chain.
    pub mda_next: *mut c_void,
    /// Head of the module-description chain.
    pub mda_prev: *mut c_void,
    /// Head of the module-image chain.
    pub image_info: *mut ModuleInfo,
    /// Loaded module count.
    pub module_count: c_int,
    /// Module index counter.
    pub module_index: c_int,
}

extern "C" {
    // ---- thbase (threadman) ----
    /// `GetThreadCtx` (thbase ordinal 3, xthbase): pointer to
    /// the threadman internal context block (opaque here).
    pub fn GetThreadCtx() -> *mut c_void;
    /// `CreateThread` (thbase ordinal 4).
    pub fn CreateThread(param: *mut c_void) -> c_int;
    /// `DeleteThread` (5).
    pub fn DeleteThread(thread_id: c_int) -> c_int;
    /// `StartThread` (6).
    pub fn StartThread(thread_id: c_int, param: *mut c_void) -> c_int;
    /// `StartThreadArgs` (7).
    pub fn StartThreadArgs(thread_id: c_int, args: c_int, argp: *mut c_void) -> c_int;
    /// `TerminateThread` (10; the stub previously carried
    /// ordinal 7 = StartThreadArgs — fixed in the 2026-12-16
    /// mechanical audit against threadman exports.tab).
    pub fn TerminateThread(thread_id: c_int) -> c_int;
    /// `iTerminateThread` (11).
    pub fn iTerminateThread(thread_id: c_int) -> c_int;
    /// `DisableDispatchThread` (12).
    pub fn DisableDispatchThread() -> c_int;
    /// `EnableDispatchThread` (13).
    pub fn EnableDispatchThread() -> c_int;
    /// `ExitThread` (8): never returns.
    pub fn ExitThread() -> !;
    /// `ExitDeleteThread` (9): never returns.
    pub fn ExitDeleteThread() -> !;
    /// `ChangeThreadPriority` (14).
    pub fn ChangeThreadPriority(thread_id: c_int, priority: c_int) -> c_int;
    /// `GetThreadId` (20).
    pub fn GetThreadId() -> c_int;
    /// `CheckThreadStack` (21): free stack bytes of the current thread.
    pub fn CheckThreadStack() -> c_int;
    /// `ReferThreadStatus` (22).
    pub fn ReferThreadStatus(thread_id: c_int, info: *mut c_void) -> c_int;
    /// `iReferThreadStatus` (23).
    pub fn iReferThreadStatus(thread_id: c_int, info: *mut c_void) -> c_int;
    /// `SleepThread` (24).
    pub fn SleepThread() -> c_int;
    /// `WakeupThread` (25).
    pub fn WakeupThread(thread_id: c_int) -> c_int;
    /// `iWakeupThread` (26).
    pub fn iWakeupThread(thread_id: c_int) -> c_int;
    /// `iCancelWakeupThread` (28).
    pub fn iCancelWakeupThread(thread_id: c_int) -> c_int;
    /// `DelayThread` (33): suspend the calling thread for `usec`.
    pub fn DelayThread(usec: c_uint) -> c_int;
    /// `GetSystemTime` (34).
    pub fn GetSystemTime(sys_clock: *mut SysClock) -> c_int;
    /// `SetAlarm` (35).
    pub fn SetAlarm(
        sys_clock: *const SysClock,
        alarm_cb: extern "C" fn(*mut c_void) -> c_uint,
        arg: *mut c_void,
    ) -> c_int;
    /// `iSetAlarm` (36).
    pub fn iSetAlarm(
        sys_clock: *const SysClock,
        alarm_cb: extern "C" fn(*mut c_void) -> c_uint,
        arg: *mut c_void,
    ) -> c_int;
    /// `CancelAlarm` (37).
    pub fn CancelAlarm(alarm_cb: extern "C" fn(*mut c_void) -> c_uint, arg: *mut c_void) -> c_int;
    /// `iCancelAlarm` (38).
    pub fn iCancelAlarm(alarm_cb: extern "C" fn(*mut c_void) -> c_uint, arg: *mut c_void) -> c_int;
    /// `USec2SysClock` (39).
    pub fn USec2SysClock(usec: c_uint, sys_clock: *mut SysClock);
    /// `SysClock2USec` (40).
    pub fn SysClock2USec(sys_clock: *const SysClock, sec: *mut c_uint, usec: *mut c_uint);
    /// `GetSystemStatusFlag` (41).
    pub fn GetSystemStatusFlag() -> c_int;
    /// `RotateThreadReadyQueue` (16).
    pub fn RotateThreadReadyQueue(priority: c_int) -> c_int;
    /// `iRotateThreadReadyQueue` (17).
    pub fn iRotateThreadReadyQueue(priority: c_int) -> c_int;
    /// `ReleaseWaitThread` (18).
    pub fn ReleaseWaitThread(thread_id: c_int) -> c_int;
    /// `iReleaseWaitThread` (19).
    pub fn iReleaseWaitThread(thread_id: c_int) -> c_int;
    /// `CancelWakeupThread` (27).
    pub fn CancelWakeupThread(thread_id: c_int) -> c_int;
    /// `SuspendThread` (29).
    pub fn SuspendThread(thread_id: c_int) -> c_int;
    /// `iSuspendThread` (30).
    pub fn iSuspendThread(thread_id: c_int) -> c_int;
    /// `ResumeThread` (31).
    pub fn ResumeThread(thread_id: c_int) -> c_int;
    /// `iResumeThread` (32).
    pub fn iResumeThread(thread_id: c_int) -> c_int;
    /// `GetThreadCurrentPriority` (42, xthbase).
    pub fn GetThreadCurrentPriority() -> c_int;
    /// `GetSystemTimeLow` (43, xthbase).
    pub fn GetSystemTimeLow() -> c_uint;
    /// `ReferSystemStatus` (44, xthbase).
    pub fn ReferSystemStatus(info: *mut c_void, size: usize) -> c_int;

    // ---- thsemap ----
    /// `CreateSema` (thsemap ordinal 4). Param is `iop_sema_t*`.
    pub fn CreateSema(param: *const c_void) -> c_int;
    /// `DeleteSema` (5).
    pub fn DeleteSema(sema_id: c_int) -> c_int;
    /// `SignalSema` (6).
    pub fn SignalSema(sema_id: c_int) -> c_int;
    /// `iSignalSema` (7).
    pub fn iSignalSema(sema_id: c_int) -> c_int;
    /// `WaitSema` (8).
    pub fn WaitSema(sema_id: c_int) -> c_int;
    /// `PollSema` (9).
    pub fn PollSema(sema_id: c_int) -> c_int;
    /// `ReferSemaStatus` (11).
    pub fn ReferSemaStatus(sema_id: c_int, info: *mut c_void) -> c_int;
    /// `iReferSemaStatus` (12).
    pub fn iReferSemaStatus(sema_id: c_int, info: *mut c_void) -> c_int;

    // ---- thevent ----
    /// `CreateEventFlag` (thevent ordinal 4). Param is `iop_event_t*`.
    pub fn CreateEventFlag(param: *const c_void) -> c_int;
    /// `DeleteEventFlag` (5).
    pub fn DeleteEventFlag(ef_id: c_int) -> c_int;
    /// `SetEventFlag` (6).
    pub fn SetEventFlag(ef_id: c_int, bits: c_uint) -> c_int;
    /// `iSetEventFlag` (7).
    pub fn iSetEventFlag(ef_id: c_int, bits: c_uint) -> c_int;
    /// `ClearEventFlag` (8).
    pub fn ClearEventFlag(ef_id: c_int, bits: c_uint) -> c_int;
    /// `iClearEventFlag` (9).
    pub fn iClearEventFlag(ef_id: c_int, bits: c_uint) -> c_int;
    /// `WaitEventFlag` (10).
    pub fn WaitEventFlag(ef_id: c_int, bits: c_uint, wait_type: c_int, resbits: *mut c_uint) -> c_int;
    /// `PollEventFlag` (11).
    pub fn PollEventFlag(ef_id: c_int, bits: c_uint, wait_type: c_int, resbits: *mut c_uint) -> c_int;
    /// `ReferEventFlagStatus` (13). Info is an `iop_event_info_t`.
    pub fn ReferEventFlagStatus(ef_id: c_int, info: *mut c_void) -> c_int;
    /// `iReferEventFlagStatus` (14).
    pub fn iReferEventFlagStatus(ef_id: c_int, info: *mut c_void) -> c_int;

    // ---- thmsgbx ----
    /// `CreateMbx` (thmsgbx ordinal 4). Param is `iop_mbx_t*`.
    pub fn CreateMbx(param: *const c_void) -> c_int;
    /// `DeleteMbx` (5).
    pub fn DeleteMbx(mbx_id: c_int) -> c_int;
    /// `SendMbx` (6).
    pub fn SendMbx(mbx_id: c_int, msg: *mut c_void) -> c_int;
    /// `iSendMbx` (7).
    pub fn iSendMbx(mbx_id: c_int, msg: *mut c_void) -> c_int;
    /// `ReceiveMbx` (8).
    pub fn ReceiveMbx(mbx_id: c_int, msg: *mut *mut c_void, flag: c_int) -> c_int;
    /// `PollMbx` (9).
    pub fn PollMbx(mbx_id: c_int, msg: *mut *mut c_void) -> c_int;
    /// `ReferMbxStatus` (11).
    pub fn ReferMbxStatus(mbx_id: c_int, info: *mut c_void) -> c_int;
    /// `iReferMbxStatus` (12).
    pub fn iReferMbxStatus(mbx_id: c_int, info: *mut c_void) -> c_int;

    // ---- intrman ----
    /// `RegisterIntrHandler` (intrman ordinal 4).
    pub fn RegisterIntrHandler(irq: c_int, mode: c_int, handler: *const c_void, arg: *mut c_void) -> c_int;
    /// `ReleaseIntrHandler` (5).
    pub fn ReleaseIntrHandler(irq: c_int, handler: *const c_void, arg: *mut c_void) -> c_int;
    /// `EnableIntr` (6).
    pub fn EnableIntr(irq: c_int) -> c_int;
    /// `DisableIntr` (7).
    pub fn DisableIntr(irq: c_int) -> c_int;
    /// `CpuDisableIntr` (8).
    pub fn CpuDisableIntr() -> c_int;
    /// `CpuEnableIntr` (9).
    pub fn CpuEnableIntr() -> c_int;
    /// `CpuSuspendIntr` (17).
    pub fn CpuSuspendIntr(state: *mut c_int) -> c_int;
    /// `CpuResumeIntr` (18).
    pub fn CpuResumeIntr(state: c_int) -> c_int;
    /// `QueryIntrContext` (23): nonzero inside an interrupt handler.
    pub fn QueryIntrContext() -> c_int;
    /// `GetIntrmanInternalData` (3, xtimrman-era intrman data).
    pub fn GetIntrmanInternalData() -> *mut c_void;
    /// `CpuInvokeInKmode` (14): invoke `function` in kernel mode
    /// with the trailing variadic args (single-arg form here).
    pub fn CpuInvokeInKmode(function: *const c_void, arg: *mut c_void) -> c_int;
    /// `CpuInvokeInKmode` with a variadic tail (o32: extra args in
    /// a1..a3 are forwarded to `function`).
    #[allow(clashing_extern_declarations)]
    #[link_name = "CpuInvokeInKmode"]
    pub fn CpuInvokeInKmodeVa(function: *const c_void, ...) -> c_int;
    /// `DisableDispatchIntr` (15).
    pub fn DisableDispatchIntr(irq: c_int);
    /// `EnableDispatchIntr` (16).
    pub fn EnableDispatchIntr(irq: c_int);
    /// `QueryIntrStack` (24): returns the current interrupt
    /// stack pointer value (upstream stores through `sp` in
    /// some builds; the int return is the stack top).
    pub fn QueryIntrStack(sp: *mut c_void) -> c_int;
    /// `iCatchMultiIntr` (25).
    pub fn iCatchMultiIntr() -> c_int;
    /// `SetNewCtxCb` (28).
    pub fn SetNewCtxCb(cb: *mut c_void);
    /// `ResetNewCtxCb` (29).
    pub fn ResetNewCtxCb();
    /// `SetShouldPreemptCb` (30).
    pub fn SetShouldPreemptCb(cb: *mut c_void);
    /// `ResetShouldPreemptCb` (31).
    pub fn ResetShouldPreemptCb();

    // ---- loadcore ----
    /// `GetLoadcoreInternalData` (loadcore ordinal 3): the
    /// loader's internal library/module chains.
    pub fn GetLoadcoreInternalData() -> *mut LcInternals;
    /// `FlushIcache` (loadcore ordinal 4).
    pub fn FlushIcache() -> c_int;
    /// `FlushDcache` (5).
    pub fn FlushDcache() -> c_int;
    /// `RegisterLibraryEntries` (6): register an export table;
    /// nonzero on failure.
    pub fn RegisterLibraryEntries(
        exports: *const prussia_iop_rt::imports::IrxExportTable,
    ) -> c_int;
    /// `ReleaseLibraryEntries` (7): unregister an export table.
    pub fn ReleaseLibraryEntries(
        exports: *const prussia_iop_rt::imports::IrxExportTable,
    ) -> c_int;
    /// `QueryBootMode` (12): boot-mode words, or null.
    pub fn QueryBootMode(mode: c_int) -> *mut c_int;

    // ---- sysmem ----
    /// `AllocSysMemory` (sysmem ordinal 4).
    pub fn AllocSysMemory(mode: c_int, size: c_int, ptr: *mut c_void) -> *mut c_void;
    /// `FreeSysMemory` (5).
    pub fn FreeSysMemory(ptr: *mut c_void) -> c_int;
    /// `QueryMemSize` (6).
    pub fn QueryMemSize() -> c_uint;
    /// `QueryMaxFreeMemSize` (7).
    pub fn QueryMaxFreeMemSize() -> c_uint;
    /// `QueryTotalFreeMemSize` (8).
    pub fn QueryTotalFreeMemSize() -> c_uint;
    /// `QueryBlockTopAddress` (9).
    pub fn QueryBlockTopAddress(address: *mut c_void) -> *mut c_void;
    /// `QueryBlockSize` (10).
    pub fn QueryBlockSize(address: *mut c_void) -> c_int;
    /// `GetSysMemoryInfo` (11, xsysmem).
    pub fn GetSysMemoryInfo(flag: c_int, info: *mut c_void);
    /// `GetSysmemInternalData` (3).
    pub fn GetSysmemInternalData() -> *mut c_void;
    /// `Kprintf` (14): IOP kernel printf (variadic).
    pub fn Kprintf(fmt: *const u8, ...) -> c_int;
    /// `KprintfSet` (15): install a kernel-printf handler.
    pub fn KprintfSet(handler: *mut c_void, context: *mut c_void);
    /// `prnt` (sysclib ordinal 18): kernel printf engine. `cb` is
    /// `void (*)(void *context, int chr)`.
    pub fn prnt(
        cb: *mut c_void,
        context: *mut c_void,
        fmt: *const u8,
        ap: *mut c_void,
    ) -> c_int;

    // ---- ioman (device drivers) ----
    /// `AddDrv` (ioman ordinal 20). Param is `iop_device_t*`.
    pub fn AddDrv(device: *const c_void) -> c_int;
    /// `DelDrv` (21).
    pub fn DelDrv(name: *const u8) -> c_int;

    // ---- ioman_mod (user-side file operations, ioman.h) ----
    /// `io_open` (ioman ordinal 4).
    pub fn io_open(name: *const u8, mode: c_int) -> c_int;
    /// `io_close` (5).
    pub fn io_close(fd: c_int) -> c_int;
    /// `io_read` (6).
    pub fn io_read(fd: c_int, ptr: *mut c_void, size: c_uint) -> c_int;
    /// `io_write` (7).
    pub fn io_write(fd: c_int, ptr: *const c_void, size: c_uint) -> c_int;
    /// `io_lseek` (8).
    pub fn io_lseek(fd: c_int, pos: c_int, mode: c_int) -> c_int;
    /// `io_ioctl` (9).
    pub fn io_ioctl(fd: c_int, arg: c_uint, param: *mut c_void) -> c_int;
    /// `io_remove` (10).
    pub fn io_remove(name: *const u8) -> c_int;
    /// `io_mkdir` (11).
    pub fn io_mkdir(path: *const u8) -> c_int;
    /// `io_rmdir` (12).
    pub fn io_rmdir(path: *const u8) -> c_int;
    /// `io_dopen` (13).
    pub fn io_dopen(path: *const u8, mode: c_int) -> c_int;
    /// `io_dclose` (14).
    pub fn io_dclose(fd: c_int) -> c_int;
    /// `io_dread` (15); buffer is an `IoDirent`.
    pub fn io_dread(fd: c_int, buf: *mut c_void) -> c_int;
    /// `io_getstat` (16); buffer is an `IoStat`.
    pub fn io_getstat(name: *const u8, stat: *mut c_void) -> c_int;
    /// `io_chstat` (17).
    pub fn io_chstat(name: *const u8, stat: *const c_void, statmask: c_uint) -> c_int;
    /// `io_format` (18).
    pub fn io_format(dev: *const u8) -> c_int;
    /// `io_AddDrv` (20): same entry as `AddDrv` under the `ioman_mod` name.
    pub fn io_AddDrv(device: *const c_void) -> c_int;
    /// `io_DelDrv` (21): same entry as `DelDrv`.
    pub fn io_DelDrv(name: *const u8) -> c_int;
}

// IRX import tables. Each stub word pair encodes (jr $ra, ordinal);
// the loadcore patches the jump word at load time.

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_thbase\n_imp_thbase:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"thbase\\0\\0\"\n",
    ".globl GetThreadCtx\nGetThreadCtx:\n.word 0x03e00008\n.word 0x24000003\n",
    ".globl CreateThread\nCreateThread:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteThread\nDeleteThread:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl StartThread\nStartThread:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl StartThreadArgs\nStartThreadArgs:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl TerminateThread\nTerminateThread:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl iTerminateThread\niTerminateThread:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl DisableDispatchThread\nDisableDispatchThread:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl EnableDispatchThread\nEnableDispatchThread:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl ExitThread\nExitThread:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl ExitDeleteThread\nExitDeleteThread:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl ChangeThreadPriority\nChangeThreadPriority:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl GetThreadId\nGetThreadId:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl CheckThreadStack\nCheckThreadStack:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl ReferThreadStatus\nReferThreadStatus:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl iReferThreadStatus\niReferThreadStatus:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl SleepThread\nSleepThread:\n.word 0x03e00008\n.word 0x24000018\n",
    ".globl WakeupThread\nWakeupThread:\n.word 0x03e00008\n.word 0x24000019\n",
    ".globl iWakeupThread\niWakeupThread:\n.word 0x03e00008\n.word 0x2400001a\n",
    ".globl iCancelWakeupThread\niCancelWakeupThread:\n.word 0x03e00008\n.word 0x2400001c\n",
    ".globl DelayThread\nDelayThread:\n.word 0x03e00008\n.word 0x24000021\n",
    ".globl GetSystemTime\nGetSystemTime:\n.word 0x03e00008\n.word 0x24000022\n",
    ".globl SetAlarm\nSetAlarm:\n.word 0x03e00008\n.word 0x24000023\n",
    ".globl iSetAlarm\niSetAlarm:\n.word 0x03e00008\n.word 0x24000024\n",
    ".globl CancelAlarm\nCancelAlarm:\n.word 0x03e00008\n.word 0x24000025\n",
    ".globl iCancelAlarm\niCancelAlarm:\n.word 0x03e00008\n.word 0x24000026\n",
    ".globl USec2SysClock\nUSec2SysClock:\n.word 0x03e00008\n.word 0x24000027\n",
    ".globl SysClock2USec\nSysClock2USec:\n.word 0x03e00008\n.word 0x24000028\n",
    ".globl GetSystemStatusFlag\nGetSystemStatusFlag:\n.word 0x03e00008\n.word 0x24000029\n",
    ".globl RotateThreadReadyQueue\nRotateThreadReadyQueue:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl iRotateThreadReadyQueue\niRotateThreadReadyQueue:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl ReleaseWaitThread\nReleaseWaitThread:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl iReleaseWaitThread\niReleaseWaitThread:\n.word 0x03e00008\n.word 0x24000013\n",
    ".globl CancelWakeupThread\nCancelWakeupThread:\n.word 0x03e00008\n.word 0x2400001b\n",
    ".globl SuspendThread\nSuspendThread:\n.word 0x03e00008\n.word 0x2400001d\n",
    ".globl iSuspendThread\niSuspendThread:\n.word 0x03e00008\n.word 0x2400001e\n",
    ".globl ResumeThread\nResumeThread:\n.word 0x03e00008\n.word 0x2400001f\n",
    ".globl iResumeThread\niResumeThread:\n.word 0x03e00008\n.word 0x24000020\n",
    ".globl GetThreadCurrentPriority\nGetThreadCurrentPriority:\n.word 0x03e00008\n.word 0x2400002a\n",
    ".globl GetSystemTimeLow\nGetSystemTimeLow:\n.word 0x03e00008\n.word 0x2400002b\n",
    ".globl ReferSystemStatus\nReferSystemStatus:\n.word 0x03e00008\n.word 0x2400002c\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_thsemap\n_imp_thsemap:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0102\n.short 0\n.ascii \"thsemap\\0\"\n",
    ".globl CreateSema\nCreateSema:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteSema\nDeleteSema:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl SignalSema\nSignalSema:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl iSignalSema\niSignalSema:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl WaitSema\nWaitSema:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl PollSema\nPollSema:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl ReferSemaStatus\nReferSemaStatus:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl iReferSemaStatus\niReferSemaStatus:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_thevent\n_imp_thevent:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"thevent\\0\"\n",
    ".globl CreateEventFlag\nCreateEventFlag:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteEventFlag\nDeleteEventFlag:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl SetEventFlag\nSetEventFlag:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl iSetEventFlag\niSetEventFlag:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl ClearEventFlag\nClearEventFlag:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl iClearEventFlag\niClearEventFlag:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl WaitEventFlag\nWaitEventFlag:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl PollEventFlag\nPollEventFlag:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl ReferEventFlagStatus\nReferEventFlagStatus:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl iReferEventFlagStatus\niReferEventFlagStatus:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_thmsgbx\n_imp_thmsgbx:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"thmsgbx\\0\"\n",
    ".globl CreateMbx\nCreateMbx:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteMbx\nDeleteMbx:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl SendMbx\nSendMbx:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl iSendMbx\niSendMbx:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl ReceiveMbx\nReceiveMbx:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl PollMbx\nPollMbx:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl ReferMbxStatus\nReferMbxStatus:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl iReferMbxStatus\niReferMbxStatus:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_intrman\n_imp_intrman:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0102\n.short 0\n.ascii \"intrman\\0\"\n",
    ".globl RegisterIntrHandler\nRegisterIntrHandler:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl ReleaseIntrHandler\nReleaseIntrHandler:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl EnableIntr\nEnableIntr:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl DisableIntr\nDisableIntr:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl CpuDisableIntr\nCpuDisableIntr:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl CpuEnableIntr\nCpuEnableIntr:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl CpuSuspendIntr\nCpuSuspendIntr:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl CpuResumeIntr\nCpuResumeIntr:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl QueryIntrContext\nQueryIntrContext:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl GetIntrmanInternalData\nGetIntrmanInternalData:\n.word 0x03e00008\n.word 0x24000003\n",
    ".globl CpuInvokeInKmode\nCpuInvokeInKmode:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl DisableDispatchIntr\nDisableDispatchIntr:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl EnableDispatchIntr\nEnableDispatchIntr:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl QueryIntrStack\nQueryIntrStack:\n.word 0x03e00008\n.word 0x24000018\n",
    ".globl iCatchMultiIntr\niCatchMultiIntr:\n.word 0x03e00008\n.word 0x24000019\n",
    ".globl SetNewCtxCb\nSetNewCtxCb:\n.word 0x03e00008\n.word 0x2400001c\n",
    ".globl ResetNewCtxCb\nResetNewCtxCb:\n.word 0x03e00008\n.word 0x2400001d\n",
    ".globl SetShouldPreemptCb\nSetShouldPreemptCb:\n.word 0x03e00008\n.word 0x2400001e\n",
    ".globl ResetShouldPreemptCb\nResetShouldPreemptCb:\n.word 0x03e00008\n.word 0x2400001f\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_loadcore\n_imp_loadcore:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"loadcore\"\n",
    ".globl GetLoadcoreInternalData\nGetLoadcoreInternalData:\n.word 0x03e00008\n.word 0x24000003\n",
    ".globl FlushIcache\nFlushIcache:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl FlushDcache\nFlushDcache:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl RegisterLibraryEntries\nRegisterLibraryEntries:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl ReleaseLibraryEntries\nReleaseLibraryEntries:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl QueryBootMode\nQueryBootMode:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_sysmem\n_imp_sysmem:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"sysmem\\0\\0\"\n",
    ".globl AllocSysMemory\nAllocSysMemory:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl FreeSysMemory\nFreeSysMemory:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl QueryMemSize\nQueryMemSize:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl QueryMaxFreeMemSize\nQueryMaxFreeMemSize:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl QueryTotalFreeMemSize\nQueryTotalFreeMemSize:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl Kprintf\nKprintf:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl KprintfSet\nKprintfSet:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl QueryBlockTopAddress\nQueryBlockTopAddress:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl QueryBlockSize\nQueryBlockSize:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl GetSysMemoryInfo\nGetSysMemoryInfo:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl GetSysmemInternalData\nGetSysmemInternalData:\n.word 0x03e00008\n.word 0x24000003\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_ioman\n_imp_ioman:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"ioman\\0\\0\\0\"\n",
    ".globl AddDrv\nAddDrv:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl DelDrv\nDelDrv:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl io_open\nio_open:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl io_close\nio_close:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl io_read\nio_read:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl io_write\nio_write:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl io_lseek\nio_lseek:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl io_ioctl\nio_ioctl:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl io_remove\nio_remove:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl io_mkdir\nio_mkdir:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl io_rmdir\nio_rmdir:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl io_dopen\nio_dopen:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl io_dclose\nio_dclose:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl io_dread\nio_dread:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl io_getstat\nio_getstat:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl io_chstat\nio_chstat:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl io_format\nio_format:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl io_AddDrv\nio_AddDrv:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl io_DelDrv\nio_DelDrv:\n.word 0x03e00008\n.word 0x24000015\n",
    ".word 0, 0\n",
);

extern "C" {
    /// `CreateHeap` (heaplib ordinal 4).
    pub fn CreateHeap(heapblocksize: c_int, flag: c_int) -> *mut c_void;
    /// `DeleteHeap` (5).
    pub fn DeleteHeap(heap: *mut c_void);
    /// `AllocHeapMemory` (6).
    pub fn AllocHeapMemory(heap: *mut c_void, nbytes: usize) -> *mut c_void;
    /// `FreeHeapMemory` (7).
    pub fn FreeHeapMemory(heap: *mut c_void, ptr: *mut c_void) -> c_int;
    /// `HeapTotalFreeSize` (8).
    pub fn HeapTotalFreeSize(heap: *mut c_void) -> c_int;
    /// `HeapPrepare` (11).
    pub fn HeapPrepare(mem: *mut c_void, size: c_int);
    /// `HeapChunkSize` (15).
    pub fn HeapChunkSize(chunk: *mut c_void) -> c_int;
}

extern "C" {
    // ---- thfpool (threadman) ----
    /// `CreateFpl` (thfpool ordinal 4).
    pub fn CreateFpl(param: *const c_void) -> c_int;
    /// `DeleteFpl` (5).
    pub fn DeleteFpl(fpl_id: c_int) -> c_int;
    /// `AllocateFpl` (6).
    pub fn AllocateFpl(fpl_id: c_int) -> *mut c_void;
    /// `pAllocateFpl` (7, poll).
    pub fn pAllocateFpl(fpl_id: c_int) -> *mut c_void;
    /// `ipAllocateFpl` (8).
    pub fn ipAllocateFpl(fpl_id: c_int) -> *mut c_void;
    /// `FreeFpl` (9).
    pub fn FreeFpl(fpl_id: c_int, memory: *mut c_void) -> c_int;
    /// `ReferFplStatus` (11).
    pub fn ReferFplStatus(fpl_id: c_int, info: *mut c_void) -> c_int;
    /// `iReferFplStatus` (12).
    pub fn iReferFplStatus(fpl_id: c_int, info: *mut c_void) -> c_int;

    // ---- thvpool (threadman) ----
    /// `CreateVpl` (thvpool ordinal 4).
    pub fn CreateVpl(param: *const c_void) -> c_int;
    /// `DeleteVpl` (5).
    pub fn DeleteVpl(vpl_id: c_int) -> c_int;
    /// `AllocateVpl` (6).
    pub fn AllocateVpl(vpl_id: c_int, size: c_int) -> *mut c_void;
    /// `pAllocateVpl` (7, poll).
    pub fn pAllocateVpl(vpl_id: c_int, size: c_int) -> *mut c_void;
    /// `ipAllocateVpl` (8).
    pub fn ipAllocateVpl(vpl_id: c_int, size: c_int) -> *mut c_void;
    /// `FreeVpl` (9).
    pub fn FreeVpl(vpl_id: c_int, memory: *mut c_void) -> c_int;
    /// `ReferVplStatus` (11).
    pub fn ReferVplStatus(vpl_id: c_int, info: *mut c_void) -> c_int;
    /// `iReferVplStatus` (12).
    pub fn iReferVplStatus(vpl_id: c_int, info: *mut c_void) -> c_int;

    // ---- timrman (hard timers) ----
    /// `GetTimersTable` (timrman ordinal 3).
    pub fn GetTimersTable() -> *mut c_void;
    /// `AllocHardTimer` (4).
    pub fn AllocHardTimer(source: c_int, size: c_int, prescale: c_int) -> c_int;
    /// `ReferHardTimer` (5).
    pub fn ReferHardTimer(source: c_int, size: c_int, mode: c_int, modemask: c_int) -> c_int;
    /// `FreeHardTimer` (6).
    pub fn FreeHardTimer(timid: c_int) -> c_int;
    /// `SetTimerMode` (7).
    pub fn SetTimerMode(timid: c_int, mode: c_int);
    /// `GetTimerStatus` (8).
    pub fn GetTimerStatus(timid: c_int) -> c_uint;
    /// `SetTimerCounter` (9).
    pub fn SetTimerCounter(timid: c_int, count: c_uint);
    /// `GetTimerCounter` (10).
    pub fn GetTimerCounter(timid: c_int) -> c_uint;
    /// `SetTimerCompare` (11).
    pub fn SetTimerCompare(timid: c_int, compare: c_uint);
    /// `GetTimerCompare` (12).
    pub fn GetTimerCompare(timid: c_int) -> c_uint;
    /// `SetHoldMode` (13).
    pub fn SetHoldMode(holdnum: c_int, mode: c_int);
    /// `GetHoldMode` (14).
    pub fn GetHoldMode(holdnum: c_int) -> c_uint;
    /// `GetHoldReg` (15).
    pub fn GetHoldReg(holdnum: c_int) -> c_uint;
    /// `GetHardTimerIntrCode` (16).
    pub fn GetHardTimerIntrCode(timid: c_int) -> c_int;
    /// `GetTimerMode` (17, xtimrman).
    pub fn GetTimerMode(timid: c_int) -> c_uint;
    /// `GetTimerReadFunc` (18, xtimrman).
    pub fn GetTimerReadFunc(timid: c_int) -> *const c_void;
    /// `SetTimerHandler` (20, xtimrman).
    pub fn SetTimerHandler(
        timid: c_int,
        comparevalue: c_uint,
        timeuphandler: extern "C" fn(*mut c_void) -> c_uint,
        common: *mut c_void,
    ) -> c_int;
    /// `SetOverflowHandler` (21, xtimrman).
    pub fn SetOverflowHandler(
        timid: c_int,
        handler: extern "C" fn(*mut c_void) -> c_uint,
        common: *mut c_void,
    ) -> c_int;
    /// `SetupHardTimer` (22, xtimrman).
    pub fn SetupHardTimer(timid: c_int, source: c_int, mode: c_int, prescale: c_int) -> c_int;
    /// `StartHardTimer` (23, xtimrman).
    pub fn StartHardTimer(timid: c_int) -> c_int;
    /// `StopHardTimer` (24, xtimrman).
    pub fn StopHardTimer(timid: c_int) -> c_int;
}

// heaplib import table (version 1.1): CreateHeap=4, DeleteHeap=5,
// AllocHeapMemory=6, FreeHeapMemory=7, HeapTotalFreeSize=8,
// HeapPrepare=11, HeapChunkSize=15 (indexes 12..14 are internal
// heaplib helpers, stubbed bare here).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _imp_heaplib\n",
    "_imp_heaplib:\n",
    ".word 0x41e00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"heaplib\\0\"\n",
    ".globl CreateHeap\nCreateHeap:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteHeap\nDeleteHeap:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl AllocHeapMemory\nAllocHeapMemory:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl FreeHeapMemory\nFreeHeapMemory:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl HeapTotalFreeSize\nHeapTotalFreeSize:\n.word 0x03e00008\n.word 0x24000008\n",
    ".word 0x03e00008\n.word 0x24000009\n",
    ".word 0x03e00008\n.word 0x2400000a\n",
    ".globl HeapPrepare\nHeapPrepare:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".word 0x03e00008\n.word 0x2400000c\n",
    ".word 0x03e00008\n.word 0x2400000d\n",
    ".word 0x03e00008\n.word 0x2400000e\n",
    ".globl HeapChunkSize\nHeapChunkSize:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".word 0x03e00008\n.word 0x24000010\n",
    ".word 0x03e00008\n.word 0x24000011\n",
    ".word 0, 0\n",
);

// thfpool import table (version 1.1): CreateFpl=4 .. iReferFplStatus=12.
core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_thfpool\n_imp_thfpool:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"thfpool\\0\"\n",
    ".globl CreateFpl\nCreateFpl:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteFpl\nDeleteFpl:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl AllocateFpl\nAllocateFpl:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl pAllocateFpl\npAllocateFpl:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl ipAllocateFpl\nipAllocateFpl:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl FreeFpl\nFreeFpl:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl ReferFplStatus\nReferFplStatus:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl iReferFplStatus\niReferFplStatus:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".word 0, 0\n",
);

// thvpool import table (version 1.1): CreateVpl=4 .. iReferVplStatus=12.
core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_thvpool\n_imp_thvpool:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"thvpool\\0\"\n",
    ".globl CreateVpl\nCreateVpl:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl DeleteVpl\nDeleteVpl:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl AllocateVpl\nAllocateVpl:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl pAllocateVpl\npAllocateVpl:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl ipAllocateVpl\nipAllocateVpl:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl FreeVpl\nFreeVpl:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl ReferVplStatus\nReferVplStatus:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl iReferVplStatus\niReferVplStatus:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".word 0, 0\n",
);

// timrman import table (version 1.3): GetTimersTable=3 .. StopHardTimer=24.
core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_timrman\n_imp_timrman:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0103\n.short 0\n.ascii \"timrman\\0\"\n",
    ".globl GetTimersTable\nGetTimersTable:\n.word 0x03e00008\n.word 0x24000003\n",
    ".globl AllocHardTimer\nAllocHardTimer:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl ReferHardTimer\nReferHardTimer:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl FreeHardTimer\nFreeHardTimer:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl SetTimerMode\nSetTimerMode:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl GetTimerStatus\nGetTimerStatus:\n.word 0x03e00008\n.word 0x24000008\n",
    ".globl SetTimerCounter\nSetTimerCounter:\n.word 0x03e00008\n.word 0x24000009\n",
    ".globl GetTimerCounter\nGetTimerCounter:\n.word 0x03e00008\n.word 0x2400000a\n",
    ".globl SetTimerCompare\nSetTimerCompare:\n.word 0x03e00008\n.word 0x2400000b\n",
    ".globl GetTimerCompare\nGetTimerCompare:\n.word 0x03e00008\n.word 0x2400000c\n",
    ".globl SetHoldMode\nSetHoldMode:\n.word 0x03e00008\n.word 0x2400000d\n",
    ".globl GetHoldMode\nGetHoldMode:\n.word 0x03e00008\n.word 0x2400000e\n",
    ".globl GetHoldReg\nGetHoldReg:\n.word 0x03e00008\n.word 0x2400000f\n",
    ".globl GetHardTimerIntrCode\nGetHardTimerIntrCode:\n.word 0x03e00008\n.word 0x24000010\n",
    ".globl GetTimerMode\nGetTimerMode:\n.word 0x03e00008\n.word 0x24000011\n",
    ".globl GetTimerReadFunc\nGetTimerReadFunc:\n.word 0x03e00008\n.word 0x24000012\n",
    ".globl SetTimerHandler\nSetTimerHandler:\n.word 0x03e00008\n.word 0x24000014\n",
    ".globl SetOverflowHandler\nSetOverflowHandler:\n.word 0x03e00008\n.word 0x24000015\n",
    ".globl SetupHardTimer\nSetupHardTimer:\n.word 0x03e00008\n.word 0x24000016\n",
    ".globl StartHardTimer\nStartHardTimer:\n.word 0x03e00008\n.word 0x24000017\n",
    ".globl StopHardTimer\nStopHardTimer:\n.word 0x03e00008\n.word 0x24000018\n",
    ".word 0, 0\n",
);

extern "C" {
    // ---- excepman ----
    /// `GetExHandlersTable` (excepman ordinal 3).
    pub fn GetExHandlersTable() -> *mut c_void;
    /// `RegisterExceptionHandler` (4).
    pub fn RegisterExceptionHandler(exception: c_int, handler: *mut c_void) -> c_int;
    /// `RegisterPriorityExceptionHandler` (5).
    pub fn RegisterPriorityExceptionHandler(exception: c_int, priority: c_int, handler: *mut c_void) -> c_int;
    /// `RegisterDefaultExceptionHandler` (6).
    pub fn RegisterDefaultExceptionHandler(handler: *mut c_void) -> c_int;
    /// `ReleaseExceptionHandler` (7).
    pub fn ReleaseExceptionHandler(exception: c_int, handler: *mut c_void) -> c_int;
    /// `ReleaseDefaultExceptionHandler` (8).
    pub fn ReleaseDefaultExceptionHandler(handler: *mut c_void) -> c_int;
}

// excepman import table (version 1.1): GetExHandlersTable=3 ..
// ReleaseDefaultExceptionHandler=8.
core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_excepman\n_imp_excepman:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"excepman\"\n",
    ".globl GetExHandlersTable\nGetExHandlersTable:\n.word 0x03e00008\n.word 0x24000003\n",
    ".globl RegisterExceptionHandler\nRegisterExceptionHandler:\n.word 0x03e00008\n.word 0x24000004\n",
    ".globl RegisterPriorityExceptionHandler\nRegisterPriorityExceptionHandler:\n.word 0x03e00008\n.word 0x24000005\n",
    ".globl RegisterDefaultExceptionHandler\nRegisterDefaultExceptionHandler:\n.word 0x03e00008\n.word 0x24000006\n",
    ".globl ReleaseExceptionHandler\nReleaseExceptionHandler:\n.word 0x03e00008\n.word 0x24000007\n",
    ".globl ReleaseDefaultExceptionHandler\nReleaseDefaultExceptionHandler:\n.word 0x03e00008\n.word 0x24000008\n",
    ".word 0, 0\n",
);

core::arch::global_asm!(
    ".section .text\n.balign 4\n.globl _imp_sysclib\n_imp_sysclib:\n",
    ".word 0x41e00000\n.word 0\n.short 0x0101\n.short 0\n.ascii \"sysclib\\0\"\n",
    ".word 0x03e00008\n",
    ".word 0x24000000\n",
    ".word 0x03e00008\n",
    ".word 0x24000001\n",
    ".word 0x03e00008\n",
    ".word 0x24000002\n",
    ".word 0x03e00008\n",
    ".word 0x24000003\n",
    ".word 0x03e00008\n",
    ".word 0x24000004\n",
    ".word 0x03e00008\n",
    ".word 0x24000005\n",
    ".word 0x03e00008\n",
    ".word 0x24000006\n",
    ".word 0x03e00008\n",
    ".word 0x24000007\n",
    ".word 0x03e00008\n",
    ".word 0x24000008\n",
    ".word 0x03e00008\n",
    ".word 0x24000009\n",
    ".word 0x03e00008\n",
    ".word 0x2400000a\n",
    ".word 0x03e00008\n",
    ".word 0x2400000b\n",
    ".word 0x03e00008\n",
    ".word 0x2400000c\n",
    ".word 0x03e00008\n",
    ".word 0x2400000d\n",
    ".word 0x03e00008\n",
    ".word 0x2400000e\n",
    ".word 0x03e00008\n",
    ".word 0x2400000f\n",
    ".word 0x03e00008\n",
    ".word 0x24000010\n",
    ".word 0x03e00008\n",
    ".word 0x24000011\n",
    ".globl prnt\nprnt:\n.word 0x03e00008\n.word 0x24000012\n",
    ".word 0, 0\n",
);
