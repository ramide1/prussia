//! `Temporarily_Thread_monitor` IOP module (ps2sdk `iop/debug/thmon`
//! port, v1.3): interactive thread monitor on `tty9:`. Exposes thread,
//! ready/sleep/delay queues, running-time, semaphore, eventflag,
//! messagebox, VPL/FPL, alarm lists and a CPU/thread time watcher.
//!
//! Transliteration of `thmon.c` (AFL 2.0, ps2dev). The internal
//! threadman structures (`struct thread`, `struct thread_context`,
//! `struct semaphore`, ... from `thcommon.h`) are mirrored here with
//! the exact upstream field order so offsets match the BIOS kernel's
//! data; `GetThreadCtx` (thbase ordinal 3) returns the context pointer.
//!
//! Deviations: the `__builtin_alloca` scratch arrays are fixed BSS
//! arrays sized for the 128-thread / 64-alarm kernel maxima (a stack
//! alloca of a runtime length is not expressible in no_std safely);
//! libc string helpers are local Rust implementations. There is no
//! `_start` export: upstream has no export table (`thmon` is loaded by
//! `LoadModule` and runs `_start` through the module entry). The crate
//! builds its own package at `opt-level = 0` (`.cargo` release profile
//! override): at higher optimisation LLVM reuses one `lui` for several
//! accesses to the same static and srxfixup's IRX1 mode rejects the
//! resulting bare `R_MIPS_LO16`; O0 keeps every HI16/LO16 pair adjacent
//! while core/compiler_builtins stay optimised.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    io_open, CreateThread, DelayThread, ExitDeleteThread, GetSystemTime, GetThreadCtx, GetThreadId,
    Kprintf, QueryMaxFreeMemSize, QueryTotalFreeMemSize, ReferEventFlagStatus, ReferFplStatus,
    ReferMbxStatus, ReferSemaStatus, ReferThreadStatus, ReferVplStatus, SleepThread, StartThread,
    SysClock2USec, iWakeupThread,
};
use prussia_iop_rt::imports::{fdgetc, fdgets, fdprintf, printf};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("Temporarily_Thread_monitor", 1, 3);

// ---- threadman internal structure mirrors (thcommon.h) -----------------

/// `struct list_head`.
#[repr(C)]
pub struct ListHead {
    next: *mut ListHead,
    prev: *mut ListHead,
}

/// `struct heaptag`.
#[repr(C)]
pub struct HeapTag {
    tag: u16,
    id: u16,
}

/// `struct event`.
#[repr(C)]
pub struct Event {
    attr: u32,
    waiter_count: u32,
    waiters: ListHead,
    option: u32,
}

/// `struct event_flag`.
#[repr(C)]
pub struct EventFlag {
    tag: HeapTag,
    evf_list: ListHead,
    event: Event,
    bits: u32,
    init_bits: u32,
}

/// `struct semaphore`.
#[repr(C)]
pub struct Semaphore {
    tag: HeapTag,
    sema_list: ListHead,
    event: Event,
    count: u32,
    max_count: u32,
    initial_count: u32,
}

/// `struct mbox`.
#[repr(C)]
pub struct Mbox {
    tag: HeapTag,
    mbox_list: ListHead,
    event: Event,
    msg_count: u32,
    newest_msg: *mut c_void,
}

/// `struct vpool`.
#[repr(C)]
pub struct Vpool {
    tag: HeapTag,
    vpl_list: ListHead,
    event: Event,
    heap: *mut c_void,
    free_size: u32,
}

/// `struct fpool`.
#[repr(C)]
pub struct Fpool {
    tag: HeapTag,
    fpl_list: ListHead,
    event: Event,
    memory: *mut c_void,
    free: *mut c_void,
    free_blocks: u32,
    block_size: u32,
    blocks: u32,
    mem_size: u32,
}

/// `struct alarm`.
#[repr(C)]
pub struct Alarm {
    tag: HeapTag,
    alarm_list: ListHead,
    target: u64,
    cb: Option<extern "C" fn(*mut c_void) -> u32>,
    userptr: *mut c_void,
}

/// `struct regctx`: saved register context (index layout below).
pub type RegCtx = [u32; 38];
/// `regctx.sp`.
const REGCTX_SP: usize = 29;
/// `regctx.ra`.
const REGCTX_RA: usize = 31;
/// `regctx.pc`.
const REGCTX_PC: usize = 35;

/// `struct thread`.
#[repr(C)]
pub struct Thread {
    tag: HeapTag,
    queue: ListHead,
    status: u8,
    priority: u16,
    saved_regs: *mut RegCtx,
    unk14: u32,
    unk18: u32,
    wait_type: u16,
    wakeup_count: u16,
    wait_usecs: u32,
    thread_list: ListHead,
    event_bits: u32,
    event_mode: u16,
    init_priority: u16,
    run_clocks_hi: u32,
    run_clocks_lo: u32,
    entry: *mut c_void,
    stack_top: *mut c_void,
    stack_size: u32,
    gp: *mut c_void,
    attr: u32,
    option: u32,
    reason_counter: *mut u32,
    irq_preemption_count: u32,
    thread_preemption_count: u32,
    release_count: u32,
}

/// `struct thread_context`.
#[repr(C)]
pub struct ThreadContext {
    current_thread: *mut Thread,
    run_next: *mut Thread,
    queue_map: [u32; 4],
    debug_flags: u32,
    ready_queue: [ListHead; 128],
    timer_id: i32,
    timer_func: *mut c_void,
    time_hi: u32,
    time_lo: u32,
    last_timer: u32,
    thread_list: ListHead,
    idle_thread: *mut Thread,
    semaphore: ListHead,
    event_flag: ListHead,
    mbox: ListHead,
    vpool: ListHead,
    fpool: ListHead,
    alarm: ListHead,
    alarm_pool: ListHead,
    thread_id: u16,
    sema_id: u16,
    evflag_id: u16,
    mbox_id: u16,
    unused_or_padding: u32,
    alarm_id: u32,
    alarm_count: u32,
    sleep_queue: ListHead,
    delay_queue: ListHead,
    dormant_queue: ListHead,
    delete_queue: ListHead,
    heap: *mut c_void,
    system_status_flag: i32,
    thread_switch_count: u32,
    thread_resume_count: u32,
    min_wait: u32,
    unk4c8: u32,
    unk_clock_mult: u32,
    unk_clock_div: u32,
}

// ---- public threadman info structs (thbase.h and friends) --------------

/// `iop_thread_t`.
#[repr(C)]
pub struct IopThread {
    attr: u32,
    option: u32,
    thread: Option<extern "C" fn(*mut c_void)>,
    stacksize: u32,
    priority: u32,
}

/// `iop_thread_info_t`.
#[repr(C)]
pub struct IopThreadInfo {
    attr: u32,
    option: u32,
    status: i32,
    entry: *mut c_void,
    stack: *mut c_void,
    stack_size: i32,
    gp_reg: *mut c_void,
    init_priority: i32,
    current_priority: i32,
    wait_type: i32,
    wait_id: i32,
    wakeup_count: i32,
    reg_context: *mut i32,
    reserved: [u32; 4],
}

/// `iop_sema_info_t`.
#[repr(C)]
pub struct IopSemaInfo {
    attr: u32,
    option: u32,
    initial: i32,
    max: i32,
    current: i32,
    num_wait_threads: i32,
    reserved: [i32; 2],
}

/// `iop_event_info_t`.
#[repr(C)]
pub struct IopEventInfo {
    attr: u32,
    option: u32,
    init_bits: u32,
    curr_bits: u32,
    num_threads: i32,
    reserved1: i32,
    reserved2: i32,
}

/// `iop_mbx_status_t`.
#[repr(C)]
pub struct IopMbxStatus {
    attr: u32,
    option: u32,
    num_wait_threads: i32,
    num_message: i32,
    reserved: [u32; 4],
}

/// `iop_vpl_info_t`.
#[repr(C)]
pub struct IopVplInfo {
    attr: u32,
    option: u32,
    size: i32,
    free_size: i32,
    num_wait_threads: i32,
    reserved: [i32; 3],
}

/// `iop_fpl_info_t`.
#[repr(C)]
pub struct IopFplInfo {
    attr: u32,
    option: u32,
    block_size: i32,
    num_blocks: i32,
    free_blocks: i32,
    num_wait_threads: i32,
    reserved: [i32; 2],
}

/// `iop_sys_clock_t`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopSysClock {
    lo: u32,
    hi: u32,
}

// ---- C string helpers (upstream imports these from sysclib) ------------

unsafe fn c_strlen(s: *const u8) -> usize {
    let mut n = 0;
    while *s.add(n) != 0 {
        n += 1;
    }
    n
}

unsafe fn c_strcmp(a: *const u8, b: *const u8) -> i32 {
    let mut i = 0;
    loop {
        let ca = *a.add(i) as i32;
        let cb = *b.add(i) as i32;
        if ca != cb {
            return ca - cb;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
}

unsafe fn c_strncmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    let mut i = 0;
    while i < n {
        let ca = *a.add(i) as i32;
        let cb = *b.add(i) as i32;
        if ca != cb {
            return ca - cb;
        }
        if ca == 0 {
            return 0;
        }
        i += 1;
    }
    0
}

unsafe fn c_strcpy(dst: *mut u8, src: *const u8) -> *mut u8 {
    let mut i = 0;
    loop {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
    dst
}

unsafe fn c_strncpy(dst: *mut u8, src: *const u8, n: usize) -> *mut u8 {
    let mut i = 0;
    while i < n {
        let c = *src.add(i);
        *dst.add(i) = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
    while i < n {
        *dst.add(i) = 0;
        i += 1;
    }
    dst
}

unsafe fn c_memcpy(dst: *mut u8, src: *const u8, n: usize) {
    let mut i = 0;
    while i < n {
        *dst.add(i) = *src.add(i);
        i += 1;
    }
}

fn is_digit(c: u8) -> bool {
    c.is_ascii_digit()
}

fn is_xdigit(c: u8) -> bool {
    c.is_ascii_hexdigit()
}

fn to_upper(c: u8) -> u8 {
    c.to_ascii_uppercase()
}

/// `strtol(s, 0, 10)` (leading whitespace/sign, then decimal digits).
unsafe fn c_strtol(s: *const u8) -> i32 {
    let mut p = s;
    while *p == b' ' || *p == b'\t' || *p == b'\n' || *p == b'\r' {
        p = p.add(1);
    }
    let mut neg = false;
    if *p == b'-' {
        neg = true;
        p = p.add(1);
    } else if *p == b'+' {
        p = p.add(1);
    }
    let mut v: i32 = 0;
    while is_digit(*p) {
        v = v.wrapping_mul(10).wrapping_add((*p - b'0') as i32);
        p = p.add(1);
    }
    if neg {
        -v
    } else {
        v
    }
}

// ---- module state -------------------------------------------------------

/// `g_help_msg`.
static HELP_MSG: [&[u8]; 20] = [
    b"\nsimple thread monitor program =====================================\n\0",
    b"-- thlist [-v] [-a] [<thid>]  -- thread list\n\0",
    b"-- rdlist [-v]                -- ready thread list\n\0",
    b"-- sllist [-v]                -- sleeping thread list\n\0",
    b"-- dllist [-v]                -- delayed thread list\n\0",
    b"-- rtlist [-v] [<times>]      -- thread running time list\n\0",
    b"-- semlist [-w] [-v]          -- semaphore list\n\0",
    b"-- evlist  [-w] [-v]          -- eventflag list\n\0",
    b"-- msglist                    -- messagebox list\n\0",
    b"-- vpllist                    -- Vpool list\n\0",
    b"-- fpllist                    -- Fpool list\n\0",
    b"-- almlist                    -- Alarm list\n\0",
    b"-- cpuwatch [-b] [-br] [-v] [<samples>] -- cpu time watching <samples/sec>\n\0",
    b"-- thwatch [-b] [-br] [-v] <thid> [<samples>] -- thread time watching <samples/sec>\n\0",
    b"-- freemem                    -- report free memory size\n\0",
    b"-- vblank <on/off>            -- vblank interrupt on/off\n\0",
    b"-- /                          -- repeat last command\n\0",
    b"\0",
    b"\0",
    b"\0",
];
/// Number of non-null help entries (upstream iterates to the NULL sentinel).
const HELP_MSG_COUNT: usize = 17;
/// `g_th_status_short`.
static TH_STATUS_SHORT: &[u8] = b"000RunRdy333Wat555666777Sus999aaabbbWSudddeeefffDom???";
/// `g_th_wait_short`.
static TH_WAIT_SHORT: &[u8] = b"  SlDlSeEvMbVpFp  ";

static mut G_THBASE_INTERNAL: *mut ThreadContext = core::ptr::null_mut();
static mut G_MONITOR_THREAD_ID: i32 = 0;
static mut G_TTY9_FD: i32 = 0;

/// `black_box` accessor for `g_tty9_fd`: a single HI16/LO16 pair per
/// call keeps srxfixup's IRX1 relocation check happy (the same static
/// is read from a dozen functions).
#[inline(never)]
fn tty_fd() -> *mut i32 {
    unsafe { core::hint::black_box(core::ptr::addr_of_mut!(G_TTY9_FD)) }
}

/// `struct thmon_rtlist_item`.
#[repr(C)]
#[derive(Clone, Copy)]
struct RtlistItem {
    m_thread_ptr: *mut Thread,
    m_thread_id: i32,
    m_flags: i32,
    m_old_clocks: IopSysClock,
    m_new_clocks: IopSysClock,
}

/// `struct thmon_thcpuwatch_param`.
#[repr(C)]
struct ThCpuWatchParam {
    m_start_stop_status: i32,
    m_thread: *mut Thread,
    m_sample_count: i32,
    m_unused_c: i32,
    m_barchart: i32,
    m_verbose: i32,
}

/// `struct thmon_almlist_item`.
#[repr(C)]
#[derive(Clone, Copy)]
struct AlmlistItem {
    m_target: IopSysClock,
    m_alarm_id: u32,
    m_cb: *mut c_void,
    m_userptr: *mut c_void,
}

/// `g_rtlist_nondormant` (upstream alloca; BSS here, 128 threads max).
static mut G_RTLIST_NONDORMANT: [RtlistItem; 129] = [RtlistItem {
    m_thread_ptr: core::ptr::null_mut(),
    m_thread_id: 0,
    m_flags: 0,
    m_old_clocks: IopSysClock { lo: 0, hi: 0 },
    m_new_clocks: IopSysClock { lo: 0, hi: 0 },
}; 129];
/// `g_thcpuwatch_info`.
static mut G_THCPUWATCH_INFO: ThCpuWatchParam = ThCpuWatchParam {
    m_start_stop_status: 0,
    m_thread: core::ptr::null_mut(),
    m_sample_count: 0,
    m_unused_c: 0,
    m_barchart: 0,
    m_verbose: 0,
};
/// `g_progspace1`.
static mut G_PROGSPACE1: [u8; 52] = [0; 52];
/// `g_progspace2`.
static mut G_PROGSPACE2: [u8; 52] = [0; 52];
/// `g_PreviousCommand`.
static mut G_PREVIOUS_COMMAND: [u8; 208] = [0; 208];
/// `g_CommandBuffer`.
static mut G_COMMAND_BUFFER: [u8; 200] = [0; 200];
/// `alarm_ents` (upstream alloca; BSS here, 64 alarms max).
static mut G_ALARM_ENTS: [AlmlistItem; 64] = [AlmlistItem {
    m_target: IopSysClock { lo: 0, hi: 0 },
    m_alarm_id: 0,
    m_cb: core::ptr::null_mut(),
    m_userptr: core::ptr::null_mut(),
}; 64];

// ---- entry --------------------------------------------------------------

/// Safe wrapper for the thread entry (`iop_thread_t.thread` is a
/// plain `extern "C" fn`).
extern "C" fn thmon_main_thread_entry(arg: *mut c_void) {
    unsafe { thmon_main_thread(arg) }
}

/// Safe wrapper for the monitor thread entry.
extern "C" fn thmon_monitor_thread_entry(arg: *mut c_void) {
    unsafe { thmon_monitor_thread(arg) }
}

/// `int _start(int ac, char **av)`.
#[no_mangle]
pub extern "C" fn iop_main(ac: i32, av: *mut *mut u8) -> i32 {
    unsafe {
        let mut margen_val: i32 = 10;
        if ac >= 2 && c_strncmp(*av.add(1), b"-th=\0".as_ptr(), 4) == 0 {
            margen_val = c_strtol((*av.add(1)).add(4)) + 10;
            printf(b"margen = %d\n\0".as_ptr(), margen_val);
        }
        G_THCPUWATCH_INFO.m_start_stop_status = 0;
        *tty_fd() = io_open(b"tty9:\0".as_ptr(), 3);
        G_THBASE_INTERNAL = GetThreadCtx() as *mut ThreadContext;
        let main_thread_id = create_thmon_thread(
            0x2000000,
            Some(thmon_main_thread_entry),
            6,
            (28 * (do_get_thread_count() + margen_val) + 3584) as u32,
            0,
        );
        G_MONITOR_THREAD_ID = create_thmon_thread(
            0x2000000,
            Some(thmon_monitor_thread_entry),
            4,
            0x800,
            0,
        );
        if main_thread_id <= 0 || G_MONITOR_THREAD_ID <= 0 {
            return 1;
        }
        StartThread(main_thread_id, core::ptr::null_mut());
    }
    0
}

/// `static int CreateThmonThread(...)`.
fn create_thmon_thread(
    attr: u32,
    thread: Option<extern "C" fn(*mut c_void)>,
    priority: u32,
    stacksize: u32,
    option: u32,
) -> i32 {
    let thparam = IopThread {
        attr,
        thread,
        priority,
        stacksize,
        option,
    };
    unsafe { CreateThread(&thparam as *const IopThread as *mut c_void) }
}

/// `static int do_get_thread_count()`.
unsafe fn do_get_thread_count() -> i32 {
    let ctx = G_THBASE_INTERNAL;
    let mut i = 0;
    let mut state: i32 = 0;
    prussia_iop_kernel::imports::CpuSuspendIntr(&mut state);
    let head = core::ptr::addr_of_mut!((*ctx).thread_list);
    let mut node = (*head).next;
    while node != head {
        i += 1;
        let th = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
        let _ = th;
        node = (*node).next;
    }
    prussia_iop_kernel::imports::CpuResumeIntr(state);
    i
}

/// `static void PrintMessage(const char *msg)`.
unsafe fn print_message(msg: *const u8) {
    fdprintf((*tty_fd()), b"%s\n\0".as_ptr(), msg);
}

/// `static char *RemoveLeadingWhitespaces(char *str)`.
unsafe fn remove_leading_whitespaces(mut str: *mut u8) -> *mut u8 {
    while *str == b' ' || *str == b'\t' {
        *str = 0;
        str = str.add(1);
    }
    str
}

/// `static char *GetEndOfString(char *str)`.
unsafe fn get_end_of_string(mut str: *mut u8) -> *mut u8 {
    while *str != 0 && *str != b' ' && *str != b'\t' {
        str = str.add(1);
    }
    str
}

/// `static void DisplayHelpMessage()`.
unsafe fn display_help_message() {
    let mut i = 0;
    while i < HELP_MSG_COUNT {
        fdprintf((*tty_fd()), HELP_MSG[i].as_ptr());
        if i + 1 == 23 * ((i + 1) / 23) && i + 1 < HELP_MSG_COUNT {
            fdprintf((*tty_fd()), b" more ? \0".as_ptr());
            if fdgetc((*tty_fd())) != b'y' as i32 {
                fdprintf((*tty_fd()), b"\n\0".as_ptr());
                break;
            }
            fdprintf((*tty_fd()), b"\r\0".as_ptr());
        }
        i += 1;
    }
}

/// `static int do_parse_hex(char *str)`.
unsafe fn do_parse_hex(mut str: *mut u8) -> i32 {
    let mut retres: i32 = 0;
    while *str != 0 && is_xdigit(*str) {
        retres = retres.wrapping_mul(16);
        retres = retres.wrapping_add(to_upper(*str) as i32);
        retres -= if is_digit(*str) { b'0' as i32 } else { b'7' as i32 };
        str = str.add(1);
    }
    retres
}

/// `smod_mod_info_t` (ps2link) mirrored for the module-name lookup.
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
unsafe fn smod_get_next_mod(cur_mod: *mut SmodModInfo) -> *mut SmodModInfo {
    if cur_mod.is_null() {
        0x800 as *mut SmodModInfo
    } else {
        (*cur_mod).next
    }
}

/// `lc_internals_t` prefix (loadcore.h): `image_info` is the first field.
#[repr(C)]
struct LcInternalsPrefix {
    image_info: *mut SmodModInfo,
}

/// `get_module_name_from_addr`.
#[inline(never)]
unsafe fn get_module_name_from_addr(entry_addr: u32) -> *mut u8 {
    let lc = prussia_iop_kernel::imports::GetLoadcoreInternalData() as *mut LcInternalsPrefix;
    let mut image_info = (*lc).image_info;
    while !image_info.is_null() {
        if entry_addr >= (*image_info).text_start
            && entry_addr < (*image_info).text_start + (*image_info).text_size
        {
            return (*image_info).name;
        }
        image_info = (*image_info).next;
    }
    core::ptr::null_mut()
}

/// `MAKE_HANDLE(ptr)`.
unsafe fn make_handle(ptr: *mut c_void) -> u32 {
    let tag = (*(ptr as *mut HeapTag)).id & 0x3F;
    (((ptr as u32) << 5) | ((tag as u32) << 1) | 1) as u32
}

/// `HANDLE_PTR(handle)`.
fn handle_ptr(handle: u32) -> *mut c_void {
    (((handle >> 7) << 2)) as *mut c_void
}

/// `static void DisplayThreadInformation(struct thread *threadstruct, int is_verbose, int is_brief)`.
unsafe fn display_thread_information(threadstruct: *mut Thread, is_verbose: i32, is_brief: i32) {
    let th = &*threadstruct;
    if is_brief != 0 {
        fdprintf((*tty_fd()), b"    \0".as_ptr());
    }
    fdprintf(
        (*tty_fd()),
        b"%3x %07x %08x %07x %.3s \0".as_ptr(),
        th.tag.id as u32,
        make_handle(threadstruct as *mut c_void),
        th.attr,
        th.option,
        TH_STATUS_SHORT.as_ptr().add(3 * (th.status as i8 as i32) as usize),
    );
    fdprintf(
        (*tty_fd()),
        b"%06x %06x %04x %06x %3d %3d\0".as_ptr(),
        th.entry as u32,
        th.stack_top as u32,
        th.stack_size,
        th.gp as u32,
        th.priority as i16 as i32,
        th.init_priority as i16 as i32,
    );
    if is_brief != 0 {
        fdprintf((*tty_fd()), b"\n\0".as_ptr());
    } else {
        fdprintf(
            (*tty_fd()),
            b" %c%c \0".as_ptr(),
            TH_WAIT_SHORT.as_ptr().add(2 * (th.wait_type as i16 as i32) as usize) as u32,
            TH_WAIT_SHORT
                .as_ptr()
                .add(2 * (th.wait_type as i16 as i32) as usize + 1) as u32,
        );
        match th.wait_type as i16 {
            1 => {
                fdprintf(
                    (*tty_fd()),
                    b"%7s%2x\n\0".as_ptr(),
                    b"\0".as_ptr(),
                    th.wakeup_count as u32,
                );
            }
            2 => {
                fdprintf(
                    (*tty_fd()),
                    b"%6x %2x\n\0".as_ptr(),
                    th.wait_usecs,
                    th.wakeup_count as u32,
                );
            }
            _ => {
                fdprintf(
                    (*tty_fd()),
                    b"%07x%2x\n\0".as_ptr(),
                    make_handle(th.wait_usecs as *mut c_void),
                    th.wakeup_count as u32,
                );
            }
        }
    }
    if is_verbose != 0 {
        let module_name_from_addr = get_module_name_from_addr(th.entry as u32);
        if !module_name_from_addr.is_null() {
            if is_brief != 0 {
                fdprintf((*tty_fd()), b"    \0".as_ptr());
            }
            fdprintf((*tty_fd()), b"    Name=%s\n\0".as_ptr(), module_name_from_addr);
        }
    }
    if !th.saved_regs.is_null() && th.status != 16 {
        if is_brief != 0 {
            fdprintf((*tty_fd()), b"    \0".as_ptr());
        }
        let rg = &*th.saved_regs;
        fdprintf(
            (*tty_fd()),
            b"    PC=%06x  RA=%06x  SP=%06x  Context_addr/mask=%08x/%08x\n\0".as_ptr(),
            rg[REGCTX_PC],
            rg[REGCTX_RA],
            rg[REGCTX_SP],
            th.saved_regs as u32,
            rg[0],
        );
    }
    if is_verbose != 0 {
        let mut i: u32 = 0;
        while i < th.stack_size / 4 {
            let v = *(th.stack_top as *const u32).add(i as usize);
            if v != 0xFFFF_FFFF && v != 0x1111_1111 {
                break;
            }
            i += 1;
        }
        if is_brief != 0 {
            fdprintf((*tty_fd()), b"    \0".as_ptr());
        }
        fdprintf((*tty_fd()), b"    Free_Stack_Size=%06x\0".as_ptr(), i * 4);
        fdprintf(
            (*tty_fd()),
            b"  I-preempt/T-preenmpt/release counts=%d,%d,%d\n\0".as_ptr(),
            th.irq_preemption_count,
            th.thread_preemption_count,
            th.release_count,
        );
        if is_brief != 0 && th.wait_type == 4 {
            fdprintf((*tty_fd()), b"    \0".as_ptr());
            fdprintf(
                (*tty_fd()),
                b"    Event bitpattern, mode=0x%08x, 0x%x\n\0".as_ptr(),
                th.event_bits,
                th.event_mode as i16 as i32,
            );
        }
    }
}

// ---- command tokenization helper ---------------------------------------

/// Iterate whitespace-separated tokens of `cmdparam` in place, as
/// upstream's `for (cur = cmdparam; *cur; cur = end)` loop does.
unsafe fn tokenize(mut cmdparam: *mut u8, mut f: impl FnMut(*mut u8)) {
    let mut cur = cmdparam;
    while *cur != 0 {
        let mut end = get_end_of_string(cur);
        if *end != 0 {
            *end = 0;
            end = remove_leading_whitespaces(end.add(1));
        }
        f(cur);
        cur = end;
    }
    let _ = &mut cmdparam;
}

/// `static void thlist_cmd_handler(char *cmdparam)`.
unsafe fn thlist_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_v = false;
    let mut is_flag_a = false;
    let mut is_flag_i = false;
    let mut is_hexval: i32 = 0;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v = true;
        }
        if c_strcmp(tok, b"-a\0".as_ptr()) == 0 {
            is_flag_a = true;
        }
        if c_strcmp(tok, b"-i\0".as_ptr()) == 0 {
            is_flag_i = true;
        }
        if *tok != b'-' {
            is_hexval = do_parse_hex(tok);
        }
    });
    let ctx = G_THBASE_INTERNAL;
    let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
    if is_hexval != 0 {
        let mut thread: *mut Thread = core::ptr::null_mut();
        if is_hexval < (*ctx).thread_id as i32 {
            let head = core::ptr::addr_of_mut!((*ctx).thread_list);
            let mut node = (*head).next;
            while node != head {
                let th = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
                if (*th).tag.id as i32 == is_hexval {
                    thread = th;
                    break;
                }
                node = (*node).next;
            }
        }
        if thread.is_null() || (*thread).tag.id as i32 != is_hexval {
            fdprintf((*tty_fd()), b"thread #%d not found \n\0".as_ptr(), is_hexval);
            return;
        }
        is_hexval = make_handle(thread as *mut c_void) as i32;
        if ReferThreadStatus(is_hexval, &mut thstatus as *mut _ as *mut c_void) < 0 {
            fdprintf((*tty_fd()), b"thid:%x not found \n\0".as_ptr(), is_hexval as u32);
            return;
        }
        fdprintf(
            (*tty_fd()),
            b"    THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP WT WID   WUC\n\0".as_ptr(),
        );
        display_thread_information(handle_ptr(is_hexval as u32) as *mut Thread, is_flag_v as i32, 0);
    } else {
        fdprintf(
            (*tty_fd()),
            b"    THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP WT WID   WUC\n\0".as_ptr(),
        );
        let head = core::ptr::addr_of_mut!((*ctx).thread_list);
        let mut node = (*head).next;
        while node != head {
            let th = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
            if ReferThreadStatus(make_handle(th as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void) < 0 {
                fdprintf(
                    (*tty_fd()),
                    b"thid = %x not found \n\0".as_ptr(),
                    make_handle(th as *mut c_void),
                );
            } else if (is_flag_a || thstatus.status != 16)
                && (is_flag_i || th != (*ctx).idle_thread)
            {
                display_thread_information(th, is_flag_v as i32, 0);
            }
            node = (*node).next;
        }
    }
}

/// `static void do_rtlist_handle_clock(int is_flag_v_or_c)`.
unsafe fn do_rtlist_handle_clock(is_flag_v_or_c: i32) {
    let ctx = G_THBASE_INTERNAL;
    fdprintf((*tty_fd()), b"    THID    CLOCK               SEC\n\0".as_ptr());
    let head = core::ptr::addr_of_mut!((*ctx).thread_list);
    let mut node = (*head).next;
    while node != head {
        let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
        let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
        if ReferThreadStatus(make_handle(thread as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void) < 0
            || thstatus.status == 16
        {
            fdprintf(
                (*tty_fd()),
                b"thid = %x not found \n\0".as_ptr(),
                make_handle(thread as *mut c_void),
            );
        } else {
            let clks = IopSysClock {
                hi: (*thread).run_clocks_hi,
                lo: (*thread).run_clocks_lo,
            };
            let mut sec_val: u32 = 0;
            let mut usec_val: u32 = 0;
            SysClock2USec(&clks as *const _ as *const _, &mut sec_val, &mut usec_val);
            if thread == (*ctx).idle_thread {
                fdprintf(
                    (*tty_fd()),
                    b"            %08x_%08x %5d.%06d\0".as_ptr(),
                    (*thread).run_clocks_hi,
                    (*thread).run_clocks_lo,
                    sec_val,
                    usec_val,
                );
                fdprintf((*tty_fd()), b"  System Idle time\n\0".as_ptr());
            } else {
                fdprintf(
                    (*tty_fd()),
                    b"%3x %07x %08x_%08x %5d.%06d\0".as_ptr(),
                    (*thread).tag.id as u32,
                    make_handle(thread as *mut c_void),
                    (*thread).run_clocks_hi,
                    (*thread).run_clocks_lo,
                    sec_val,
                    usec_val,
                );
                if is_flag_v_or_c != 0 {
                    let module_name_from_addr = get_module_name_from_addr(thstatus.entry as u32);
                    if !module_name_from_addr.is_null() {
                        fdprintf((*tty_fd()), b"    Name=%s\0".as_ptr(), module_name_from_addr);
                    }
                }
                fdprintf((*tty_fd()), b"\n\0".as_ptr());
            }
        }
        node = (*node).next;
    }
    fdprintf(
        (*tty_fd()),
        b"  Total thread switch count = %d, comes out of idle count = %d\n\0".as_ptr(),
        (*ctx).thread_switch_count,
        (*(*ctx).idle_thread).irq_preemption_count,
    );
}

/// `static void sys_clock_subtract(...)`.
fn sys_clock_subtract(p_start: IopSysClock, p_end: IopSysClock, p_ret: &mut IopSysClock) {
    let lo = p_end.lo.wrapping_sub(p_start.lo);
    let hi = p_end
        .hi
        .wrapping_sub(p_start.hi)
        .wrapping_sub(if p_start.lo > p_end.lo { 1 } else { 0 });
    p_ret.lo = lo;
    p_ret.hi = hi;
}

/// `static void do_rtlist_handle_priority(int is_flag_v_or_c, int int_value)`.
unsafe fn do_rtlist_handle_priority(is_flag_v_or_c: i32, mut int_value: i32) {
    let ctx = G_THBASE_INTERNAL;
    let capacity = do_get_thread_count() as usize;
    let base = core::ptr::addr_of_mut!(G_RTLIST_NONDORMANT[0]);
    while int_value > 0 {
        int_value -= 1;
        let mut curelem1 = base;
        let head = core::ptr::addr_of_mut!((*ctx).thread_list);
        let mut node = (*head).next;
        while node != head {
            let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
            (*curelem1).m_thread_ptr = core::ptr::null_mut();
            if (*thread).status != 16 {
                (*curelem1).m_thread_ptr = thread;
                (*curelem1).m_thread_id = (*thread).tag.id as i32;
                (*curelem1).m_old_clocks.hi = (*thread).run_clocks_hi;
                (*curelem1).m_old_clocks.lo = (*thread).run_clocks_lo;
                curelem1 = curelem1.add(1);
                (*curelem1).m_thread_ptr = core::ptr::null_mut();
            }
            node = (*node).next;
        }
        let _ = capacity;
        let mut timebefore: IopSysClock = core::mem::zeroed();
        let mut timeafter: IopSysClock = core::mem::zeroed();
        GetSystemTime(&mut timebefore as *mut _ as *mut _);
        DelayThread(1_000_000);
        GetSystemTime(&mut timeafter as *mut _ as *mut _);
        let mut curelem2 = base;
        while !(*curelem2).m_thread_ptr.is_null() {
            let tp = (*curelem2).m_thread_ptr;
            if (*curelem2).m_thread_id == (*tp).tag.id as i32 {
                (*curelem2).m_flags = 0;
                (*curelem2).m_new_clocks.hi = (*tp).run_clocks_hi;
                (*curelem2).m_new_clocks.lo = (*tp).run_clocks_lo;
            } else {
                (*curelem2).m_flags = -1;
            }
            curelem2 = curelem2.add(1);
        }
        sys_clock_subtract(timebefore, timeafter, &mut timeafter);
        fdprintf((*tty_fd()), b"    THID    PRIO   USE\n\0".as_ptr());
        let mut curelem2 = base;
        while !(*curelem2).m_thread_ptr.is_null() {
            if ((*curelem2).m_flags & 0x8000_0000u32 as i32) == 0 {
                let curptr = (*curelem2).m_thread_ptr;
                let mut timeres: IopSysClock = core::mem::zeroed();
                sys_clock_subtract((*curelem2).m_new_clocks, (*curelem2).m_old_clocks, &mut timeres);
                let mut sec: u32 = 0;
                let mut usec: u32 = 0;
                SysClock2USec(&timeafter as *const _ as *const _, &mut sec, &mut usec);
                if curptr != (*ctx).idle_thread {
                    fdprintf(
                        (*tty_fd()),
                        b"%3x %07x  %3d %3d.%03d %%\0".as_ptr(),
                        (*curptr).tag.id as u32,
                        make_handle(curptr as *mut c_void),
                        (*curptr).priority as i16 as i32,
                        sec,
                        usec,
                    );
                    if is_flag_v_or_c != 0 {
                        let module_name_from_addr = get_module_name_from_addr((*curptr).entry as u32);
                        if !module_name_from_addr.is_null() {
                            fdprintf((*tty_fd()), b"    Name=%s\0".as_ptr(), module_name_from_addr);
                        }
                    }
                    fdprintf((*tty_fd()), b"\n\0".as_ptr());
                    DelayThread(400);
                } else {
                    fdprintf(
                        (*tty_fd()),
                        b"  %6d/%6d/ %3d.%03d %%\0".as_ptr(),
                        (*ctx).thread_switch_count,
                        (*curptr).irq_preemption_count,
                        sec,
                        usec,
                    );
                    fdprintf(
                        (*tty_fd()),
                        b" Total switch / comes out of idle / System Idle time\n\0".as_ptr(),
                    );
                }
            }
            curelem2 = curelem2.add(1);
        }
    }
}

/// `static void rtlist_cmd_handler(char *cmdparam)`.
unsafe fn rtlist_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_v_or_c = 0;
    let mut int_value = 0;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v_or_c |= 1;
        }
        if c_strcmp(tok, b"-c\0".as_ptr()) == 0 {
            is_flag_v_or_c |= 2;
        }
        if *tok != b'-' {
            int_value = c_strtol(tok);
        }
    });
    if int_value != 0 {
        do_rtlist_handle_priority(is_flag_v_or_c, int_value);
    } else {
        do_rtlist_handle_clock(is_flag_v_or_c);
    }
}

/// `static char *do_output_progress_bar_newline(int curlen)`.
unsafe fn do_output_progress_bar_newline(curlen: i32) -> *mut u8 {
    let curlen_div_2000 = (curlen / 2000) as usize;
    let src = b"----+----+----+----+----+----+----+----+----+----+";
    c_strncpy(G_PROGSPACE1.as_mut_ptr(), src.as_ptr(), curlen_div_2000);
    *G_PROGSPACE1.as_mut_ptr().add(curlen_div_2000) = b'\n';
    *G_PROGSPACE1.as_mut_ptr().add(curlen_div_2000 + 1) = 0;
    G_PROGSPACE1.as_mut_ptr()
}

/// `static char *do_output_progress_bar_carriageret(int curlen)`.
unsafe fn do_output_progress_bar_carriageret(curlen: i32) -> *mut u8 {
    let curlen_div_2000 = (curlen / 2000) as usize;
    let src = b"----+----+----+----+----+----+----+----+----+----+";
    c_strncpy(G_PROGSPACE2.as_mut_ptr(), src.as_ptr(), curlen_div_2000);
    let spaces = b"                                                  ";
    c_strncpy(
        G_PROGSPACE2.as_mut_ptr().add(curlen_div_2000),
        spaces.as_ptr(),
        50 - curlen_div_2000,
    );
    c_strcpy(G_PROGSPACE2.as_mut_ptr().add(50), b"\r\0".as_ptr());
    G_PROGSPACE2.as_mut_ptr()
}

/// `static void ThmonMonitorThread(void *arg)`.
unsafe extern "C" fn thmon_monitor_thread(arg: *mut c_void) {
    let usrptr = arg as *mut ThCpuWatchParam;
    let mut chrcnt: i32 = 0;
    let delayval: i32 = 1000 * (1000 / (*usrptr).m_sample_count);
    (*usrptr).m_start_stop_status = 1;
    let target_thread = (*usrptr).m_thread;
    let this_thread = handle_ptr(GetThreadId() as u32) as *mut Thread;
    let mut this_thread_clks_2 = IopSysClock { lo: 0, hi: 0 };
    while (*usrptr).m_start_stop_status != 2 {
        if !target_thread.is_null() {
            let mut target_thread_clks_1 = IopSysClock {
                hi: (*target_thread).run_clocks_hi,
                lo: (*target_thread).run_clocks_lo,
            };
            DelayThread(delayval as u32);
            let mut sys_time_clks_1: IopSysClock = core::mem::zeroed();
            let mut sys_time_clks_2: IopSysClock = core::mem::zeroed();
            let mut tmp_time_clks_1: IopSysClock = core::mem::zeroed();
            let mut tmp_time_clks_2: IopSysClock = core::mem::zeroed();
            GetSystemTime(&mut sys_time_clks_1 as *mut _ as *mut _);
            sys_clock_subtract(sys_time_clks_1, sys_time_clks_2, &mut tmp_time_clks_1);
            sys_time_clks_2 = sys_time_clks_1;
            let target_thread_clks_2 = IopSysClock {
                hi: (*target_thread).run_clocks_hi,
                lo: (*target_thread).run_clocks_lo,
            };
            let this_thread_clks_1 = IopSysClock {
                hi: (*this_thread).run_clocks_hi,
                lo: (*this_thread).run_clocks_lo,
            };
            sys_clock_subtract(this_thread_clks_1, this_thread_clks_2, &mut this_thread_clks_2);
            sys_clock_subtract(tmp_time_clks_1, this_thread_clks_2, &mut tmp_time_clks_1);
            this_thread_clks_2 = this_thread_clks_1;
            sys_clock_subtract(target_thread_clks_2, target_thread_clks_1, &mut tmp_time_clks_2);
            let mut sec: u32 = 0;
            let mut usec: u32 = 0;
            SysClock2USec(&tmp_time_clks_1 as *const _ as *const _, &mut sec, &mut usec);
            match (*usrptr).m_barchart {
                0 => {
                    Kprintf(
                        b"%3d.%03d %07x\0".as_ptr(),
                        sec,
                        usec,
                        (*target_thread).saved_regs as u32,
                    );
                    if (*usrptr).m_verbose != 0 {
                        Kprintf(
                            b" %6d/%6d/%6d \0".as_ptr(),
                            (*target_thread).irq_preemption_count,
                            (*target_thread).thread_preemption_count,
                            (*target_thread).release_count,
                        );
                        Kprintf(b"%c\0".as_ptr(), if chrcnt <= 0 { b' ' as i32 } else { b'\n' as i32 });
                        chrcnt += 1;
                        if chrcnt >= 2 {
                            chrcnt = 0;
                        }
                    } else {
                        Kprintf(b"%c\0".as_ptr(), if chrcnt < 4 { b' ' as i32 } else { b'\n' as i32 });
                        chrcnt += 1;
                        if chrcnt >= 5 {
                            chrcnt = 0;
                        }
                    }
                }
                1 | 2 => {
                    let bar = if (*usrptr).m_barchart == 1 {
                        do_output_progress_bar_newline((sec * 1000 + usec) as i32)
                    } else {
                        do_output_progress_bar_carriageret((sec * 1000 + usec) as i32)
                    };
                    Kprintf(b"%3d.%03d:%s\0".as_ptr(), sec, usec, bar);
                }
                _ => {}
            }
        } else {
            let ctx = G_THBASE_INTERNAL;
            let target_thread_clks_1 = IopSysClock {
                hi: (*(*ctx).idle_thread).run_clocks_hi,
                lo: (*(*ctx).idle_thread).run_clocks_lo,
            };
            let mut sys_time_clks_2: IopSysClock = core::mem::zeroed();
            GetSystemTime(&mut sys_time_clks_2 as *mut _ as *mut _);
            DelayThread(delayval as u32);
            let mut sys_time_clks_1: IopSysClock = core::mem::zeroed();
            GetSystemTime(&mut sys_time_clks_1 as *mut _ as *mut _);
            let target_thread_clks_2 = IopSysClock {
                hi: (*(*ctx).idle_thread).run_clocks_hi,
                lo: (*(*ctx).idle_thread).run_clocks_lo,
            };
            let mut tmp_time_clks_1: IopSysClock = core::mem::zeroed();
            let mut tmp_time_clks_2: IopSysClock = core::mem::zeroed();
            sys_clock_subtract(sys_time_clks_1, sys_time_clks_2, &mut tmp_time_clks_1);
            sys_clock_subtract(target_thread_clks_2, target_thread_clks_1, &mut tmp_time_clks_2);
            let mut sec: u32 = 0;
            let mut usec: u32 = 0;
            SysClock2USec(&tmp_time_clks_1 as *const _ as *const _, &mut sec, &mut usec);
            let math_magic_3: i32 = 100000 - (sec * 1000 + usec) as i32;
            match (*usrptr).m_barchart {
                0 => {
                    Kprintf(b"%3d.%03d\0".as_ptr(), math_magic_3 / 1000, math_magic_3 % 1000);
                    if (*usrptr).m_verbose != 0 {
                        Kprintf(
                            b" %6d/%6d%s\0".as_ptr(),
                            (*ctx).thread_switch_count,
                            (*(*ctx).idle_thread).irq_preemption_count,
                            if chrcnt < 2 {
                                b"    \0".as_ptr()
                            } else {
                                b"\n\0".as_ptr()
                            },
                        );
                        chrcnt += 1;
                        if chrcnt >= 3 {
                            chrcnt = 0;
                        }
                    } else {
                        Kprintf(
                            if chrcnt < 8 {
                                b"  \0".as_ptr()
                            } else {
                                b"\n\0".as_ptr()
                            },
                        );
                        chrcnt += 1;
                        if chrcnt >= 9 {
                            chrcnt = 0;
                        }
                    }
                }
                1 | 2 => {
                    let bar = if (*usrptr).m_barchart == 1 {
                        do_output_progress_bar_newline(math_magic_3)
                    } else {
                        do_output_progress_bar_carriageret(math_magic_3)
                    };
                    Kprintf(
                        b"%3d.%03d:%s\0".as_ptr(),
                        math_magic_3 / 1000,
                        math_magic_3 % 1000,
                        bar,
                    );
                }
                _ => {}
            }
        }
    }
    (*usrptr).m_start_stop_status = 0;
}

/// `static void do_stop_current_thcpuwatch()`.
unsafe fn do_stop_current_thcpuwatch() {
    if G_THCPUWATCH_INFO.m_start_stop_status == 0 {
        return;
    }
    G_THCPUWATCH_INFO.m_start_stop_status = 2;
    while G_THCPUWATCH_INFO.m_start_stop_status != 0 {
        DelayThread(1000);
    }
}

/// `static void thwatch_cmd_handler(char *cmdparam)`.
unsafe fn thwatch_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_b_or_br = 0;
    let mut integer_value = 10;
    let mut hex_value: i32 = 0;
    let mut is_flag_v = false;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-b\0".as_ptr()) == 0 {
            is_flag_b_or_br = 1;
        }
        if c_strcmp(tok, b"-br\0".as_ptr()) == 0 {
            is_flag_b_or_br = 2;
        }
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v = true;
        }
        if *tok != b'-' {
            if hex_value != 0 {
                integer_value = c_strtol(tok);
            } else {
                hex_value = do_parse_hex(tok);
            }
        }
    });
    do_stop_current_thcpuwatch();
    if hex_value == 0 {
        return;
    }
    if hex_value < (*G_THBASE_INTERNAL).thread_id as i32 {
        let ctx = G_THBASE_INTERNAL;
        let mut thread: *mut Thread = core::ptr::null_mut();
        let head = core::ptr::addr_of_mut!((*ctx).thread_list);
        let mut node = (*head).next;
        while node != head {
            let th = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
            if (*th).tag.id as i32 == hex_value {
                thread = th;
                break;
            }
            node = (*node).next;
        }
        if thread.is_null() || (*thread).tag.id as i32 != hex_value {
            fdprintf(
                (*tty_fd()),
                b"thread #%d not found \n\0".as_ptr(),
                hex_value,
            );
            return;
        }
        hex_value = make_handle(thread as *mut c_void) as i32;
    }
    G_THCPUWATCH_INFO.m_barchart = is_flag_b_or_br;
    G_THCPUWATCH_INFO.m_sample_count = integer_value;
    G_THCPUWATCH_INFO.m_verbose = if is_flag_v { 1 } else { 0 };
    let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
    if hex_value <= 0 || ReferThreadStatus(hex_value, &mut thstatus as *mut _ as *mut c_void) != 0 {
        fdprintf((*tty_fd()), b"thid:%x not found \n\0".as_ptr(), hex_value as u32);
    } else if integer_value > 0 {
        G_THCPUWATCH_INFO.m_thread = handle_ptr(hex_value as u32) as *mut Thread;
        fdprintf(
            (*tty_fd()),
            b"Thread %x time watching and print to ITTYK\n\0".as_ptr(),
            hex_value as u32,
        );
        StartThread(G_MONITOR_THREAD_ID, core::ptr::addr_of_mut!(G_THCPUWATCH_INFO) as *mut c_void);
    }
}

/// `static void cpuwatch_cmd_handler(char *cmdparam)`.
unsafe fn cpuwatch_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_b_or_br = 0;
    let mut int_value = 10;
    let mut is_flag_v = false;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-b\0".as_ptr()) == 0 {
            is_flag_b_or_br = 1;
        }
        if c_strcmp(tok, b"-br\0".as_ptr()) == 0 {
            is_flag_b_or_br = 2;
        }
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v = true;
        }
        if *tok != b'-' {
            int_value = c_strtol(tok);
        }
    });
    do_stop_current_thcpuwatch();
    if int_value > 0 {
        G_THCPUWATCH_INFO.m_barchart = is_flag_b_or_br;
        G_THCPUWATCH_INFO.m_sample_count = int_value;
        G_THCPUWATCH_INFO.m_verbose = if is_flag_v { 1 } else { 0 };
        G_THCPUWATCH_INFO.m_thread = core::ptr::null_mut();
        fdprintf((*tty_fd()), b"CPU time watching and print to ITTYK\n\0".as_ptr());
        StartThread(G_MONITOR_THREAD_ID, core::ptr::addr_of_mut!(G_THCPUWATCH_INFO) as *mut c_void);
    }
}

/// `static void rdlist_cmd_handler(char *cmdparam)`.
unsafe fn rdlist_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_v = false;
    let mut is_flag_i = false;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v = true;
        }
        if c_strcmp(tok, b"-i\0".as_ptr()) == 0 {
            is_flag_i = true;
        }
    });
    fdprintf(
        (*tty_fd()),
        b"    THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP WT WID   WUC\n\0".as_ptr(),
    );
    let ctx = G_THBASE_INTERNAL;
    let upper = if is_flag_i { 128 } else { 127 };
    let mut i = 1;
    while i < upper {
        let qhead = core::ptr::addr_of_mut!((*ctx).ready_queue[i]);
        if (*qhead).next == qhead {
            i += 1;
            continue;
        }
        let mut node = (*qhead).next;
        while node != qhead {
            let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
            let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
            if ReferThreadStatus(make_handle(thread as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void) == 0 {
                display_thread_information(thread, is_flag_v as i32, 0);
            }
            node = (*node).next;
        }
        i += 1;
    }
}

/// `static void sllist_cmd_handler(char *cmdparam)`.
unsafe fn sllist_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_v = false;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v = true;
        }
    });
    fdprintf(
        (*tty_fd()),
        b"    THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP WT WID   WUC\n\0".as_ptr(),
    );
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).sleep_queue);
    let mut node = (*head).next;
    while node != head {
        let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
        let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
        if ReferThreadStatus(make_handle(thread as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void) < 0 {
            fdprintf(
                (*tty_fd()),
                b"thid = %x not found \n\0".as_ptr(),
                make_handle(thread as *mut c_void),
            );
        } else if thread != (*ctx).idle_thread {
            display_thread_information(thread, is_flag_v as i32, 0);
        }
        node = (*node).next;
    }
}

/// `static void dlist_print_thread_info(struct thread *threadstruct, int is_verbose)`.
unsafe fn dlist_print_thread_info(threadstruct: *mut Thread, is_verbose: i32) {
    let th = &*threadstruct;
    fdprintf(
        (*tty_fd()),
        b"%3x %07x %08x %07x %.3s \0".as_ptr(),
        th.tag.id as u32,
        make_handle(threadstruct as *mut c_void),
        th.attr,
        th.option,
        TH_STATUS_SHORT.as_ptr().add(3 * (th.status as i8 as i32) as usize),
    );
    fdprintf(
        (*tty_fd()),
        b"%06x %06x %04x %06x %3d %3d %d\n\0".as_ptr(),
        th.entry as u32,
        th.stack_top as u32,
        th.stack_size,
        th.gp as u32,
        th.priority as i16 as i32,
        th.init_priority as i16 as i32,
        th.wait_usecs,
    );
    if is_verbose != 0 {
        let module_name_from_addr = get_module_name_from_addr(th.entry as u32);
        if !module_name_from_addr.is_null() {
            fdprintf((*tty_fd()), b"    Name=%s\n\0".as_ptr(), module_name_from_addr);
        }
    }
    if !th.saved_regs.is_null() && th.status != 16 {
        let rg = &*th.saved_regs;
        fdprintf(
            (*tty_fd()),
            b"    PC=%06x  RA=%06x  SP=%06x  Context_addr/mask=%08x/%08x\n\0".as_ptr(),
            rg[REGCTX_PC],
            rg[REGCTX_RA],
            rg[REGCTX_SP],
            th.saved_regs as u32,
            rg[0],
        );
    }
    if is_verbose != 0 {
        let mut i: u32 = 0;
        while i < th.stack_size / 4 {
            let v = *(th.stack_top as *const u32).add(i as usize);
            if v != 0xFFFF_FFFF && v != 0x1111_1111 {
                break;
            }
            i += 1;
        }
        fdprintf((*tty_fd()), b"    Free_Stack_Size=%06x\n\0".as_ptr(), i * 4);
    }
}

/// `static void dllist_cmd_handler(char *cmdparam)`.
unsafe fn dllist_cmd_handler(cmdparam: *mut u8) {
    let mut is_flag_v = false;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v = true;
        }
    });
    fdprintf(
        (*tty_fd()),
        b"    THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP USEC\n\0".as_ptr(),
    );
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).delay_queue);
    let mut node = (*head).next;
    while node != head {
        let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
        let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
        if ReferThreadStatus(make_handle(thread as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void) < 0 {
            fdprintf(
                (*tty_fd()),
                b"thid = %x not found \n\0".as_ptr(),
                make_handle(thread as *mut c_void),
            );
            node = (*node).next;
            continue;
        }
        if thread != (*ctx).idle_thread {
            dlist_print_thread_info(thread, is_flag_v as i32);
        }
        node = (*node).next;
    }
}

/// `static void ShowSemList(char *cmdparam)`.
unsafe fn show_sem_list(cmdparam: *mut u8) {
    let mut is_flag_v_count = 0;
    let mut is_flag_w_count = 0;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v_count += 1;
        }
        if c_strcmp(tok, b"-w\0".as_ptr()) == 0 {
            is_flag_w_count += 1;
        }
    });
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).semaphore);
    if (*head).next == head {
        return;
    }
    fdprintf(
        (*tty_fd()),
        b"    SEMID   ATTR     OPTION   iCnt  cCnt  mCnt  waitThreads\n\0".as_ptr(),
    );
    let mut node = (*head).next;
    while node != head {
        let sema = (node as *mut u8).sub(core::mem::offset_of!(Semaphore, sema_list)) as *mut Semaphore;
        let mut semastatus = core::mem::zeroed::<IopSemaInfo>();
        if ReferSemaStatus(make_handle(sema as *mut c_void) as i32, &mut semastatus as *mut _ as *mut c_void) < 0 {
            node = (*node).next;
            continue;
        }
        if semastatus.num_wait_threads > 0 || is_flag_w_count == 0 {
            fdprintf(
                (*tty_fd()),
                b"%3x %07x %08x %08x %05d %5d %5d  %5d\n\0".as_ptr(),
                (*sema).tag.id as u32,
                make_handle(sema as *mut c_void),
                semastatus.attr,
                semastatus.option,
                semastatus.initial,
                semastatus.current,
                semastatus.max,
                semastatus.num_wait_threads,
            );
        }
        if semastatus.num_wait_threads > 0 && is_flag_w_count != 0 {
            fdprintf(
                (*tty_fd()),
                b"        THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP\n\0".as_ptr(),
            );
            let whead = core::ptr::addr_of_mut!((*sema).event.waiters);
            let mut wnode = (*whead).next;
            while wnode != whead {
                let next = (*wnode).next;
                let waiter = (wnode as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
                let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
                ReferThreadStatus(make_handle(waiter as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void);
                display_thread_information(waiter, is_flag_v_count, 1);
                wnode = next;
            }
        }
        node = (*node).next;
    }
}

/// `static void ShowEventFlagList(char *cmdparam)`.
unsafe fn show_event_flag_list(cmdparam: *mut u8) {
    let mut is_flag_v_count = 0;
    let mut is_flag_w_count = 0;
    tokenize(cmdparam, |tok| {
        if c_strcmp(tok, b"-v\0".as_ptr()) == 0 {
            is_flag_v_count += 1;
        }
        if c_strcmp(tok, b"-w\0".as_ptr()) == 0 {
            is_flag_w_count += 1;
        }
    });
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).event_flag);
    if (*head).next == head {
        return;
    }
    fdprintf(
        (*tty_fd()),
        b"    EVID    ATTR     OPTION   iPattern cPattern waitThreads\n\0".as_ptr(),
    );
    let mut node = (*head).next;
    while node != head {
        let evf = (node as *mut u8).sub(core::mem::offset_of!(EventFlag, evf_list)) as *mut EventFlag;
        let mut efstatus = core::mem::zeroed::<IopEventInfo>();
        if ReferEventFlagStatus(make_handle(evf as *mut c_void) as i32, &mut efstatus as *mut _ as *mut c_void) < 0 {
            node = (*node).next;
            continue;
        }
        if efstatus.num_threads > 0 || is_flag_w_count == 0 {
            fdprintf(
                (*tty_fd()),
                b"%3x %07x %08x %08x %08x %08x  %5d\n\0".as_ptr(),
                (*evf).tag.id as u32,
                make_handle(evf as *mut c_void),
                efstatus.attr,
                efstatus.option,
                efstatus.init_bits,
                efstatus.curr_bits,
                efstatus.num_threads,
            );
        }
        if efstatus.num_threads > 0 && is_flag_w_count != 0 {
            fdprintf(
                (*tty_fd()),
                b"        THID    ATTR     OPTION  STS ENTRY  STACK  SSIZE GP     CP  IP\n\0".as_ptr(),
            );
            let whead = core::ptr::addr_of_mut!((*evf).event.waiters);
            let mut wnode = (*whead).next;
            while wnode != whead {
                let next = (*wnode).next;
                let waiter = (wnode as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
                let mut thstatus = core::mem::zeroed::<IopThreadInfo>();
                ReferThreadStatus(make_handle(waiter as *mut c_void) as i32, &mut thstatus as *mut _ as *mut c_void);
                display_thread_information(waiter, is_flag_v_count, 1);
                wnode = next;
            }
        }
        node = (*node).next;
    }
}

/// `static void ShowMsgbxList()`.
unsafe fn show_msgbx_list() {
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).mbox);
    if (*head).next == head {
        return;
    }
    fdprintf(
        (*tty_fd()),
        b"    MSGID   ATTR     OPTION   waitThreads  messages\n\0".as_ptr(),
    );
    let mut node = (*head).next;
    while node != head {
        let mbx = (node as *mut u8).sub(core::mem::offset_of!(Mbox, mbox_list)) as *mut Mbox;
        let mut mbxstatus = core::mem::zeroed::<IopMbxStatus>();
        ReferMbxStatus(make_handle(mbx as *mut c_void) as i32, &mut mbxstatus as *mut _ as *mut c_void);
        fdprintf(
            (*tty_fd()),
            b"%3x %07x %08x %08x %5d        %5d\n\0".as_ptr(),
            (*mbx).tag.id as u32,
            make_handle(mbx as *mut c_void),
            mbxstatus.attr,
            mbxstatus.option,
            mbxstatus.num_wait_threads,
            mbxstatus.num_message,
        );
        node = (*node).next;
    }
}

/// `static void ShowVplList()`.
unsafe fn show_vpl_list() {
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).vpool);
    if (*head).next == head {
        return;
    }
    fdprintf(
        (*tty_fd()),
        b"    VPLID   ATTR     OPTION   Size   Free   waitThreads\n\0".as_ptr(),
    );
    let mut node = (*head).next;
    while node != head {
        let vpl = (node as *mut u8).sub(core::mem::offset_of!(Vpool, vpl_list)) as *mut Vpool;
        let mut vplstatus = core::mem::zeroed::<IopVplInfo>();
        ReferVplStatus(make_handle(vpl as *mut c_void) as i32, &mut vplstatus as *mut _ as *mut c_void);
        fdprintf(
            (*tty_fd()),
            b"%3x %07x %08x %08x %06x %06x   %5d\n\0".as_ptr(),
            (*vpl).tag.id as u32,
            make_handle(vpl as *mut c_void),
            vplstatus.attr,
            vplstatus.option,
            vplstatus.size,
            vplstatus.free_size,
            vplstatus.num_wait_threads,
        );
        node = (*node).next;
    }
}

/// `static void ShowFplList()`.
unsafe fn show_fpl_list() {
    let ctx = G_THBASE_INTERNAL;
    let head = core::ptr::addr_of_mut!((*ctx).fpool);
    if (*head).next == head {
        return;
    }
    fdprintf(
        (*tty_fd()),
        b"    FPLID   ATTR     OPTION   BlkSIze AllBlocks FreeSize waitThreads\n\0".as_ptr(),
    );
    let mut node = (*head).next;
    while node != head {
        let fpl = (node as *mut u8).sub(core::mem::offset_of!(Fpool, fpl_list)) as *mut Fpool;
        let mut fplstatus = core::mem::zeroed::<IopFplInfo>();
        ReferFplStatus(make_handle(fpl as *mut c_void) as i32, &mut fplstatus as *mut _ as *mut c_void);
        fdprintf(
            (*tty_fd()),
            b"%3x %07x %08x %08x %06x  %06x    %06x    %5d\n\0".as_ptr(),
            (*fpl).tag.id as u32,
            make_handle(fpl as *mut c_void),
            fplstatus.attr,
            fplstatus.option,
            fplstatus.block_size,
            fplstatus.num_blocks,
            fplstatus.free_blocks,
            fplstatus.num_wait_threads,
        );
        node = (*node).next;
    }
}

/// `static void DumpReadyQueue()`.
unsafe fn dump_ready_queue() {
    let ctx = G_THBASE_INTERNAL;
    fdprintf((*tty_fd()), b"ready queue ----\n\0".as_ptr());
    let mut i = 0;
    while i < 127 {
        let qhead = core::ptr::addr_of_mut!((*ctx).ready_queue[i]);
        if (*qhead).next == qhead {
            i += 1;
            continue;
        }
        let mut state: i32 = 0;
        prussia_iop_kernel::imports::CpuSuspendIntr(&mut state);
        fdprintf((*tty_fd()), b" %3d:%x \0".as_ptr(), i, qhead as u32);
        let mut node = (*qhead).next;
        while node != qhead {
            let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
            fdprintf(
                (*tty_fd()),
                b" %d(%x) \0".as_ptr(),
                (*thread).tag.id as i32,
                thread as u32,
            );
            node = (*node).next;
        }
        fdprintf((*tty_fd()), b"\n\0".as_ptr());
        prussia_iop_kernel::imports::CpuResumeIntr(state);
        i += 1;
    }
    fdprintf((*tty_fd()), b"ready map = \0".as_ptr());
    let mut i = 0;
    while i < 4 {
        fdprintf((*tty_fd()), b"%08x \0".as_ptr(), (*ctx).queue_map[i]);
        i += 1;
    }
    fdprintf((*tty_fd()), b"\n\0".as_ptr());
}

/// `static void ToggleThswdisp(const char *cmdparam)`.
unsafe fn toggle_thswdisp(cmdparam: *const u8) {
    let ctx = G_THBASE_INTERNAL;
    if c_strcmp(cmdparam, b"on\0".as_ptr()) == 0 {
        (*ctx).debug_flags |= 1;
    }
    if c_strcmp(cmdparam, b"off\0".as_ptr()) == 0 {
        (*ctx).debug_flags &= !1;
    }
    if is_digit(*cmdparam) {
        (*ctx).debug_flags = c_strtol(cmdparam) as u32;
    }
}

/// `static void ToggleThLED(const char *cmdparam)`.
unsafe fn toggle_thled(cmdparam: *const u8) {
    let ctx = G_THBASE_INTERNAL;
    if c_strcmp(cmdparam, b"on\0".as_ptr()) == 0 {
        (*ctx).debug_flags |= 0x20;
    }
    if c_strcmp(cmdparam, b"off\0".as_ptr()) == 0 {
        (*ctx).debug_flags &= !0x20;
    }
    if is_digit(*cmdparam) {
        (*ctx).debug_flags = c_strtol(cmdparam) as u32;
    }
}

/// `static void ToggleWarnDisp(const char *cmdparam)`.
unsafe fn toggle_warn_disp(cmdparam: *const u8) {
    let ctx = G_THBASE_INTERNAL;
    if c_strcmp(cmdparam, b"on\0".as_ptr()) == 0 {
        (*ctx).debug_flags |= 8;
    }
    if c_strcmp(cmdparam, b"off\0".as_ptr()) == 0 {
        (*ctx).debug_flags &= !8;
    }
    if is_digit(*cmdparam) {
        (*ctx).debug_flags = c_strtol(cmdparam) as u32;
    }
}

/// `static void DumpThreads()`.
unsafe fn dump_threads() {
    let ctx = G_THBASE_INTERNAL;
    fdprintf((*tty_fd()), b"===============================\n\0".as_ptr());
    fdprintf((*tty_fd()), b"tcb list ----\n\0".as_ptr());
    let head = core::ptr::addr_of_mut!((*ctx).thread_list);
    let mut node = (*head).next;
    while node != head {
        let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, thread_list)) as *mut Thread;
        fdprintf(
            (*tty_fd()),
            b"  %d: tcb=%x sts=0x%x pri=%d \0".as_ptr(),
            (*thread).tag.id as i32,
            thread as u32,
            (*thread).status as i32,
            (*thread).priority as i16 as i32,
        );
        if (*thread).status == 4 {
            fdprintf(
                (*tty_fd()),
                b"wType = %x:%x \0".as_ptr(),
                (*thread).wait_type as i16 as i32,
                (*thread).wait_usecs,
            );
        }
        if (*thread).status != 1 {
            fdprintf(
                (*tty_fd()),
                b"contx=%x sp=%x\0".as_ptr(),
                (*thread).saved_regs as u32,
                (*(*thread).saved_regs)[REGCTX_SP],
            );
        }
        fdprintf((*tty_fd()), b"\n\0".as_ptr());
        node = (*node).next;
    }
    fdprintf((*tty_fd()), b"sleep list ----\n\0".as_ptr());
    let shead = core::ptr::addr_of_mut!((*ctx).sleep_queue);
    if (*shead).next == shead {
        return;
    }
    fdprintf((*tty_fd()), b" %x: \0".as_ptr(), shead as u32);
    let mut node = (*shead).next;
    while node != shead {
        let thread = (node as *mut u8).sub(core::mem::offset_of!(Thread, queue)) as *mut Thread;
        fdprintf(
            (*tty_fd()),
            b" %d(%x) \0".as_ptr(),
            (*thread).tag.id as i32,
            thread as u32,
        );
        node = (*node).next;
    }
    fdprintf((*tty_fd()), b"\n\0".as_ptr());
}

/// `static void ShowAlarmList()`.
unsafe fn show_alarm_list() {
    let ctx = G_THBASE_INTERNAL;
    let mut alarm_cnt: i32 = 0;
    let mut state: i32 = 0;
    prussia_iop_kernel::imports::CpuSuspendIntr(&mut state);
    let head = core::ptr::addr_of_mut!((*ctx).alarm);
    if (*head).next != head {
        let mut node = (*head).next;
        while node != head {
            alarm_cnt += 1;
            node = (*node).next;
        }
        let ents = core::ptr::addr_of_mut!(G_ALARM_ENTS[0]);
        let mut i = 0;
        let mut node = (*head).next;
        while node != head {
            let alarm = (node as *mut u8).sub(core::mem::offset_of!(Alarm, alarm_list)) as *mut Alarm;
            (*ents.add(i)).m_alarm_id = (*alarm).tag.id as u32;
            (*ents.add(i)).m_target.lo = (*alarm).target as u32;
            (*ents.add(i)).m_target.hi = ((*alarm).target >> 32) as u32;
            (*ents.add(i)).m_cb = (*alarm).cb.map(|f| f as *mut c_void).unwrap_or(core::ptr::null_mut());
            (*ents.add(i)).m_userptr = (*alarm).userptr;
            i += 1;
            node = (*node).next;
        }
    }
    prussia_iop_kernel::imports::CpuResumeIntr(state);
    fdprintf((*tty_fd()), b" NUM    TIME           HANDLER COMMON\n\0".as_ptr());
    let ents = core::ptr::addr_of!(G_ALARM_ENTS[0]);
    let mut i = 0;
    while i < alarm_cnt as usize {
        fdprintf(
            (*tty_fd()),
            b"%3x %08x_%08x  %06x, %08x\n\0".as_ptr(),
            (*ents.add(i)).m_alarm_id,
            (*ents.add(i)).m_target.hi,
            (*ents.add(i)).m_target.lo,
            (*ents.add(i)).m_cb as u32,
            (*ents.add(i)).m_userptr as u32,
        );
        i += 1;
    }
}

/// `static void freemem_cmd_handler()`.
unsafe fn freemem_cmd_handler() {
    let total_free_mem_size = QueryTotalFreeMemSize();
    fdprintf(
        (*tty_fd()),
        b"IOP system memory  0x%x(%d) byte free, Max free block size 0x%x\n\0".as_ptr(),
        total_free_mem_size,
        total_free_mem_size,
        QueryMaxFreeMemSize(),
    );
}

/// `static void ThmonMainThread(void *arg)`.
unsafe extern "C" fn thmon_main_thread(_arg: *mut c_void) {
    fdprintf((*tty_fd()), b"\n\n========= simple thread monitor program =========\n\0".as_ptr());
    fdprintf((*tty_fd()), b"help command is 'help'\n\0".as_ptr());
    *G_PREVIOUS_COMMAND.as_mut_ptr() = 0;
    loop {
        fdprintf((*tty_fd()), b" > \0".as_ptr());
        if fdgets(G_COMMAND_BUFFER.as_mut_ptr(), (*tty_fd())).is_null() {
            break;
        }
        print_message(G_COMMAND_BUFFER.as_mut_ptr());
        if c_strlen(G_COMMAND_BUFFER.as_ptr()) == 0 {
            continue;
        }
        if c_strcmp(G_COMMAND_BUFFER.as_ptr(), b"/\0".as_ptr()) == 0 {
            c_strcpy(G_COMMAND_BUFFER.as_mut_ptr(), G_PREVIOUS_COMMAND.as_ptr());
        } else {
            c_strcpy(G_PREVIOUS_COMMAND.as_mut_ptr(), G_COMMAND_BUFFER.as_ptr());
        }
        let cmdbuf_trim = remove_leading_whitespaces(G_COMMAND_BUFFER.as_mut_ptr());
        let cmdparam = remove_leading_whitespaces(get_end_of_string(cmdbuf_trim));
        if *cmdbuf_trim == b'#' {
            continue;
        }
        let len = c_strlen(cmdbuf_trim);
        if c_strncmp(b"quit\0".as_ptr(), cmdbuf_trim, len) == 0 {
            break;
        } else if c_strncmp(b"?\0".as_ptr(), cmdbuf_trim, len) == 0
            || c_strncmp(b"help\0".as_ptr(), cmdbuf_trim, len) == 0
        {
            display_help_message();
        } else if c_strncmp(b"thlist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            thlist_cmd_handler(cmdparam);
        } else if c_strncmp(b"rdlist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            rdlist_cmd_handler(cmdparam);
        } else if c_strncmp(b"sllist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            sllist_cmd_handler(cmdparam);
        } else if c_strncmp(b"dllist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            dllist_cmd_handler(cmdparam);
        } else if c_strncmp(b"rtlist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            rtlist_cmd_handler(cmdparam);
        } else if c_strncmp(b"semlist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            show_sem_list(cmdparam);
        } else if c_strncmp(b"evlist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            show_event_flag_list(cmdparam);
        } else if c_strncmp(b"msglist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            show_msgbx_list();
        } else if c_strncmp(b"vpllist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            show_vpl_list();
        } else if c_strncmp(b"fpllist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            show_fpl_list();
        } else if c_strncmp(b"almlist\0".as_ptr(), cmdbuf_trim, len) == 0 {
            show_alarm_list();
        } else if c_strncmp(b"freemem\0".as_ptr(), cmdbuf_trim, len) == 0 {
            freemem_cmd_handler();
        } else if c_strncmp(b"cpuwatch\0".as_ptr(), cmdbuf_trim, len) == 0 {
            cpuwatch_cmd_handler(cmdparam);
        } else if c_strncmp(b"thwatch\0".as_ptr(), cmdbuf_trim, len) == 0 {
            thwatch_cmd_handler(cmdparam);
        } else if c_strncmp(b"thswdisp\0".as_ptr(), cmdbuf_trim, len) == 0 {
            toggle_thswdisp(cmdparam);
        } else if c_strncmp(b"thled\0".as_ptr(), cmdbuf_trim, len) == 0 {
            toggle_thled(cmdparam);
        } else if c_strncmp(b"warndisp\0".as_ptr(), cmdbuf_trim, len) == 0 {
            toggle_warn_disp(cmdparam);
        } else if c_strncmp(b"dumpthread\0".as_ptr(), cmdbuf_trim, len) == 0 {
            dump_threads();
        } else if c_strncmp(b"dumpready\0".as_ptr(), cmdbuf_trim, len) == 0 {
            dump_ready_queue();
        } else {
            fdprintf((*tty_fd()), b" ?? \n\0".as_ptr());
        }
    }
}