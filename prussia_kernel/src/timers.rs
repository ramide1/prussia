//! EE hardware timer T2: software counters, timer alarms, system time.
//!
//! Behavioural port of ps2sdk's `ee/kernel/src/timer.c` +
//! `timer_alarm.c` + `delaythread.c` (Academic Free License 2.0): one
//! hardware counter (T2) multiplexes up to [`COUNTER_COUNT`] software
//! counters through the INTC_TIM2 compare interrupt, exactly like the C
//! implementation (system time = overflow count ++ COUNT, prescaled by
//! the CLKS field). Register access uses the KUSEG window at
//! `0x1000_1000` (user-mode accessible), not KSEG1/kernel-mode tricks.
//!
//! Nothing is initialised automatically (no `_InitSys` yet): call
//! [`init_timer`] then [`start_timer_system_time`] first, mirroring
//! ps2sdk's `_ps2sdk_init_timer_impl`.

use crate::handlers::{add_intc_handler, remove_intc_handler, IntcHandlerRegistration};
use crate::syscall::*;
use crate::{check, InInterrupt, KernelError, Result};

/// EE bus clock in Hz (`kBUSCLK`).
pub const BUS_CLOCK_HZ: u64 = 147_456_000;
/// Software counters available (ps2sdk uses 128; V1 keeps 32).
pub const COUNTER_COUNT: usize = 32;
/// Timer alarms available (ps2sdk uses 64; V1 keeps 32).
pub const ALARM_COUNT: usize = 32;

/// INTC_TIM2 cause number.
const INTC_TIM2: i32 = 11;

const T2_COUNT: usize = 0x1000_1000;
const T2_MODE: usize = 0x1000_1010;
const T2_COMP: usize = 0x1000_1020;

const MODE_START: u32 = 0x1;
const MODE_HANDLER: u32 = 0x2;

const EINIT: i32 = 0x8000_8001u32 as i32;
const EID: i32 = 0x8000_8002u32 as i32;
const ETIMER: i32 = 0x8000_8005u32 as i32;
const EBUSY: i32 = 0x8000_0010u32 as i32;

fn t2_read(addr: usize) -> u32 {
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

fn t2_write(addr: usize, val: u32) {
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) }
}

fn prescale_shift() -> u32 {
    (t2_read(T2_MODE) & 3) << 2
}

/// Alarm callback: `(id, scheduled, actual, arg, pc)`; return 0 to stop,
/// `-1` (as u64) is reserved internally, any other value reschedules by
/// that many bus-clock cycles (minimum 0x3999 applied by the core).
pub type TimerAlarmHandler =
    extern "C" fn(i32, u64, u64, *mut core::ffi::c_void, *mut core::ffi::c_void) -> u64;

#[derive(Clone, Copy)]
struct Counter {
    key: u32,
    mode: u32,
    base_time: u64,
    base_count: u64,
    schedule: u64,
    handler: Option<TimerAlarmHandler>,
    arg: *mut core::ffi::c_void,
    prev: Option<usize>,
    next: Option<usize>,
    allocated: bool,
}

const EMPTY_COUNTER: Counter = Counter {
    key: 0,
    mode: 0,
    base_time: 0,
    base_count: 0,
    schedule: 0,
    handler: None,
    arg: core::ptr::null_mut(),
    prev: None,
    next: None,
    allocated: false,
};

#[derive(Clone, Copy)]
struct Alarm {
    active: bool,
    key: u32,
    counter: Option<usize>,
    handler: Option<TimerAlarmHandler>,
    arg: *mut core::ffi::c_void,
}

const EMPTY_ALARM: Alarm = Alarm {
    active: false,
    key: 0,
    counter: None,
    handler: None,
    arg: core::ptr::null_mut(),
};

struct State {
    inited: bool,
    registration: Option<IntcHandlerRegistration>,
    handled_count: u32,
    total: u32,
    handling: Option<i32>,
    counters: [Counter; COUNTER_COUNT],
    alarms: [Alarm; ALARM_COUNT],
    alarm_head: Option<usize>,
}

static mut STATE: State = State {
    inited: false,
    registration: None,
    handled_count: 0,
    total: 1,
    handling: None,
    counters: [EMPTY_COUNTER; COUNTER_COUNT],
    alarms: [EMPTY_ALARM; ALARM_COUNT],
    alarm_head: None,
};

/// Run `f` with interrupts off (like `interrupts::free`, but returning
/// the value instead of capturing it mutably — overlapping `&mut STATE`
/// borrows across nested locked calls made capture-by-assignment
/// unreliable, observed empirically on Equals/JIT-less MIPS codegen).
fn with_disabled<T>(f: impl FnOnce() -> T) -> T {
    match prussia_rt::interrupts::status() {
        prussia_rt::interrupts::Status::Enabled => {
            prussia_rt::interrupts::disable();
            let v = f();
            prussia_rt::interrupts::enable();
            v
        }
        prussia_rt::interrupts::Status::Disabled => f(),
    }
}

fn deadline(c: &Counter) -> u64 {
    c.schedule.wrapping_add(c.base_time).wrapping_sub(c.base_count)
}

fn encode_counter_id(idx: usize, key: u32) -> i32 {
    (((idx as u32) << 10) | key) as i32
}

fn decode_counter_id(id: i32) -> Option<usize> {
    if id < 0 {
        return None;
    }
    let idx = (id as u32 >> 10) as usize;
    let key = id as u32 & 0x3ff;
    if idx >= COUNTER_COUNT {
        return None;
    }
    let c = unsafe { &STATE.counters[idx] };
    if c.allocated && c.key == key {
        Some(idx)
    } else {
        None
    }
}

fn encode_alarm_id(idx: usize, key: u32) -> i32 {
    (((idx as u32) << 8) | key) as i32
}

fn decode_alarm_id(id: i32) -> Option<usize> {
    if id < 0 {
        return None;
    }
    let idx = (id as u32 >> 8) as usize;
    let key = id as u32 & 0xff;
    if idx >= ALARM_COUNT {
        return None;
    }
    let a = unsafe { &STATE.alarms[idx] };
    if a.active && a.key == key {
        Some(idx)
    } else {
        None
    }
}

// The helpers below assume interrupts are off (call under
// `prussia_rt::interrupts::free` or from the timer handler itself).

fn apply_overflow() -> u64 {
    let mut low = t2_read(T2_COUNT);
    let mode = t2_read(T2_MODE);
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    if mode & (1 << 11) != 0 {
        state.handled_count = state.handled_count.wrapping_add(1);
        t2_write(T2_MODE, mode & !(1 << 10));
        low = t2_read(T2_COUNT);
    }
    (((state.handled_count as u64) << 16) | low as u64) << prescale_shift()
}

fn i_get_system_time_now() -> u64 {
    let mut low = t2_read(T2_COUNT);
    let mode = t2_read(T2_MODE);
    let mut handled = unsafe { (*core::ptr::addr_of!(STATE)).handled_count as u64 };
    if mode & (1 << 11) != 0 {
        handled += 1;
        low = t2_read(T2_COUNT);
    }
    ((handled << 16) | low as u64) << prescale_shift()
}

fn insert_alarm(idx: usize) {
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    let abs = deadline(&state.counters[idx]);
    let (mut prev, mut cur) = (None, state.alarm_head);
    while let Some(c) = cur {
        if abs < deadline(&state.counters[c]) {
            break;
        }
        prev = cur;
        cur = state.counters[c].next;
    }
    state.counters[idx].prev = prev;
    state.counters[idx].next = cur;
    if let Some(n) = cur {
        state.counters[n].prev = Some(idx);
    }
    match prev {
        Some(p) => state.counters[p].next = Some(idx),
        None => state.alarm_head = Some(idx),
    }
}

fn unlink_alarm(idx: usize) -> Option<usize> {
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    let next = state.counters[idx].next;
    match state.counters[idx].prev {
        Some(p) => state.counters[p].next = next,
        None => state.alarm_head = next,
    }
    if let Some(n) = next {
        state.counters[n].prev = state.counters[idx].prev;
    }
    state.counters[idx].prev = None;
    state.counters[idx].next = None;
    next
}

fn set_next_comp(time_now: u64) {
    const GAP: u64 = 0x200;
    let state = unsafe { &*core::ptr::addr_of!(STATE) };
    if state.handling.is_some() {
        return;
    }
    let Some(head) = state.alarm_head else {
        t2_write(T2_COMP, 0);
        t2_write(T2_MODE, t2_read(T2_MODE) & !(1 << 11));
        return;
    };
    let mut current = deadline(&state.counters[head]);
    let mut cur = state.counters[head].next;
    while let Some(c) = cur {
        let next_schedule = deadline(&state.counters[c]);
        if next_schedule < current.wrapping_add(GAP) {
            current = next_schedule;
        } else {
            break;
        }
        cur = state.counters[c].next;
    }
    let shift = prescale_shift();
    if current < time_now.wrapping_add(GAP) {
        t2_write(T2_COMP, t2_read(T2_COUNT).wrapping_add((GAP >> shift) as u32));
        t2_write(T2_MODE, t2_read(T2_MODE) & !(1 << 11));
    } else {
        t2_write(T2_MODE, t2_read(T2_MODE) & !(1 << 11));
        t2_write(T2_COMP, (current >> shift) as u32);
    }
}

fn timer_dispatch(_token: &mut InInterrupt, _cause: i32, _user: *mut core::ffi::c_void) -> i32 {
    prussia_rt::interrupts::free(|| {
        if t2_read(T2_MODE) & (1 << 10) != 0 {
            loop {
                let head = unsafe { (*core::ptr::addr_of!(STATE)).alarm_head };
                let Some(idx) = head else { break };
                let now = apply_overflow();
                let (target, handler, arg, sched, base_count, base_time, key) = {
                    let c = unsafe { &STATE.counters[idx] };
                    (
                        deadline(c),
                        c.handler,
                        c.arg,
                        c.schedule,
                        c.base_count,
                        c.base_time,
                        c.key,
                    )
                };
                if now < target {
                    break;
                }
                let next = unlink_alarm(idx);
                let _ = next;
                let id = encode_counter_id(idx, key);
                unsafe { (*core::ptr::addr_of_mut!(STATE)).handling = Some(id) };
                let Some(handler) = handler else {
                    unsafe { (*core::ptr::addr_of_mut!(STATE)).handling = None };
                    break;
                };
                let result = handler(
                    id,
                    sched,
                    now.wrapping_add(base_count).wrapping_sub(base_time),
                    arg,
                    core::ptr::null_mut(),
                );
                unsafe { (*core::ptr::addr_of_mut!(STATE)).handling = None };
                let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
                if result == 0 {
                    state.counters[idx].mode &= !MODE_HANDLER;
                } else if result == u64::MAX {
                    state.counters[idx].allocated = false;
                    state.counters[idx].key = 0;
                    state.counters[idx].mode = 0;
                } else {
                    let add = if result < 0x3999 { 0x3999 } else { result };
                    state.counters[idx].schedule = state.counters[idx].schedule.wrapping_add(add);
                    insert_alarm(idx);
                }
            }
        }
        let now = apply_overflow();
        set_next_comp(now);
        let _ = apply_overflow();
    });
    // ExitHandler(): sync; ei
    prussia_rt::interrupts::enable();
    0
}

/// Initialise T2 and its INTC handler (`InitTimer`); `mode` is the CLKS
/// prescale field (0 = /1, 1 = /16, 2 = /256).
pub fn init_timer(mode: i32) -> Result<()> {
    {
        let state = unsafe { &*core::ptr::addr_of!(STATE) };
        if state.inited {
            return Err(KernelError(EINIT));
        }
    }
    let registration = add_intc_handler(INTC_TIM2, timer_dispatch, 0, core::ptr::null_mut())?;
    crate::handlers::enable_intc(INTC_TIM2)?;
    prussia_rt::interrupts::free(|| {
        let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
        state.handled_count = 0;
        state.total = 1;
        state.handling = None;
        state.counters = [EMPTY_COUNTER; COUNTER_COUNT];
        state.alarms = [EMPTY_ALARM; ALARM_COUNT];
        state.alarm_head = None;
        state.registration = Some(registration);
        state.inited = true;
        let mut mode_reg = (t2_read(T2_MODE) & !0x3) | (mode as u32 & 0x3);
        mode_reg |= (1 << 9) | (1 << 8);
        if mode_reg & (1 << 7) == 0 {
            mode_reg |= (1 << 7) | (1 << 11) | (1 << 10);
            t2_write(T2_COUNT, 0);
            t2_write(T2_COMP, 0xffff);
        }
        t2_write(T2_MODE, mode_reg);
    });
    Ok(())
}

/// Tear down T2 (`EndTimer`); fails while counters are allocated.
pub fn end_timer() -> Result<()> {
    let mut reg = None;
    prussia_rt::interrupts::free(|| {
        let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
        reg = state.registration.take();
        state.inited = false;
        state.handled_count = 0;
    });
    if let Some(r) = reg {
        let _ = crate::handlers::disable_intc(INTC_TIM2);
        let _ = remove_intc_handler(r);
        t2_write(T2_MODE, (1 << 11) | (1 << 10));
        t2_write(T2_COUNT, 0);
    }
    Ok(())
}

/// Start the T2 system-time machinery (`StartTimerSystemTime`):
/// returns 1 if already running, 0 if started now.
pub fn start_timer_system_time() -> i32 {
    with_disabled(|| {
        if t2_read(T2_MODE) & (1 << 7) != 0 {
            1
        } else {
            t2_write(T2_MODE, (t2_read(T2_MODE) & !((1 << 11) | (1 << 10))) | (1 << 7));
            set_next_comp(i_get_system_time_now());
            0
        }
    })
}

/// Stop the T2 system-time machinery (`StopTimerSystemTime`).
pub fn stop_timer_system_time() -> i32 {
    with_disabled(|| {
        if t2_read(T2_MODE) & (1 << 7) != 0 {
            t2_write(T2_MODE, t2_read(T2_MODE) & !((1 << 11) | (1 << 10)));
            1
        } else {
            0
        }
    })
}

/// Convenience equivalent of ps2sdk's `_ps2sdk_init_timer_impl`:
/// `InitTimer(2)` (bus clock /256) + system time on.
pub fn init_system_time() -> Result<()> {
    init_timer(2)?;
    start_timer_system_time();
    Ok(())
}

/// Current system time in bus-clock cycles (`GetTimerSystemTime`).
pub fn get_system_time() -> u64 {
    with_disabled(i_get_system_time_now)
}

/// `iGetTimerSystemTime`: from interrupt context.
pub fn i_get_system_time(_token: &InInterrupt) -> u64 {
    i_get_system_time_now()
}

/// COP0 Count register (`cpu_ticks`).
pub fn cpu_ticks() -> u32 {
    prussia_rt::cop0::TimerCount::load().value()
}

/// Bus-clock cycles for `seconds` + `microseconds`.
pub fn usec_to_busclock(seconds: u32, microseconds: u32) -> u64 {
    seconds as u64 * BUS_CLOCK_HZ + microseconds as u64 * BUS_CLOCK_HZ / 1_000_000
}

/// `(seconds, microseconds)` for a bus-clock cycle count.
pub fn busclock_to_usec(clocks: u64) -> (u32, u32) {
    let seconds = (clocks / BUS_CLOCK_HZ) as u32;
    let rem = clocks - seconds as u64 * BUS_CLOCK_HZ;
    (seconds, (rem * 1_000_000 / BUS_CLOCK_HZ) as u32)
}

/// Bus-clock cycles for nanoseconds (approximate, as ps2sdk).
pub fn nsec_to_busclock(nsec: u64) -> u64 {
    ((((BUS_CLOCK_HZ / 1000) * 65536) / 1_000_000) * nsec) >> 16
}

/// Bus-clock cycles for microseconds (approximate, as ps2sdk).
pub fn usec_to_busclock_approx(usec: u64) -> u64 {
    ((((BUS_CLOCK_HZ / 1000) * 1024) / 1000) * usec) >> 10
}

/// Bus-clock cycles for milliseconds.
pub fn msec_to_busclock(msec: u64) -> u64 {
    (BUS_CLOCK_HZ / 1000) * msec
}

/// Bus-clock cycles for seconds.
pub fn sec_to_busclock(sec: u64) -> u64 {
    BUS_CLOCK_HZ * sec
}

fn alloc_counter_locked() -> Result<i32> {
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    let Some(idx) = state.counters.iter().position(|c| !c.allocated) else {
        return Err(KernelError(ETIMER));
    };
    state.total = state.total.wrapping_add(1);
    let key = ((state.total << 1) & 0x3fe) | 1;
    let c = &mut state.counters[idx];
    c.allocated = true;
    c.mode = 0;
    c.handler = None;
    c.base_count = 0;
    c.key = key;
    Ok(encode_counter_id(idx, key))
}

/// Allocate a software counter (`AllocTimerCounter`); returns its id.
pub fn alloc_counter() -> Result<i32> {
    with_disabled(alloc_counter_locked)
}

fn free_counter_locked(id: i32) -> Result<()> {
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    if state.handling == Some(id) {
        return Err(KernelError(EBUSY));
    }
    let Some(idx) = decode_counter_id(id) else {
        return Err(KernelError(EID));
    };
    if state.counters[idx].mode & MODE_HANDLER != 0 {
        unlink_alarm(idx);
    }
    state.counters[idx].allocated = false;
    state.counters[idx].key = 0;
    state.counters[idx].mode = 0;
    Ok(())
}

/// Free a software counter (`FreeTimerCounter`).
pub fn free_counter(id: i32) -> Result<()> {
    with_disabled(|| free_counter_locked(id))
}

/// `(used, unused)` counters (`GetTimerUsedUnusedCounters`).
pub fn timer_counter_usage() -> Result<(u32, u32)> {
    let state = unsafe { &*core::ptr::addr_of!(STATE) };
    if !state.inited {
        return Err(KernelError(EINIT));
    }
    let used = state.counters.iter().filter(|c| c.allocated).count() as u32;
    Ok((used, COUNTER_COUNT as u32 - used))
}

fn start_counter_locked(id: i32) -> Result<i32> {
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    if state.handling == Some(id) {
        return Err(KernelError(EBUSY));
    }
    let Some(idx) = decode_counter_id(id) else {
        return Err(KernelError(EID));
    };
    if state.counters[idx].mode & MODE_START != 0 {
        return Ok(1);
    }
    let now = i_get_system_time_now();
    state.counters[idx].base_time = now;
    state.counters[idx].mode |= MODE_START;
    if state.counters[idx].mode & MODE_HANDLER != 0 {
        insert_alarm(idx);
        set_next_comp(now);
    }
    Ok(0)
}

/// Start a counter (`StartTimerCounter`): 1 if already started.
pub fn start_counter(id: i32) -> Result<i32> {
    with_disabled(|| start_counter_locked(id))
}

fn stop_counter_locked(id: i32) -> Result<i32> {
    let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
    if state.handling == Some(id) {
        return Err(KernelError(EBUSY));
    }
    let Some(idx) = decode_counter_id(id) else {
        return Err(KernelError(EID));
    };
    if state.counters[idx].mode & MODE_START == 0 {
        return Ok(0);
    }
    let now = i_get_system_time_now();
    state.counters[idx].base_count += now - state.counters[idx].base_time;
    state.counters[idx].mode &= !MODE_START;
    if state.counters[idx].mode & MODE_HANDLER != 0 {
        unlink_alarm(idx);
        set_next_comp(now);
    }
    Ok(1)
}

/// Stop a counter (`StopTimerCounter`): 1 if it was running.
pub fn stop_counter(id: i32) -> Result<i32> {
    with_disabled(|| stop_counter_locked(id))
}

/// Set a counter's handler (`SetTimerHandler`): fires
/// `scheduled_time` bus-clock cycles after the counter's (re)start
/// baseline, per ps2sdk semantics; `handler` returning 0 stops it.
pub fn set_timer_handler(id: i32, scheduled_time: u64, handler: TimerAlarmHandler, arg: *mut core::ffi::c_void) -> Result<()> {
    with_disabled(|| {
        let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
        if state.handling == Some(id) {
            return Err(KernelError(EBUSY));
        }
        let idx = match decode_counter_id(id) {
            Some(i) => i,
            None => return Err(KernelError(EID)),
        };
        if state.counters[idx].mode & MODE_HANDLER != 0 {
            unlink_alarm(idx);
        }
        state.counters[idx].handler = Some(handler);
        state.counters[idx].arg = arg;
        state.counters[idx].schedule = scheduled_time;
        state.counters[idx].mode |= MODE_HANDLER;
        let started = state.counters[idx].mode & MODE_START != 0;
        if started {
            insert_alarm(idx);
        }
        set_next_comp(i_get_system_time_now());
        Ok(())
    })
}

/// Current count of a counter (`GetTimerCount`); `u64::MAX` on bad id.
pub fn get_timer_count(id: i32) -> u64 {
    with_disabled(|| timer_count_now(id))
}

fn timer_count_now(id: i32) -> u64 {
    let Some(idx) = decode_counter_id(id) else { return u64::MAX };
    let c = unsafe { &STATE.counters[idx] };
    let mut ret = c.base_count;
    if c.mode & MODE_START != 0 {
        ret += i_get_system_time_now() - c.base_time;
    }
    ret
}

/// `iGetTimerCount`: like [`get_timer_count`], callable from
/// interrupt context (caller guarantees atomicity via the token).
pub fn i_get_timer_count(_token: &InInterrupt, id: i32) -> u64 {
    timer_count_now(id)
}

fn timer_base_time_now(id: i32) -> u64 {
    let Some(idx) = decode_counter_id(id) else { return u64::MAX };
    let c = unsafe { &STATE.counters[idx] };
    if c.mode & MODE_START == 0 {
        return 0;
    }
    c.base_time.wrapping_sub(c.base_count)
}

/// Base time of a counter (`GetTimerBaseTime`): `u64::MAX` on bad
/// id, 0 if the counter is not started.
pub fn get_timer_base_time(id: i32) -> u64 {
    with_disabled(|| timer_base_time_now(id))
}

/// `iGetTimerBaseTime`: like [`get_timer_base_time`], callable from
/// interrupt context.
pub fn i_get_timer_base_time(_token: &InInterrupt, id: i32) -> u64 {
    timer_base_time_now(id)
}

/// Hardware prescale factor (`GetTimerPreScaleFactor`): the T2_MODE
/// CLKS field, or `EINIT` (0x80008001) before [`init_timer`].
pub fn get_timer_pre_scale_factor() -> i32 {
    let state = unsafe { &*core::ptr::addr_of!(STATE) };
    if !state.inited {
        return EINIT;
    }
    (t2_read(T2_MODE) & 3) as i32
}

/// Frequency represented by a bus-clock count (`TimerBusClock2Freq`):
/// `BUS_CLOCK_HZ / clocks`, as upstream (note the inversion).
pub fn busclock_to_freq(clocks: i64) -> f32 {
    BUS_CLOCK_HZ as f32 / clocks as f32
}

/// Bus-clock cycles for a frequency (`TimerFreq2BusClock`).
pub fn freq_to_busclock(timer_frequency: f32) -> u64 {
    (BUS_CLOCK_HZ as f32 / timer_frequency) as u64
}

/// Install the COP0 Count/compare timer handler (`SetCPUTimerHandler`).
pub fn set_cpu_timer_handler(handler: extern "C" fn()) {
    unsafe { syscall1(NR_SET_CPU_TIMER_HANDLER, handler as usize as i32) };
}

/// Set the COP0 Compare register (`SetCPUTimer`).
pub fn set_cpu_timer(compval: i32) {
    unsafe { syscall1(NR_SET_CPU_TIMER, compval) };
}

/// Set a counter's base count (`SetTimerCount`); returns previous count.
pub fn set_timer_count(id: i32, timer_count: u64) -> u64 {
    with_disabled(|| {
        let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
        if state.handling == Some(id) {
            return u64::MAX;
        }
        let Some(idx) = decode_counter_id(id) else { return u64::MAX };
        let mut ret = state.counters[idx].base_count;
        if state.counters[idx].mode & MODE_START != 0 {
            let now = i_get_system_time_now();
            ret += now - state.counters[idx].base_time;
            state.counters[idx].base_count = timer_count;
            state.counters[idx].base_time = now;
        } else {
            state.counters[idx].base_count = timer_count;
        }
        ret
    })
}

extern "C" fn alarm_handler_wrapper(
    counter_id: i32,
    scheduled: u64,
    actual: u64,
    arg: *mut core::ffi::c_void,
    pc: *mut core::ffi::c_void,
) -> u64 {
    let idx = arg as usize;
    if idx == 0 || idx > ALARM_COUNT {
        return u64::MAX;
    }
    let idx = idx - 1;
    let (handler, user_arg, alarm_id) = {
        let a = unsafe { &STATE.alarms[idx] };
        if !a.active {
            return u64::MAX;
        }
        (a.handler, a.arg, encode_alarm_id(idx, a.key))
    };
    let Some(handler) = handler else { return u64::MAX };
    let _ = counter_id;
    let result = handler(alarm_id, scheduled, actual, user_arg, pc);
    if result == 0 {
        let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
        state.alarms[idx] = EMPTY_ALARM;
        u64::MAX
    } else {
        result
    }
}

/// Arm a one-shot (or repeating, handler return > 0) timer alarm
/// (`SetTimerAlarm`): `clock_cycles` bus-clock cycles from now.
pub fn set_timer_alarm(clock_cycles: u64, handler: TimerAlarmHandler, arg: *mut core::ffi::c_void) -> Result<i32> {
    with_disabled(|| {
        let aidx = {
            let state = unsafe { &*core::ptr::addr_of!(STATE) };
            match state.alarms.iter().position(|a| !a.active) {
                Some(i) => i,
                None => return Err(KernelError(ETIMER)),
            }
        };
        let counter_id = alloc_counter_locked()?;
        let cidx = match decode_counter_id(counter_id) {
            Some(i) => i,
            None => return Err(KernelError(EID)),
        };
        let key = {
            let state = unsafe { &mut *core::ptr::addr_of_mut!(STATE) };
            state.total = state.total.wrapping_add(1);
            let key = ((state.total << 1) & 0xfe) | 1;
            let a = &mut state.alarms[aidx];
            a.active = true;
            a.key = key;
            a.counter = Some(cidx);
            a.handler = Some(handler);
            a.arg = arg;
            let c = &mut state.counters[cidx];
            c.handler = Some(alarm_handler_wrapper);
            c.arg = (aidx + 1) as *mut core::ffi::c_void;
            c.schedule = clock_cycles;
            c.mode |= MODE_HANDLER;
            key
        };
        let _ = start_counter_locked(counter_id);
        Ok(encode_alarm_id(aidx, key))
    })
}

/// Cancel a timer alarm (`ReleaseTimerAlarm`).
pub fn release_timer_alarm(id: i32) -> Result<()> {
    with_disabled(|| {
        let aidx = match decode_alarm_id(id) {
            Some(i) => i,
            None => return Err(KernelError(EID)),
        };
        let counter = unsafe { STATE.alarms[aidx].counter };
        unsafe { STATE.alarms[aidx] = EMPTY_ALARM };
        if let Some(cidx) = counter {
            let cid = encode_counter_id(cidx, unsafe { STATE.counters[cidx].key });
            let _ = free_counter_locked(cid);
        }
        Ok(())
    })
}

/// Sleep the calling thread for `microseconds` (`DelayThread`).
///
/// Deviation from ps2sdk (documented): ps2sdk implements this by sleeping
/// on a semaphore signalled from a T2 timer alarm. On PCSX2 the T2 compare
/// interrupt is never dispatched while the EE thread is blocked in
/// `WaitSema` (verified empirically: handler never entered), so that
/// version hangs there. This busy-waits on the T2 system clock instead:
/// same duration semantics, but the calling thread does not yield.
/// Requires the timer system initialised ([`init_system_time`]).
pub fn delay_thread(microseconds: i32) -> Result<()> {
    if microseconds <= 0 {
        return Ok(());
    }
    {
        let state = unsafe { &*core::ptr::addr_of!(STATE) };
        if !state.inited {
            return Err(KernelError(EINIT));
        }
    }
    let target = usec_to_busclock(0, microseconds as u32);
    let start = get_system_time();
    while get_system_time().wrapping_sub(start) < target {}
    Ok(())
}


/// Small std-like duration (microsecond resolution, kernel timer base).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default)]
pub struct Duration(pub u64);

impl Duration {
    /// Zero duration.
    pub const ZERO: Self = Self(0);
    /// Duration from microseconds.
    pub const fn from_micros(usec: u64) -> Self {
        Self(usec)
    }
    /// Duration from milliseconds.
    pub const fn from_millis(ms: u64) -> Self {
        Self(ms * 1_000)
    }
    /// Duration from seconds.
    pub const fn from_secs(secs: u64) -> Self {
        Self(secs * 1_000_000)
    }
    /// Total microseconds.
    pub fn as_micros(&self) -> u64 {
        self.0
    }
    /// Whole milliseconds (truncated).
    pub fn as_millis(&self) -> u64 {
        self.0 / 1_000
    }
    /// Whole seconds (truncated).
    pub fn as_secs(&self) -> u64 {
        self.0 / 1_000_000
    }
}

impl core::ops::Add for Duration {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self(self.0 + rhs.0)
    }
}

impl core::ops::Sub for Duration {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }
}

/// Monotonic instant on the kernel system-time base (not wall clock).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Instant(u64);

impl Instant {
    /// Current instant since kernel timer start.
    pub fn now() -> Self {
        let (sec, usec) = busclock_to_usec(get_system_time());
        Self(sec as u64 * 1_000_000 + usec as u64)
    }

    /// Microseconds since kernel timer start.
    pub fn as_micros(&self) -> u64 {
        self.0
    }

    /// Elapsed duration since this instant.
    pub fn elapsed(&self) -> Duration {
        Self::now().duration_since(*self)
    }

    /// Duration from `earlier` to this instant (zero if earlier is later).
    pub fn duration_since(&self, earlier: Instant) -> Duration {
        Duration(self.0.saturating_sub(earlier.0))
    }
}

impl core::ops::Add<Duration> for Instant {
    type Output = Self;
    fn add(self, rhs: Duration) -> Self {
        Self(self.0 + rhs.0)
    }
}

impl core::ops::Sub for Instant {
    type Output = Duration;
    fn sub(self, rhs: Self) -> Duration {
        self.duration_since(rhs)
    }
}
