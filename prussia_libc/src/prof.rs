//! Sampling/arc profiler (`ee/libprofglue/src/prof.c`
//! transliteration, AFL 2.0): `gprof_start`/`gprof_stop` dump a
//! `gmon.out` histogram + call arcs sampled by a 1 kHz kernel
//! timer alarm, fed by the `_mcount` instrumentation stub in
//! `prussia_rt` (GCC `-pg` convention). Rust binaries are not
//! built with `-pg`, so `_mcount` is never called by our own
//! code unless the user calls it directly; the sampling side
//! (timer histogram + dump) is fully functional regardless.
//!
//! Deviations: `__mcount` guards a null arc table (upstream
//! dereferences it when called before `__gprof_init` because
//! the zero-initialised state equals `GMON_PROF_ON`); memory
//! comes from the C ABI `malloc`/`free` of `prussia_alloc`.

use core::ffi::c_void;

/// `GMON_PROF_ON`.
pub const GMON_PROF_ON: i32 = 0;
/// `GMON_PROF_BUSY`.
pub const GMON_PROF_BUSY: i32 = 1;
/// `GMON_PROF_ERROR`.
pub const GMON_PROF_ERROR: i32 = 2;
/// `GMON_PROF_OFF`.
pub const GMON_PROF_OFF: i32 = 3;

/// `GMONVERSION`.
pub const GMONVERSION: i32 = 0x0005_1879;

/// One histogram sample per N bytes of text (upstream 4).
const HISTFRACTION: u32 = 4;
/// Sample rate in Hz (upstream 1000).
const SAMPLE_FREQ: u64 = 1000;

/// `struct gmonhdr` (gmon.out header, 32 bytes).
#[repr(C)]
struct GmonHdr {
    lpc: i32,
    hpc: i32,
    ncnt: i32,
    version: i32,
    profrate: i32,
    resv: [i32; 3],
}

/// `struct rawarc` (frompc -> selfpc call graph entry).
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct RawArc {
    frompc: u32,
    selfpc: u32,
    count: u32,
}

/// `struct gmonparam` (profiler context).
#[repr(C)]
struct GmonParam {
    state: i32,
    lowpc: u32,
    highpc: u32,
    textsize: u32,
    hashfraction: u32,
    narcs: i32,
    arcs: *mut RawArc,
    nsamples: i32,
    samples: *mut u32,
    timer_id: i32,
    pc: u32,
}

static mut GP: GmonParam = GmonParam {
    state: 0,
    lowpc: 0,
    highpc: 0,
    textsize: 0,
    hashfraction: 0,
    narcs: 0,
    arcs: core::ptr::null_mut(),
    nsamples: 0,
    samples: core::ptr::null_mut(),
    timer_id: 0,
    pc: 0,
};

extern "C" {
    fn malloc(size: usize) -> *mut c_void;
    fn free(ptr: *mut c_void);
    static _ftext: u8;
    static _etext: u8;
}

fn gp() -> *mut GmonParam {
    core::ptr::addr_of_mut!(GP)
}

/// Internal 1 ms timer handler (`timer_handler` in prof.c):
/// re-arms itself and bumps the histogram bucket for `gp.pc`.
extern "C" fn timer_handler(
    _id: i32,
    _scheduled: u64,
    _actual: u64,
    arg: *mut c_void,
    _pc: *mut c_void,
) -> u64 {
    unsafe {
        let gp = arg as *mut GmonParam;
        let frompc = (*gp).pc;
        if (*gp).state == GMON_PROF_ON
            && frompc >= (*gp).lowpc
            && frompc <= (*gp).highpc
            && !(*gp).samples.is_null()
        {
            let e = ((frompc - (*gp).lowpc) / (*gp).hashfraction) as usize;
            if (e as i32) < (*gp).nsamples {
                *(*gp).samples.add(e) += 1;
            }
        }
        let usec = 1_000_000 / SAMPLE_FREQ;
        (*gp).timer_id = prussia_kernel::timers::set_timer_alarm(
            prussia_kernel::timers::usec_to_busclock_approx(usec),
            timer_handler,
            arg,
        )
        .unwrap_or(-1);
    }
    0
}

/// `__gprof_init`: allocate arc/sample tables over the text
/// segment (`_ftext`..`_etext` from the user linker script)
/// and start the 1 kHz sampling alarm.
#[no_mangle]
pub extern "C" fn __gprof_init() {
    unsafe {
        let gp = gp();
        (*gp).state = GMON_PROF_ON;
        (*gp).lowpc = core::ptr::addr_of!(_ftext) as u32;
        (*gp).highpc = core::ptr::addr_of!(_etext) as u32;
        (*gp).textsize = (*gp).highpc.wrapping_sub((*gp).lowpc);
        (*gp).hashfraction = HISTFRACTION;
        (*gp).narcs = ((*(gp)).textsize + HISTFRACTION - 1).div_ceil(HISTFRACTION) as i32;
        (*gp).arcs = malloc(core::mem::size_of::<RawArc>() * (*gp).narcs as usize) as *mut RawArc;
        if (*gp).arcs.is_null() {
            (*gp).state = GMON_PROF_ERROR;
            return;
        }
        (*gp).nsamples = (*gp).narcs;
        (*gp).samples = malloc(core::mem::size_of::<u32>() * (*gp).nsamples as usize) as *mut u32;
        if (*gp).samples.is_null() {
            free((*gp).arcs as *mut c_void);
            (*gp).arcs = core::ptr::null_mut();
            (*gp).state = GMON_PROF_ERROR;
            return;
        }
        core::ptr::write_bytes(
            (*gp).arcs as *mut u8,
            0,
            (*gp).narcs as usize * core::mem::size_of::<RawArc>(),
        );
        core::ptr::write_bytes((*gp).samples, 0, (*gp).nsamples as usize);
        (*gp).state = GMON_PROF_ON;
        let usec = 1_000_000 / SAMPLE_FREQ;
        (*gp).timer_id = prussia_kernel::timers::set_timer_alarm(
            prussia_kernel::timers::usec_to_busclock_approx(usec),
            timer_handler,
            gp as *mut c_void,
        )
        .unwrap_or(-1);
        if (*gp).timer_id < 0 {
            free((*gp).arcs as *mut c_void);
            free((*gp).samples as *mut c_void);
            (*gp).arcs = core::ptr::null_mut();
            (*gp).samples = core::ptr::null_mut();
            (*gp).state = GMON_PROF_ERROR;
        }
    }
}

/// `gprof_start`: stop any running session (discarding it) and
/// initialise a fresh one.
#[no_mangle]
pub extern "C" fn gprof_start() {
    unsafe {
        if (*gp()).state == GMON_PROF_ON {
            gprof_stop(core::ptr::null(), 0);
        }
    }
    __gprof_init();
}

/// `gprof_stop(filename, should_dump)`: stop sampling, optionally
/// dump `gmon.out` format data, release buffers.
#[no_mangle]
pub extern "C" fn gprof_stop(filename: *const u8, should_dump: i32) {
    unsafe {
        let gp = gp();
        if (*gp).state != GMON_PROF_ON {
            return;
        }
        (*gp).state = GMON_PROF_OFF;
        let _ = prussia_kernel::timers::release_timer_alarm((*gp).timer_id);
        if should_dump != 0 {
            let fp = crate::stdio::fopen(filename, b"wb\0".as_ptr());
            if !fp.is_null() {
                let hdr = GmonHdr {
                    lpc: (*gp).lowpc as i32,
                    hpc: (*gp).highpc as i32,
                    ncnt: (core::mem::size_of::<GmonHdr>() + core::mem::size_of::<u32>() * (*gp).nsamples as usize) as i32,
                    version: GMONVERSION,
                    profrate: SAMPLE_FREQ as i32,
                    resv: [0, 0, 0],
                };
                crate::stdio::fwrite(&hdr as *const GmonHdr as *const c_void, 1, core::mem::size_of::<GmonHdr>(), fp);
                crate::stdio::fwrite(
                    (*gp).samples as *const c_void,
                    (*gp).nsamples as usize,
                    core::mem::size_of::<u32>(),
                    fp,
                );
                for i in 0..(*gp).narcs {
                    let arc = (*gp).arcs.add(i as usize);
                    if (*arc).count > 0 {
                        crate::stdio::fwrite(arc as *const c_void, core::mem::size_of::<RawArc>(), 1, fp);
                    }
                }
                crate::stdio::fclose(fp);
            }
        }
        free((*gp).arcs as *mut c_void);
        free((*gp).samples as *mut c_void);
    }
}

/// `__gprof_cleanup`: dump to `gmon.out` and stop (exit path).
#[no_mangle]
pub extern "C" fn __gprof_cleanup() {
    gprof_stop(b"gmon.out\0".as_ptr(), 1);
}

/// `__gprof_abort`: stop without dumping.
#[no_mangle]
pub extern "C" fn __gprof_abort() {
    gprof_stop(core::ptr::null(), 0);
}

/// `__mcount(frompc, selfpc)` (called from the `_mcount` asm
/// stub): record the call arc and remember `selfpc` for the
/// sampling histogram.
#[no_mangle]
pub extern "C" fn __mcount(frompc_in: u32, selfpc_in: u32) {
    unsafe {
        let gp = gp();
        if (*gp).state != GMON_PROF_ON || (*gp).arcs.is_null() {
            return;
        }
        let frompc = frompc_in & 0x0fff_ffff;
        let selfpc = selfpc_in & 0x0fff_ffff;
        if frompc >= (*gp).lowpc && frompc <= (*gp).highpc {
            (*gp).pc = selfpc;
            let e = ((frompc - (*gp).lowpc) / (*gp).hashfraction) as usize;
            if (e as i32) < (*gp).narcs {
                let arc = (*gp).arcs.add(e);
                (*arc).frompc = frompc;
                (*arc).selfpc = selfpc;
                (*arc).count += 1;
            }
        }
    }
}
