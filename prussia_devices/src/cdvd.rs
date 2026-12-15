//! CDVD client (ps2sdk `libcdvd`: init/disk-ready/search,
//! synchronous sector reads, tray control, disk type, and the
//! EE callback thread for asynchronous command completion).

use core::convert::TryInto;

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

const SERVER_INIT: i32 = 0x8000_0592u32 as i32;
const SERVER_DISK_READY: i32 = 0x8000_059au32 as i32;
const SERVER_NCMD: i32 = 0x8000_0595u32 as i32;
const SERVER_SCMD: i32 = 0x8000_0593u32 as i32;
/// `CD_NCMD_READ` (ncmd.c).
const NCMD_READ: i32 = 0x01;
/// `CD_SCMD_READCLOCK`.
const SCMD_READ_CLOCK: i32 = 0x01;
/// `CD_SCMD_GETDISKTYPE`.
const SCMD_GET_DISK_TYPE: i32 = 0x03;
/// `CD_SCMD_TRAYREQ`.
const SCMD_TRAY_REQ: i32 = 0x05;

/// 16-byte aligned RPC buffer (SIFDMA transfers require qword
/// alignment; unaligned recv buffers silently corrupt results).
#[repr(C, align(16))]
struct Recv4Buf([u8; 4]);
#[repr(C, align(16))]
struct Recv8Buf([u8; 8]);
#[repr(C, align(16))]
struct Recv16Buf([u8; 16]);
#[repr(C, align(16))]
struct WordsBuf<const N: usize>([u32; N]);

/// Sector size modes (`SCECdSecS*` in libcdvd-common.h).
pub mod sector_size {
    /// 2048-byte user data sectors.
    pub const S2048: u8 = 0;
    /// 2328-byte sectors.
    pub const S2328: u8 = 1;
    /// 2340-byte sectors.
    pub const S2340: u8 = 2;
}

/// Spin control values (`SCECdSpin*`).
pub mod spin {
    /// Standard speed.
    pub const STM: u8 = 0;
    /// Nominal speed.
    pub const NOM: u8 = 1;
}

/// Read mode (`sceCdRMode` in libcdvd-common.h).
#[derive(Clone, Copy, Debug)]
pub struct CdRMode {
    /// Retry count on read errors.
    pub trycount: u8,
    /// Spin control (`spin::*`).
    pub spindlctrl: u8,
    /// Sector size (`sector_size::*`).
    pub datapattern: u8,
}

impl Default for CdRMode {
    fn default() -> Self {
        Self {
            trycount: 0,
            spindlctrl: spin::STM,
            datapattern: sector_size::S2048,
        }
    }
}

impl CdRMode {
    /// Bytes per sector for this mode's pattern.
    pub fn sector_bytes(&self) -> usize {
        match self.datapattern {
            sector_size::S2328 => 2328,
            sector_size::S2340 => 2340,
            _ => 2048,
        }
    }
}

/// Disk media types (`SCECd*` media enum in libcdvd-common.h).
pub mod media {
    /// PS1 CD (`SCECdPSCD`).
    pub const PS1_CD: i32 = 0x10;
    /// PS1 CD with CDDA (`SCECdPSCDDA`).
    pub const PS1_CDDA: i32 = 0x11;
    /// PS2 CD (`SCECdPS2CD`).
    pub const PS2_CD: i32 = 0x12;
    /// PS2 CD with CDDA (`SCECdPS2CDDA`).
    pub const PS2_CDDA: i32 = 0x13;
    /// PS2 DVD (`SCECdPS2DVD`).
    pub const PS2_DVD: i32 = 0x14;
    /// DVD-VR (`SCECdDVDVR`).
    pub const DVD_VR: i32 = 0xFC;
    /// CDDA disc (`SCECdCDDA`).
    pub const CDDA: i32 = 0xFD;
    /// DVD Video (`SCECdDVDV`).
    pub const DVD_VIDEO: i32 = 0xFE;
}

/// Mechacon real-time clock value (`sceCdCLOCK`, decoded from BCD).
///
/// `year` is years since 2000 (e.g. 26 = 2026); `month` is 1..=12.
/// `stat` carries the `CdlRTCStat*` flags from libcdvd-common.h
/// (nonzero means the RTC hardware reported a problem; the fields
/// may still hold a cached/fallback reading).
#[derive(Clone, Copy, Debug, Default)]
pub struct CdClock {
    /// RTC status flags (`CdlRTCStat*`).
    pub stat: u8,
    /// Second (0..=59).
    pub second: u8,
    /// Minute (0..=59).
    pub minute: u8,
    /// Hour (0..=23).
    pub hour: u8,
    /// Day of month (1..=31).
    pub day: u8,
    /// Month (1..=12).
    pub month: u8,
    /// Years since 2000.
    pub year: u8,
}

fn bcd_decode(v: u8) -> Option<u8> {
    let hi = v >> 4;
    let lo = v & 0x0f;
    if hi > 9 || lo > 9 {
        None
    } else {
        Some(hi * 10 + lo)
    }
}

/// Drive ready result (`SCECdComplete`).
pub const READY: i32 = 2;
/// Drive busy/not ready (`SCECdNotReady`).
pub const NOT_READY: i32 = 6;
/// Callback reason: data ready (`CdlDataReady`).
pub const DATA_READY: i32 = 1;
/// Callback reason: command complete (`SCECdComplete`).
pub const COMPLETE: i32 = 2;
/// Callback reason: error detected (`CdlDiskError`).
pub const DISK_ERROR: i32 = 5;

/// EE callback invoked from the callback thread with a
/// `SCECdvdInterruptCode` reason (`sceCdCBFunc`).
pub type CallbackFunc = fn(i32);

static mut CB_FUNC: Option<CallbackFunc> = None;
static mut CB_SEMA_ID: i32 = 0;
static mut CB_THREAD_ID: i32 = 0;
static mut CB_REASON: i32 = 0;

extern "C" fn cd_callback_loop(_arg: *mut core::ffi::c_void) -> ! {
    loop {
        let sema_id = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(CB_SEMA_ID)) };
        if sema_id == 0 {
            prussia_kernel::thread::exit_thread();
        }
        let sema = unsafe { prussia_kernel::sema::Sema::from_id(sema_id) };
        let _ = sema.wait();
        // Sema::from_id takes ownership; keep the kernel semaphore
        // alive for the next iteration.
        core::mem::forget(sema);
        let reason = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(CB_REASON)) };
        if reason == -1 {
            prussia_kernel::thread::exit_thread();
        }
        let func = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(CB_FUNC)) };
        if let Some(f) = func {
            if reason != 0 {
                f(reason);
            }
        }
    }
}

/// `sceCdlFILE` (32 bytes, libcdvd-common.h).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct CdFile {
    /// File location (sector).
    pub lsn: u32,
    /// File size in bytes.
    pub size: u32,
    /// File name (body, up to 16 chars).
    pub name: [u8; 16],
    /// Date bytes (secs, mins, hours, day, mon, year_lo, year_hi, flags).
    pub date: [u8; 8],
}

impl CdFile {
    /// File name as a string slice.
    pub fn name_str(&self) -> &str {
        let end = self.name.iter().position(|&b| b == 0).unwrap_or(16);
        core::str::from_utf8(&self.name[..end]).unwrap_or("")
    }
}

const SERVER_SEARCHFILE: i32 = 0x8000_0597u32 as i32;

fn cd_end_callback(token: &mut prussia_kernel::InInterrupt, param: *mut core::ffi::c_void) {
    // libcdvd's generic callback: record the completion reason,
    // wake the EE callback thread (if any), then signal the
    // waiting synchronous reader.
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_REASON), COMPLETE);
        let cb_sema = core::ptr::read_volatile(core::ptr::addr_of!(CB_SEMA_ID));
        if cb_sema != 0 {
            let _ = prussia_kernel::sema::i_signal_sema(token, cb_sema);
        }
    }
    let sema_id = param as i32;
    let _ = prussia_kernel::sema::i_signal_sema(token, sema_id);
}

/// CDVD client bound to the IOP CDVD servers.
pub struct Cdvd {
    init_client: Client,
    disk_ready_client: Option<Client>,
    search_client: Option<Client>,
    ncmd_client: Option<Client>,
    scmd_client: Option<Client>,
    cdvdfsv_version: i32,
    cdvdman_version: i32,
}

impl Cdvd {
    /// Initialise CDVD (`sceCdInit` with mode `SCECdINIT`=0 semantics:
    /// bind + init call; versions reported by the server are kept).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(SERVER_INIT)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut client = match client {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        let init_mode: i32 = 0; // SCECdINIT
        static mut RECV16: Recv16Buf = Recv16Buf([0; 16]);
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV16) as *mut u8, 16)
        };
        client.call(0, &init_mode.to_ne_bytes(), recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(16) });
        let recv = unsafe { &(*core::ptr::addr_of!(RECV16)).0 };
        let word = |i: usize| i32::from_ne_bytes([recv[i * 4], recv[i * 4 + 1], recv[i * 4 + 2], recv[i * 4 + 3]]);
        Ok(Self {
            init_client: client,
            disk_ready_client: None,
            search_client: None,
            ncmd_client: None,
            scmd_client: None,
            cdvdfsv_version: word(1),
            cdvdman_version: word(2),
        })
    }

    /// CDVDFSV version reported at init.
    pub fn cdvdfsv_version(&self) -> i32 {
        self.cdvdfsv_version
    }

    /// CDVDMAN version reported at init.
    pub fn cdvdman_version(&self) -> i32 {
        self.cdvdman_version
    }

    /// Poll drive readiness (`sceCdDiskReady(mode)`): returns
    /// [`READY`], [`NOT_READY`] or a negative IOP error.
    pub fn disk_ready(&mut self, mode: i32) -> Result<i32> {
        if self.disk_ready_client.is_none() {
            let mut c = None;
            for _ in 0..2000 {
                let cl = Client::bind(SERVER_DISK_READY)?;
                if cl.server_bound() {
                    c = Some(cl);
                    break;
                }
            }
            self.disk_ready_client = Some(match c {
                Some(c) => c,
                None => return Err(SifError(E_RPC_BIND)),
            });
        }
        static mut RECV4: Recv4Buf = Recv4Buf([0; 4]);
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.disk_ready_client.as_mut().unwrap();
        client.call(0, &mode.to_ne_bytes(), recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        Ok(i32::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV4)).0 }))
    }

    /// Keep the init client alive for the Cdvd lifetime (it owns the bind).
    pub fn init_client_bound(&self) -> bool {
        self.init_client.server_bound()
    }

    /// Search the disc filesystem (`sceCdSearchFile`): `Ok(Some(file))`
    /// when found, `Ok(None)` when the server reports no match.
    pub fn search_file(&mut self, name: &str) -> Result<Option<CdFile>> {
        #[repr(C, align(16))]
        struct SearchPkt {
            padding: [u8; 32],
            name: [u8; 256],
            dest: usize,
        }
        static mut SEARCH_PKT: SearchPkt = SearchPkt {
            padding: [0; 32],
            name: [0; 256],
            dest: 0,
        };
        static mut RECV4: Recv4Buf = Recv4Buf([0; 4]);
        if self.search_client.is_none() {
            let mut c = None;
            for _ in 0..2000 {
                let cl = Client::bind(SERVER_SEARCHFILE)?;
                if cl.server_bound() {
                    c = Some(cl);
                    break;
                }
            }
            self.search_client = Some(match c {
                Some(c) => c,
                None => return Err(SifError(E_RPC_BIND)),
            });
        }
        let pkt = unsafe { &mut *core::ptr::addr_of_mut!(SEARCH_PKT) };
        pkt.padding = [0; 32];
        pkt.name = [0; 256];
        let bytes = name.as_bytes();
        let n = core::cmp::min(bytes.len(), 255);
        pkt.name[..n].copy_from_slice(&bytes[..n]);
        pkt.dest = pkt as *mut SearchPkt as usize;
        // Exact C packet size (32 + 256 + dest); the aligned
        // struct rounds its size up, so send the C size.
        let send = unsafe {
            core::slice::from_raw_parts(pkt as *const SearchPkt as *const u8, 292)
        };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.search_client.as_mut().unwrap();
        client.call(0, send, recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        let found = i32::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV4)).0 });
        if found == 0 {
            return Ok(None);
        }
        prussia_kernel::invalid_dcache(pkt as *const SearchPkt as *const u8, unsafe {
            (pkt as *const SearchPkt as *const u8).add(core::mem::size_of::<SearchPkt>())
        });
        let raw = unsafe { core::ptr::read(pkt as *const SearchPkt as *const u8 as *const [u8; 32]) };
        Ok(Some(CdFile {
            lsn: u32::from_ne_bytes([raw[0], raw[1], raw[2], raw[3]]),
            size: u32::from_ne_bytes([raw[4], raw[5], raw[6], raw[7]]),
            name: raw[8..24].try_into().unwrap(),
            date: raw[24..32].try_into().unwrap(),
        }))
    }

    /// Start the EE callback thread (`sceCdInitEeCB` equivalent)
    /// on the caller-provided `stack`; returns its thread id.
    /// Calling again only changes the thread priority, as in
    /// libcdvd. Completion of async reads is dispatched to the
    /// registered [`CallbackFunc`] from this thread.
    pub fn init_callback_thread(&mut self, priority: i32, stack: &'static mut [u8]) -> Result<i32> {
        unsafe {
            let existing = core::ptr::read_volatile(core::ptr::addr_of!(CB_THREAD_ID));
            if existing != 0 {
                let thread = prussia_kernel::thread::Thread::from_id(existing);
                let result = thread.change_priority(priority);
                core::mem::forget(thread);
                result.map_err(|e| SifError(e.0))?;
                return Ok(existing);
            }
        }
        let sema = prussia_kernel::sema::Sema::create(prussia_kernel::sema::SemaConfig::signalling())
            .map_err(|e| SifError(e.0))?;
        let sema_id = sema.id();
        core::mem::forget(sema);
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_SEMA_ID), sema_id);
        }
        let thread = prussia_kernel::thread::Thread::create(cd_callback_loop, stack, priority)
            .map_err(|e| SifError(e.0))?;
        let thread_id = thread.id();
        thread
            .start(core::ptr::null_mut())
            .map_err(|e| SifError(e.0))?;
        core::mem::forget(thread);
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_THREAD_ID), thread_id);
        }
        Ok(thread_id)
    }

    /// Register (or clear, with `None`) the EE completion
    /// callback; returns the previously registered function
    /// (`sceCdCallback` equivalent).
    pub fn set_callback(&mut self, func: Option<CallbackFunc>) -> Option<CallbackFunc> {
        unsafe {
            let old = core::ptr::read_volatile(core::ptr::addr_of!(CB_FUNC));
            core::ptr::write_volatile(core::ptr::addr_of_mut!(CB_FUNC), func);
            old
        }
    }

    fn bind_client(slot: &mut Option<Client>, sid: i32) -> Result<&mut Client> {
        if slot.is_none() {
            let mut c = None;
            for _ in 0..2000 {
                let cl = Client::bind(sid)?;
                if cl.server_bound() {
                    c = Some(cl);
                    break;
                }
            }
            *slot = Some(match c {
                Some(c) => c,
                None => return Err(SifError(E_RPC_BIND)),
            });
        }
        Ok(slot.as_mut().unwrap())
    }

    /// Synchronous sector read (`sceCdRead` via async n-cmd + sema):
    /// reads `sectors` sectors starting at `lbn` into `buf` (IOP DMA
    /// target, must be 64-byte aligned and at least
    /// `sectors * mode.sector_bytes()` long) and waits for completion.
    /// Returns 1 on completion (sceCdRead's async-accept value).
    pub fn read_sync(&mut self, lbn: u32, sectors: u32, buf: &mut [u8], mode: &CdRMode) -> Result<i32> {
        if buf.as_ptr() as usize % 64 != 0 {
            return Err(SifError(-1));
        }
        let need = sectors as usize * mode.sector_bytes();
        if buf.len() < need {
            return Err(SifError(-1));
        }
        static mut READ_DATA: WordsBuf<6> = WordsBuf([0; 6]);
        static mut INTR_DATA: WordsBuf<8> = WordsBuf([0; 8]);
        static mut CUR_POS: u32 = 0;
        static mut RECV4: Recv4Buf = Recv4Buf([0; 4]);
        let sema = prussia_kernel::sema::Sema::create(prussia_kernel::sema::SemaConfig::signalling())
            .map_err(|e| SifError(e.0))?;
        {
            let rd = unsafe { &mut (*core::ptr::addr_of_mut!(READ_DATA)).0 };
            rd[0] = lbn;
            rd[1] = sectors;
            rd[2] = buf.as_ptr() as u32;
            rd[3] = mode.trycount as u32 | ((mode.spindlctrl as u32) << 8) | ((mode.datapattern as u32) << 16);
            rd[4] = unsafe { core::ptr::addr_of_mut!(INTR_DATA) as u32 };
            rd[5] = unsafe { core::ptr::addr_of_mut!(CUR_POS) as u32 };
            unsafe { *core::ptr::addr_of_mut!(CUR_POS) = 0; }
        }
        prussia_kernel::sync_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(need) });
        let send = unsafe {
            core::slice::from_raw_parts(core::ptr::addr_of!(READ_DATA) as *const u8, 24)
        };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = Self::bind_client(&mut self.ncmd_client, SERVER_NCMD)?;
        client.call_async(NCMD_READ, send, recv, Some(cd_end_callback), sema.id() as *mut core::ffi::c_void)?;
        sema.wait().map_err(|e| SifError(e.0))?;
        prussia_kernel::invalid_dcache(buf.as_ptr(), unsafe { buf.as_ptr().add(need) });
        Ok(1)
    }

    /// Tray request (`sceCdTrayReq`, SCMD): `param` 0=open/1=close
    /// style codes per libcdvd; returns `(result, tray_state)`.
    pub fn tray_req(&mut self, param: i32) -> Result<(i32, u32)> {
        static mut RECV8: Recv8Buf = Recv8Buf([0; 8]);
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV8) as *mut u8, 8)
        };
        let client = Self::bind_client(&mut self.scmd_client, SERVER_SCMD)?;
        client.call(SCMD_TRAY_REQ, &param.to_ne_bytes(), recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(8) });
        let raw = unsafe { (*core::ptr::addr_of!(RECV8)).0 };
        let result = i32::from_ne_bytes([raw[0], raw[1], raw[2], raw[3]]);
        let traychk = u32::from_ne_bytes([raw[4], raw[5], raw[6], raw[7]]);
        Ok((result, traychk))
    }

    /// Read the Mechacon RTC (`sceCdReadClock`, SCMD 1). The IOP
    /// packet is `{ i32 result, sceCdCLOCK bcd[8] }`; BCD fields are
    /// decoded here. Errors when the call fails, the server reports
    /// failure, or a BCD nibble is invalid.
    pub fn read_clock(&mut self) -> Result<CdClock> {
        static mut RECV16: Recv16Buf = Recv16Buf([0; 16]);
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV16) as *mut u8, 16)
        };
        let client = Self::bind_client(&mut self.scmd_client, SERVER_SCMD)?;
        client.call(SCMD_READ_CLOCK, &[], recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(16) });
        let raw = unsafe { (*core::ptr::addr_of!(RECV16)).0 };
        let result = i32::from_ne_bytes([raw[0], raw[1], raw[2], raw[3]]);
        if result == 0 {
            return Err(SifError(-5));
        }
        // sceCdCLOCK BCD bytes: stat, sec, min, hour, pad, day, month, year
        let stat = raw[4];
        let second = bcd_decode(raw[5]).ok_or(SifError(-5))?;
        let minute = bcd_decode(raw[6]).ok_or(SifError(-5))?;
        let hour = bcd_decode(raw[7]).ok_or(SifError(-5))?;
        let day = bcd_decode(raw[9]).ok_or(SifError(-5))?;
        let month = bcd_decode(raw[10] & 0x7f).ok_or(SifError(-5))?;
        let year = bcd_decode(raw[11]).ok_or(SifError(-5))?;
        Ok(CdClock {
            stat,
            second,
            minute,
            hour,
            day,
            month,
            year,
        })
    }

    /// Disc media type (`sceCdGetDiskType`, SCMD): one of `media::*`
    /// or a negative kernel error.
    pub fn get_disk_type(&mut self) -> Result<i32> {
        static mut RECV4: Recv4Buf = Recv4Buf([0; 4]);
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = Self::bind_client(&mut self.scmd_client, SERVER_SCMD)?;
        client.call(SCMD_GET_DISK_TYPE, &[], recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        Ok(i32::from_ne_bytes(unsafe { (*core::ptr::addr_of!(RECV4)).0 }))
    }
}
