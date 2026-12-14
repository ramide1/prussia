//! Memory-card RPC client (ps2sdk `libmc` port, AFL 2.0): bind to
//! the IOP mcman/mcserv servers and operate synchronously over
//! their asynchronous protocol (each operation is issued with
//! `call_async` and waited on a completion semaphore, with the
//! end-callback fixups libmc performs for get-info/read/chdir/
//! read-page appended data, exactly as in `libmc.c`).
//!
//! Both protocol generations are supported and auto-detected at
//! [`McCard::init`] (XMCMAN/XMCSERV first, MCMAN/MCSERV fallback),
//! like upstream. Operations restricted to one generation return
//! [`SifError`] with [`RES_DENIED_PERMIT`] on the other. The
//! DEV9-interface bind (sid `0x80000480`) is not exposed; the
//! SIO2 interface (sid `0x80000400`) is what libmc's `mcInit`
//! always sets up.
//!
//! Note: `mcman` is a late-loaded IOP module; on PCSX2 `-elf`
//! boots its entry point does not run (see capability map), so
//! binding fails with a typed error there. On hardware/real
//! BIOS boot the ROM mcman registers normally.

use prussia_kernel::sema::{i_signal_sema, Sema, SemaConfig};
use prussia_kernel::InInterrupt;
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// RPC service id for the SIO2 mc interface (`libmc_rpc_init`).
pub const MC_SID_SIO2: i32 = 0x8000_0400u32 as i32;
/// RPC service id for the DEV9 mc interface (bound only).
pub const MC_SID_DEV9: i32 = 0x8000_0480u32 as i32;

/// `sceMcResSucceed`.
pub const RES_SUCCEED: i32 = 0;
/// `sceMcResChangedCard`.
pub const RES_CHANGED_CARD: i32 = -1;
/// `sceMcResNoFormat`.
pub const RES_NO_FORMAT: i32 = -2;
/// `sceMcResFullDevice`.
pub const RES_FULL_DEVICE: i32 = -3;
/// `sceMcResNoEntry`.
pub const RES_NO_ENTRY: i32 = -4;
/// `sceMcResDeniedPermit` (also the "RPC unhandled" marker at init).
pub const RES_DENIED_PERMIT: i32 = -5;
/// `sceMcResNotEmpty`.
pub const RES_NOT_EMPTY: i32 = -6;
/// `sceMcResUpLimitHandle`.
pub const RES_UP_LIMIT_HANDLE: i32 = -7;

/// `sceMcTypeNoCard`.
pub const TYPE_NONE: i32 = 0;
/// `sceMcTypePS1`.
pub const TYPE_PS1: i32 = 1;
/// `sceMcTypePS2`.
pub const TYPE_PS2: i32 = 2;
/// `sceMcTypePDA`.
pub const TYPE_PDA: i32 = 3;

/// Open mode: readable (`sceMcFileAttrReadable`).
pub const OPEN_READ: i32 = 0x01;
/// Open mode: writable (`sceMcFileAttrWriteable`).
pub const OPEN_WRITE: i32 = 0x02;
/// Open mode: executable (`sceMcFileAttrExecutable`).
pub const OPEN_EXEC: i32 = 0x04;
/// Open mode: create file (`sceMcFileCreateFile`).
pub const OPEN_CREATE: i32 = 0x0200;
/// Internal mode used by mkdir (`sceMcFileCreateDir`).
pub const OPEN_CREATE_DIR: i32 = 0x0040;

/// `mcDescParam_t` (48 bytes, libmc-common.h). Alignment 16
/// (size already a multiple of 16) for SIFDMA.
#[repr(C, align(16))]
struct DescParam {
    fd: i32,
    port: i32,
    slot: i32,
    size: i32,
    offset: i32,
    origin: i32,
    buffer: u32,
    param: u32,
    data: [u8; 16],
}

const _: () = assert!(core::mem::size_of::<DescParam>() == 48);
const _: () = assert!(core::mem::offset_of!(DescParam, data) == 32);

/// `libmc_name_param_stru` (name-based command parameter).
/// Alignment 16 for SIFDMA; the C size is 1044 (see NAME_PARAM_SIZE).
#[repr(C, align(16))]
struct NameParam {
    port: i32,
    slot: i32,
    flags: i32,
    maxent: i32,
    /// Union of `m_mcT` (getdir/set-info table) and `m_curdir`.
    ptr: u32,
    name: [u8; 1024],
}

// Aligned size rounds 1044 up to 1056; sends use NAME_PARAM_SIZE.
const _: () = assert!(core::mem::size_of::<NameParam>() == 1056);

/// `mcRpcStat_t` (init result for the XMCMAN protocol).
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct RpcStat {
    result: i32,
    mcserv_version: u32,
    mcman_version: u32,
}

/// `sceMcStDateTime` (libmc-common.h).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct McDateTime {
    /// Reserved (also carries the unknown byte in libmc.h's version).
    pub resv: u8,
    /// Seconds.
    pub sec: u8,
    /// Minutes.
    pub min: u8,
    /// Hour.
    pub hour: u8,
    /// Day of month.
    pub day: u8,
    /// Month.
    pub month: u8,
    /// Year.
    pub year: u16,
}

const _: () = assert!(core::mem::size_of::<McDateTime>() == 8);

/// `sceMcTblGetDir` (64 bytes, libmc.h): one directory entry.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct McTblGetDir {
    /// Creation date/time.
    pub created: McDateTime,
    /// Modification date/time.
    pub modified: McDateTime,
    /// File size in bytes.
    pub file_size: u32,
    /// File attributes (`sceMcFileAttr*` bits).
    pub attr_file: u16,
    /// Reserved.
    pub reserve1: u16,
    /// Reserved.
    pub reserve2: u32,
    /// PocketStation application number.
    pub pda_apl_no: u32,
    /// Entry name (32 bytes, NUL-terminated when shorter).
    pub entry_name: [u8; 32],
}

const _: () = assert!(core::mem::size_of::<McTblGetDir>() == 64);

impl McTblGetDir {
    /// Entry name as a string slice.
    pub fn name_str(&self) -> &str {
        let end = self.entry_name.iter().position(|&b| b == 0).unwrap_or(32);
        core::str::from_utf8(&self.entry_name[..end]).unwrap_or("")
    }
}

/// `mcIcon` (libmc.h): parsed `icon.sys` header layout. Icons are
/// plain files read/written with [`McFile`]; libmc exposes no
/// dedicated get/put-icon RPC.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct McIcon {
    /// Header magic, `"PS2D"`.
    pub head: [u8; 4],
    /// Icon type (`MCICON_TYPE_*` in libmc.h).
    pub icon_type: u16,
    /// New-line position within the title name.
    pub nl_offset: u16,
    /// Unknown.
    pub unknown2: u32,
    /// Transparency.
    pub trans: u32,
    /// Background colors (4 x RGBA ints).
    pub bg_col: [i32; 16],
    /// Light directions (3 x float4).
    pub light_dir: [f32; 12],
    /// Light colors (3 x float4).
    pub light_col: [f32; 12],
    /// Ambient light (float4).
    pub light_ambient: [f32; 4],
    /// Application title (SJIS, 34 u16 units).
    pub title: [u16; 34],
    /// View icon filename.
    pub view: [u8; 64],
    /// Copy icon filename.
    pub copy: [u8; 64],
    /// Delete icon filename.
    pub del: [u8; 64],
    /// Unknown padding.
    pub unknown3: [u8; 512],
}

/// Card information returned by [`McCard::get_info`].
#[derive(Clone, Copy, Debug)]
pub struct McInfo {
    /// Card type (`TYPE_*`).
    pub card_type: i32,
    /// Free blocks.
    pub free_blocks: i32,
    /// 1 when formatted, 0 otherwise.
    pub formatted: i32,
    /// Raw mc result code of the get-info call (`RES_*`).
    pub result: i32,
}

/// Detected mcman/mcserv protocol generation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum McProto {
    /// Old MCMAN/MCSERV commands (`0x70..`).
    Old,
    /// XMCMAN/XMCSERV commands (`0xFE`, `0x01..`).
    Xmc,
}

// Unified command indices (see the mcRpcCmd tables in libmc.c;
// EraseBlock/ReadPage/WritePage slot into the old table's tail).
const CMD_INIT: usize = 0;
const CMD_GET_INFO: usize = 1;
const CMD_OPEN: usize = 2;
const CMD_CLOSE: usize = 3;
const CMD_SEEK: usize = 4;
const CMD_READ: usize = 5;
const CMD_WRITE: usize = 6;
const CMD_FLUSH: usize = 7;
const CMD_CH_DIR: usize = 8;
const CMD_GET_DIR: usize = 9;
const CMD_SET_INFO: usize = 10;
const CMD_DELETE: usize = 11;
const CMD_FORMAT: usize = 12;
const CMD_UNFORMAT: usize = 13;
const CMD_GET_ENT: usize = 14;
const CMD_CHG_PRITY: usize = 15;
const CMD_CHECK_BLOCK: usize = 16;
const CMD_ERASE_BLOCK: usize = 14;
const CMD_READ_PAGE: usize = 15;
const CMD_WRITE_PAGE: usize = 16;

const RPC_CMD_OLD: [i32; 17] = [
    0x70, 0x78, 0x71, 0x72, 0x75, 0x73, 0x74, 0x7A, 0x7B, 0x76, 0x7C, 0x79, 0x77, 0x80, 0x7D,
    0x7E, 0x7F,
];
const RPC_CMD_XMC: [i32; 17] = [
    0xFE, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x0A, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x12,
    0x14, 0x33,
];

/// How the end callback must post-process appended data.
#[derive(Clone, Copy)]
enum EndMode {
    SignalOnly,
    GetInfoOld,
    GetInfoNew,
    ReadOld,
    ReadNew,
    StoreDir,
    ReadPage,
}

struct EndCtx {
    sema_id: i32,
    mode: EndMode,
}

/// 16-byte aligned RPC scratch buffer.
#[repr(C, align(16))]
struct Buf192([u8; 192]);
#[repr(C, align(16))]
struct Buf1024([u8; 1024]);
#[repr(C, align(16))]
struct Buf12([u8; 12]);

/// Exact C size of `libmc_name_param_stru` (the aligned Rust
/// struct rounds up; send the C size).
const NAME_PARAM_SIZE: usize = 1044;

static mut DESC: DescParam = DescParam {
    fd: 0,
    port: 0,
    slot: 0,
    size: 0,
    offset: 0,
    origin: 0,
    buffer: 0,
    param: 0,
    data: [0; 16],
};
static mut NAMEP: NameParam = NameParam {
    port: 0,
    slot: 0,
    flags: 0,
    maxent: 0,
    ptr: 0,
    name: [0; 1024],
};
static mut ENDPARAM: Buf192 = Buf192([0; 192]);
static mut CURDIR: Buf1024 = Buf1024([0; 1024]);
static mut PAGEBUF: Buf1024 = Buf1024([0; 1024]);
static mut RECV: Buf12 = Buf12([0; 12]);
static mut END_CTX: EndCtx = EndCtx {
    sema_id: 0,
    mode: EndMode::SignalOnly,
};
static mut INFO_TYPE: i32 = 0;
static mut INFO_FREE: i32 = 0;
static mut INFO_FORMATTED: i32 = 0;
static mut CURDIR_OUT_LEN: usize = 0;

/// Uncached-segment alias of an EE address (libmc's UNCACHED_SEG):
/// IOP-shared buffers are accessed uncached in end callbacks.
fn uncached(addr: usize) -> *mut u8 {
    (addr | 0x2000_0000) as *mut u8
}

unsafe fn read_u32_uncached(addr: usize) -> u32 {
    core::ptr::read_volatile(uncached(addr) as *const u32)
}

unsafe fn copy_uncached_to_cached(dst: *mut u8, src_addr: usize, len: usize) {
    let src = uncached(src_addr);
    for i in 0..len {
        let b = core::ptr::read_volatile(src.add(i));
        core::ptr::write_volatile(dst.add(i), b);
    }
}

unsafe fn copy_uncached_to_uncached(dst_addr: usize, src_addr: usize, len: usize) {
    let dst = uncached(dst_addr);
    let src = uncached(src_addr);
    for i in 0..len {
        let b = core::ptr::read_volatile(src.add(i));
        core::ptr::write_volatile(dst.add(i), b);
    }
}

fn mc_end_callback(token: &mut InInterrupt, param: *mut core::ffi::c_void) {
    let ctx = unsafe { &mut *(param as *mut EndCtx) };
    unsafe {
        match ctx.mode {
            EndMode::SignalOnly => {}
            EndMode::GetInfoOld | EndMode::GetInfoNew => {
                let base = core::ptr::addr_of_mut!(ENDPARAM) as usize;
                let card_type = read_u32_uncached(base) as i32;
                let free = read_u32_uncached(base + 4) as i32;
                let formatted = if matches!(ctx.mode, EndMode::GetInfoNew) {
                    read_u32_uncached(base + 144) as i32
                } else {
                    // Old servers cannot report formatting: derive
                    // it (mcGetInfoApdxOld). Result is in RECV.
                    let result = i32::from_ne_bytes([
                        (*core::ptr::addr_of!(RECV)).0[0],
                        (*core::ptr::addr_of!(RECV)).0[1],
                        (*core::ptr::addr_of!(RECV)).0[2],
                        (*core::ptr::addr_of!(RECV)).0[3],
                    ]);
                    if card_type == TYPE_NONE || result == RES_NO_FORMAT {
                        0
                    } else {
                        1
                    }
                };
                core::ptr::write_volatile(core::ptr::addr_of_mut!(INFO_TYPE), card_type);
                core::ptr::write_volatile(core::ptr::addr_of_mut!(INFO_FREE), free);
                core::ptr::write_volatile(core::ptr::addr_of_mut!(INFO_FORMATTED), formatted);
            }
            EndMode::ReadOld | EndMode::ReadNew => {
                // mcReadFixAlign{Old,New}: copy edge bytes the IOP
                // staged in endparam src1/src2 to their dests.
                let base = core::ptr::addr_of_mut!(ENDPARAM) as usize;
                let size1 = read_u32_uncached(base) as i32;
                let size2 = read_u32_uncached(base + 4) as i32;
                let dest1 = read_u32_uncached(base + 8) as usize;
                let dest2 = read_u32_uncached(base + 12) as usize;
                if size1 > 0 && dest1 != 0 {
                    copy_uncached_to_uncached(dest1, base + 16, size1 as usize);
                }
                if size2 > 0 && dest2 != 0 {
                    let src_off = if matches!(ctx.mode, EndMode::ReadOld) {
                        32
                    } else {
                        80
                    };
                    copy_uncached_to_uncached(dest2, base + src_off, size2 as usize);
                }
            }
            EndMode::StoreDir => {
                // mcStoreDir: copy the C string from the IOP-filled
                // curdir buffer into our output buffer.
                let base = core::ptr::addr_of_mut!(CURDIR) as usize;
                let out = core::ptr::addr_of_mut!(CURDIR_OUT) as *mut u8;
                let mut len = 0usize;
                while len < 1023
                    && core::ptr::read_volatile(uncached(base + len)) != 0
                {
                    len += 1;
                }
                copy_uncached_to_cached(out, base, len);
                core::ptr::write_volatile(out.add(len), 0);
                core::ptr::write_volatile(core::ptr::addr_of_mut!(CURDIR_OUT_LEN), len);
            }
            EndMode::ReadPage => {
                // libmc_ReadAlignFunction.
                let base = core::ptr::addr_of_mut!(PAGEBUF) as usize;
                let dest1 = read_u32_uncached(base + 8) as usize;
                let misaligned = dest1 & 0xF;
                if misaligned != 0 && dest1 != 0 {
                    let first = 16 - misaligned;
                    copy_uncached_to_uncached(dest1, base + 16, first);
                    // Tail bytes live at data1 + first + 0x1F0 in
                    // libmc's layout (port of the C fixup verbatim).
                    copy_uncached_to_uncached(
                        dest1 + first,
                        base + 16 + first + 0x1F0,
                        misaligned,
                    );
                }
            }
        }
    }
    let _ = i_signal_sema(token, ctx.sema_id);
}

static mut CURDIR_OUT: Buf1024 = Buf1024([0; 1024]);

/// Memory-card client bound to the IOP mcman/mcserv servers.
pub struct McCard {
    client: Option<Client>,
    proto: McProto,
    mcserv_version: u32,
    mcman_version: u32,
}

impl McCard {
    /// Bind and initialise (`mcInit` equivalent): probe XMCMAN
    /// first, fall back to old MCMAN on `RES_DENIED_PERMIT`.
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(MC_SID_SIO2)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut client = match client {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        // Flush with an invalid fd on both command tables (this
        // prime the old server's result path; port of libmc).
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = -1;
            let send = core::slice::from_raw_parts(
                core::ptr::addr_of!(DESC) as *const u8,
                core::mem::size_of::<DescParam>(),
            );
            let recv = core::slice::from_raw_parts_mut(
                core::ptr::addr_of_mut!(RECV) as *mut u8,
                4,
            );
            let _ = client.call(RPC_CMD_XMC[CMD_FLUSH], send, recv);
            let _ = client.call(RPC_CMD_OLD[CMD_FLUSH], send, recv);
        }
        // Try XMCMAN init.
        let stat = unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            *desc = DescParam {
                fd: 0,
                port: 0,
                slot: 0,
                size: 0,
                offset: 0,
                origin: 0,
                buffer: 0,
                param: 0,
                data: [0; 16],
            };
            prussia_kernel::sync_dcache(
                core::ptr::addr_of!(DESC) as *const u8,
                (core::ptr::addr_of!(DESC) as *const u8).add(core::mem::size_of::<DescParam>()),
            );
            let send = core::slice::from_raw_parts(
                core::ptr::addr_of!(DESC) as *const u8,
                core::mem::size_of::<DescParam>(),
            );
            let recv = core::slice::from_raw_parts_mut(
                core::ptr::addr_of_mut!(RECV) as *mut u8,
                12,
            );
            client.call(RPC_CMD_XMC[CMD_INIT], send, recv)?;
            prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(12) });
            *(core::ptr::addr_of!(RECV) as *const RpcStat)
        };
        if stat.result != RES_DENIED_PERMIT {
            if stat.mcserv_version < 0x205 {
                return Err(SifError(-120));
            }
            if stat.mcman_version < 0x206 {
                return Err(SifError(-121));
            }
            return Ok(Self {
                client: Some(client),
                proto: McProto::Xmc,
                mcserv_version: stat.mcserv_version,
                mcman_version: stat.mcman_version,
            });
        }
        // Fall back to old MCMAN (init offset marker -217).
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.offset = -217;
            prussia_kernel::sync_dcache(
                core::ptr::addr_of!(DESC) as *const u8,
                (core::ptr::addr_of!(DESC) as *const u8).add(core::mem::size_of::<DescParam>()),
            );
            let send = core::slice::from_raw_parts(
                core::ptr::addr_of!(DESC) as *const u8,
                core::mem::size_of::<DescParam>(),
            );
            let recv = core::slice::from_raw_parts_mut(
                core::ptr::addr_of_mut!(RECV) as *mut u8,
                4,
            );
            client.call(RPC_CMD_OLD[CMD_INIT], send, recv)?;
            prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        }
        let result = i32::from_ne_bytes(unsafe {
            *(core::ptr::addr_of!(RECV) as *const [u8; 4])
        });
        if result == RES_DENIED_PERMIT {
            return Err(SifError(-122));
        }
        Ok(Self {
            client: Some(client),
            proto: McProto::Old,
            mcserv_version: 0,
            mcman_version: 0,
        })
    }

    /// Detected protocol generation.
    pub fn proto(&self) -> McProto {
        self.proto
    }

    /// mcserv version (XMCMAN only; 0 on the old protocol).
    pub fn mcserv_version(&self) -> u32 {
        self.mcserv_version
    }

    /// mcman version (XMCMAN only; 0 on the old protocol).
    pub fn mcman_version(&self) -> u32 {
        self.mcman_version
    }

    fn cmd(&self, index: usize) -> i32 {
        match self.proto {
            McProto::Old => RPC_CMD_OLD[index],
            McProto::Xmc => RPC_CMD_XMC[index],
        }
    }

    fn require_old(&self) -> Result<()> {
        if self.proto == McProto::Old {
            Ok(())
        } else {
            Err(SifError(RES_DENIED_PERMIT))
        }
    }

    fn require_xmc(&self) -> Result<()> {
        if self.proto == McProto::Xmc {
            Ok(())
        } else {
            Err(SifError(RES_DENIED_PERMIT))
        }
    }

    /// Issue one async RPC and wait for its end callback; returns
    /// the 4-byte result word.
    fn exec(&mut self, cmd_index: usize, use_desc: bool, mode: EndMode) -> Result<i32> {
        let sema = Sema::create(SemaConfig::signalling()).map_err(|e| SifError(e.0))?;
        unsafe {
            let ctx = &mut *core::ptr::addr_of_mut!(END_CTX);
            ctx.sema_id = sema.id();
            ctx.mode = mode;
        }
        let cmd = self.cmd(cmd_index);
        let client = self.client.as_mut().expect("McCard not initialised");
        let call_result = if use_desc {
            let send = unsafe {
                core::slice::from_raw_parts(
                    core::ptr::addr_of!(DESC) as *const u8,
                    core::mem::size_of::<DescParam>(),
                )
            };
            let recv = unsafe {
                core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV) as *mut u8, 4)
            };
            unsafe {
                prussia_kernel::sync_dcache(send.as_ptr(), send.as_ptr().add(send.len()));
            }
            client.call_async(
                cmd,
                send,
                recv,
                Some(mc_end_callback),
                unsafe { core::ptr::addr_of_mut!(END_CTX) as *mut core::ffi::c_void },
            )
        } else {
            let send = unsafe {
                core::slice::from_raw_parts(
                    core::ptr::addr_of!(NAMEP) as *const u8,
                    NAME_PARAM_SIZE,
                )
            };
            let recv = unsafe {
                core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV) as *mut u8, 4)
            };
            unsafe {
                prussia_kernel::sync_dcache(send.as_ptr(), send.as_ptr().add(send.len()));
            }
            client.call_async(
                cmd,
                send,
                recv,
                Some(mc_end_callback),
                unsafe { core::ptr::addr_of_mut!(END_CTX) as *mut core::ffi::c_void },
            )
        };
        call_result?;
        sema.wait().map_err(|e| SifError(e.0))?;
        unsafe {
            prussia_kernel::invalid_dcache(
                core::ptr::addr_of!(RECV) as *const u8,
                (core::ptr::addr_of!(RECV) as *const u8).add(4),
            );
        }
        Ok(i32::from_ne_bytes(unsafe {
            *(core::ptr::addr_of!(RECV) as *const [u8; 4])
        }))
    }

    fn set_name(&mut self, port: i32, slot: i32, flags: i32, maxent: i32, ptr: u32, name: &str) {
        unsafe {
            let p = &mut *core::ptr::addr_of_mut!(NAMEP);
            p.port = port;
            p.slot = slot;
            p.flags = flags;
            p.maxent = maxent;
            p.ptr = ptr;
            p.name = [0; 1024];
            let n = core::cmp::min(name.len(), 1023);
            p.name[..n].copy_from_slice(&name.as_bytes()[..n]);
        }
    }

    /// Card info for (`port`, `slot`): type, free blocks and
    /// formatted flag, plus the raw result code.
    pub fn get_info(&mut self, port: i32, slot: i32) -> Result<McInfo> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.port = port;
            desc.slot = slot;
            desc.param = core::ptr::addr_of_mut!(ENDPARAM) as u32;
            match self.proto {
                McProto::Old => {
                    desc.size = 1;
                    desc.offset = 1;
                    desc.origin = 1;
                }
                McProto::Xmc => {
                    desc.size = 1;
                    desc.offset = 1;
                    desc.origin = 1;
                }
            }
            prussia_kernel::sync_dcache(
                core::ptr::addr_of_mut!(ENDPARAM) as *const u8,
                (core::ptr::addr_of_mut!(ENDPARAM) as *const u8).add(192),
            );
            core::ptr::write_volatile(core::ptr::addr_of_mut!(INFO_TYPE), 0);
            core::ptr::write_volatile(core::ptr::addr_of_mut!(INFO_FREE), 0);
            core::ptr::write_volatile(core::ptr::addr_of_mut!(INFO_FORMATTED), 0);
        }
        let mode = if self.proto == McProto::Old {
            EndMode::GetInfoOld
        } else {
            EndMode::GetInfoNew
        };
        let result = self.exec(CMD_GET_INFO, true, mode)?;
        Ok(McInfo {
            card_type: unsafe { core::ptr::read_volatile(core::ptr::addr_of!(INFO_TYPE)) },
            free_blocks: unsafe { core::ptr::read_volatile(core::ptr::addr_of!(INFO_FREE)) },
            formatted: unsafe { core::ptr::read_volatile(core::ptr::addr_of!(INFO_FORMATTED)) },
            result,
        })
    }

    /// Open (`port`, `slot`, `name`) with `mode` (`OPEN_*` bits).
    pub fn open(&mut self, port: i32, slot: i32, name: &str, mode: i32) -> Result<McFile<'_>> {
        self.set_name(port, slot, mode, 0, 0, name);
        let fd = self.exec(CMD_OPEN, false, EndMode::SignalOnly)?;
        if fd < 0 {
            return Err(SifError(fd));
        }
        Ok(McFile { card: self, fd })
    }

    /// Create a directory (`mcMkDir` = open with `OPEN_CREATE_DIR`).
    pub fn mkdir(&mut self, port: i32, slot: i32, name: &str) -> Result<i32> {
        self.set_name(port, slot, OPEN_CREATE_DIR, 0, 0, name);
        self.exec(CMD_OPEN, false, EndMode::SignalOnly)
    }

    /// Change directory; returns the current-directory path length
    /// written into `current` (NUL-terminated when it fits).
    pub fn chdir(
        &mut self,
        port: i32,
        slot: i32,
        new_dir: &str,
        current: &mut [u8],
    ) -> Result<(i32, usize)> {
        unsafe {
            core::ptr::write_volatile(core::ptr::addr_of_mut!(CURDIR_OUT_LEN), 0);
        }
        self.set_name(
            port,
            slot,
            0,
            0,
            core::ptr::addr_of_mut!(CURDIR) as u32,
            new_dir,
        );
        let result = self.exec(CMD_CH_DIR, false, EndMode::StoreDir)?;
        let len = unsafe { core::ptr::read_volatile(core::ptr::addr_of!(CURDIR_OUT_LEN)) };
        let n = core::cmp::min(len, current.len());
        unsafe {
            core::ptr::copy_nonoverlapping(
                core::ptr::addr_of!(CURDIR_OUT) as *const u8,
                current.as_mut_ptr(),
                n,
            );
        }
        Ok((result, len))
    }

    /// List a directory into `table`; returns the raw result code.
    pub fn get_dir(
        &mut self,
        port: i32,
        slot: i32,
        name: &str,
        mode: u32,
        table: &mut [McTblGetDir],
    ) -> Result<i32> {
        self.set_name(port, slot, mode as i32, table.len() as i32, table.as_mut_ptr() as u32, name);
        if !table.is_empty() {
            prussia_kernel::sync_dcache(
                table.as_ptr() as *const u8,
                unsafe { (table.as_ptr() as *const u8).add(table.len() * core::mem::size_of::<McTblGetDir>()) },
            );
        }
        self.exec(CMD_GET_DIR, false, EndMode::SignalOnly)
    }

    /// Set file info (`flags` are the `sceMcFileInfo*` bits).
    pub fn set_file_info(
        &mut self,
        port: i32,
        slot: i32,
        name: &str,
        info: &McTblGetDir,
        flags: u32,
    ) -> Result<i32> {
        unsafe {
            let buf = core::ptr::addr_of_mut!(CURDIR) as *mut McTblGetDir;
            core::ptr::write(buf, *info);
            prussia_kernel::flush_cache(0);
        }
        self.set_name(
            port,
            slot,
            flags as i32,
            0,
            core::ptr::addr_of_mut!(CURDIR) as u32,
            name,
        );
        self.exec(CMD_SET_INFO, false, EndMode::SignalOnly)
    }

    /// Delete a file (`mcDelete`).
    pub fn delete(&mut self, port: i32, slot: i32, name: &str) -> Result<i32> {
        self.set_name(port, slot, 0, 0, 0, name);
        self.exec(CMD_DELETE, false, EndMode::SignalOnly)
    }

    /// Format a card (old+new protocol). Destructive.
    pub fn format(&mut self, port: i32, slot: i32) -> Result<i32> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.port = port;
            desc.slot = slot;
        }
        self.exec(CMD_FORMAT, true, EndMode::SignalOnly)
    }

    /// Unformat a card. Destructive.
    pub fn unformat(&mut self, port: i32, slot: i32) -> Result<i32> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.port = port;
            desc.slot = slot;
        }
        self.exec(CMD_UNFORMAT, true, EndMode::SignalOnly)
    }

    /// Free entry count for `path` (XMCMAN only).
    pub fn get_ent_space(&mut self, port: i32, slot: i32, path: &str) -> Result<i32> {
        self.require_xmc()?;
        self.set_name(port, slot, 0, 0, 0, path);
        self.exec(CMD_GET_ENT, false, EndMode::SignalOnly)
    }

    /// Rename via set-info (XMCMAN only).
    pub fn rename(&mut self, port: i32, slot: i32, old_name: &str, new_name: &str) -> Result<i32> {
        self.require_xmc()?;
        unsafe {
            let info = core::ptr::addr_of_mut!(CURDIR) as *mut McTblGetDir;
            core::ptr::write_bytes(info, 0, 1);
            let name = &mut (*info).entry_name;
            let n = core::cmp::min(new_name.len(), 31);
            name[..n].copy_from_slice(&new_name.as_bytes()[..n]);
            prussia_kernel::flush_cache(0);
        }
        self.set_name(
            port,
            slot,
            0x10,
            0,
            core::ptr::addr_of_mut!(CURDIR) as u32,
            old_name,
        );
        self.exec(CMD_SET_INFO, false, EndMode::SignalOnly)
    }

    /// Erase a block (old MCMAN only).
    pub fn erase_block(&mut self, port: i32, slot: i32, block: i32, mode: i32) -> Result<i32> {
        self.require_old()?;
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.port = port;
            desc.slot = slot;
            desc.offset = block;
            desc.origin = mode;
        }
        self.exec(CMD_ERASE_BLOCK, true, EndMode::SignalOnly)
    }

    /// Read one 512-byte page (old MCMAN only).
    pub fn read_page(&mut self, port: i32, slot: i32, page: u32, buffer: &mut [u8; 512]) -> Result<i32> {
        self.require_old()?;
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = page as i32;
            desc.port = port;
            desc.slot = slot;
            desc.buffer = buffer.as_mut_ptr() as u32;
            desc.param = core::ptr::addr_of_mut!(PAGEBUF) as u32;
        }
        prussia_kernel::sync_dcache(buffer.as_ptr(), unsafe { buffer.as_ptr().add(512) });
        let result = self.exec(CMD_READ_PAGE, true, EndMode::ReadPage)?;
        prussia_kernel::invalid_dcache(buffer.as_ptr(), unsafe { buffer.as_ptr().add(512) });
        Ok(result)
    }

    /// Write one 512-byte page (old MCMAN only).
    pub fn write_page(&mut self, port: i32, slot: i32, page: i32, buffer: &[u8; 512]) -> Result<i32> {
        self.require_old()?;
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = page;
            desc.port = port;
            desc.slot = slot;
            desc.buffer = buffer.as_ptr() as u32;
            let misaligned = desc.buffer & 0xF;
            if misaligned != 0 {
                let first = 16 - misaligned as usize;
                desc.data[..first].copy_from_slice(&buffer.as_slice()[..first]);
                // Tail bytes from the page end (libmc layout).
                let tail_src = (desc.buffer as usize + first + 0x1F0) as *const u8;
                desc.data[first..16].copy_from_slice(core::slice::from_raw_parts(tail_src, misaligned as usize));
            }
        }
        prussia_kernel::flush_cache(0);
        self.exec(CMD_WRITE_PAGE, true, EndMode::SignalOnly)
    }

    fn fd_op(&mut self, cmd_index: usize, fd: i32, mode: EndMode) -> Result<i32> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = fd;
        }
        self.exec(cmd_index, true, mode)
    }

    fn read_fd(&mut self, fd: i32, buffer: &mut [u8]) -> Result<i32> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = fd;
            desc.size = buffer.len() as i32;
            desc.buffer = buffer.as_mut_ptr() as u32;
            desc.param = core::ptr::addr_of_mut!(ENDPARAM) as u32;
            prussia_kernel::sync_dcache(buffer.as_ptr(), buffer.as_ptr().add(buffer.len()));
            prussia_kernel::sync_dcache(
                core::ptr::addr_of_mut!(ENDPARAM) as *const u8,
                (core::ptr::addr_of_mut!(ENDPARAM) as *const u8).add(192),
            );
        }
        let mode = if self.proto == McProto::Old {
            EndMode::ReadOld
        } else {
            EndMode::ReadNew
        };
        let result = self.exec(CMD_READ, true, mode)?;
        prussia_kernel::invalid_dcache(buffer.as_ptr(), unsafe { buffer.as_ptr().add(buffer.len()) });
        Ok(result)
    }

    fn write_fd(&mut self, fd: i32, buffer: &[u8]) -> Result<i32> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = fd;
            let size = buffer.len() as i32;
            let buf_addr = buffer.as_ptr() as usize;
            if size < 17 {
                desc.size = 0;
                desc.origin = size;
                desc.buffer = 0;
            } else {
                // libmc's alignment split, verbatim arithmetic.
                let prefix = (((buf_addr - 1) & !0xF) as i32) - ((buf_addr - 16) as i32);
                desc.size = size - prefix;
                desc.origin = prefix;
                desc.buffer = (buf_addr as i32 + prefix) as u32;
            }
            let prefix = desc.origin as usize;
            desc.data[..prefix].copy_from_slice(&buffer[..prefix]);
        }
        prussia_kernel::flush_cache(0);
        self.exec(CMD_WRITE, true, EndMode::SignalOnly)
    }

    fn seek_fd(&mut self, fd: i32, offset: i32, origin: i32) -> Result<i32> {
        unsafe {
            let desc = &mut *core::ptr::addr_of_mut!(DESC);
            desc.fd = fd;
            desc.offset = offset;
            desc.origin = origin;
        }
        self.exec(CMD_SEEK, true, EndMode::SignalOnly)
    }
}

/// An open memory-card file (fd from [`McCard::open`]).
pub struct McFile<'a> {
    card: &'a mut McCard,
    fd: i32,
}

impl<'a> McFile<'a> {
    /// Raw mc file descriptor.
    pub fn fd(&self) -> i32 {
        self.fd
    }

    /// Read into `buffer`; `Ok(())` on `RES_SUCCEED`.
    pub fn read(&mut self, buffer: &mut [u8]) -> Result<()> {
        let result = self.card.read_fd(self.fd, buffer)?;
        if result < 0 {
            Err(SifError(result))
        } else {
            Ok(())
        }
    }

    /// Write `buffer`; `Ok(())` on `RES_SUCCEED`.
    pub fn write(&mut self, buffer: &[u8]) -> Result<()> {
        let result = self.card.write_fd(self.fd, buffer)?;
        if result < 0 {
            Err(SifError(result))
        } else {
            Ok(())
        }
    }

    /// Seek; `origin` is `SEEK_SET`/`SEEK_CUR`/`SEEK_END` (0/1/2).
    pub fn seek(&mut self, offset: i32, origin: i32) -> Result<i32> {
        self.card.seek_fd(self.fd, offset, origin)
    }

    /// Flush pending writes for this fd.
    pub fn flush(&mut self) -> Result<i32> {
        self.card.fd_op(CMD_FLUSH, self.fd, EndMode::SignalOnly)
    }

    /// Close the file; returns the raw result code.
    pub fn close(self) -> Result<i32> {
        let McFile { card, fd } = self;
        card.fd_op(CMD_CLOSE, fd, EndMode::SignalOnly)
    }
}
