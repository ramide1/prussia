//! CDVD client (ps2sdk `sceCdInit`/`sceCdDiskReady` subset).

use core::convert::TryInto;

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

const SERVER_INIT: i32 = 0x8000_0592u32 as i32;
const SERVER_DISK_READY: i32 = 0x8000_059au32 as i32;

/// Drive ready result (`SCECdComplete`).
pub const READY: i32 = 2;
/// Drive busy/not ready (`SCECdNotReady`).
pub const NOT_READY: i32 = 6;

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

/// CDVD client bound to the IOP CDVD servers.
pub struct Cdvd {
    init_client: Client,
    disk_ready_client: Option<Client>,
    search_client: Option<Client>,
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
        static mut RECV16: [u8; 16] = [0; 16];
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV16) as *mut u8, 16)
        };
        client.call(0, &init_mode.to_ne_bytes(), recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(16) });
        let recv = unsafe { &*core::ptr::addr_of!(RECV16) };
        let word = |i: usize| i32::from_ne_bytes([recv[i * 4], recv[i * 4 + 1], recv[i * 4 + 2], recv[i * 4 + 3]]);
        Ok(Self {
            init_client: client,
            disk_ready_client: None,
            search_client: None,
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
        static mut RECV4: [u8; 4] = [0; 4];
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.disk_ready_client.as_mut().unwrap();
        client.call(0, &mode.to_ne_bytes(), recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        Ok(i32::from_ne_bytes(unsafe { *core::ptr::addr_of!(RECV4) }))
    }

    /// Keep the init client alive for the Cdvd lifetime (it owns the bind).
    pub fn init_client_bound(&self) -> bool {
        self.init_client.server_bound()
    }

    /// Search the disc filesystem (`sceCdSearchFile`): `Ok(Some(file))`
    /// when found, `Ok(None)` when the server reports no match.
    pub fn search_file(&mut self, name: &str) -> Result<Option<CdFile>> {
        #[repr(C)]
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
        static mut RECV4: [u8; 4] = [0; 4];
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
        let send = unsafe {
            core::slice::from_raw_parts(pkt as *const SearchPkt as *const u8, core::mem::size_of::<SearchPkt>())
        };
        let recv = unsafe {
            core::slice::from_raw_parts_mut(core::ptr::addr_of_mut!(RECV4) as *mut u8, 4)
        };
        let client = self.search_client.as_mut().unwrap();
        client.call(0, send, recv)?;
        prussia_kernel::invalid_dcache(recv.as_ptr(), unsafe { recv.as_ptr().add(4) });
        let found = i32::from_ne_bytes(unsafe { *core::ptr::addr_of!(RECV4) });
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
}
