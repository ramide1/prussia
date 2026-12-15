//! AHX player client (ps2sdk `ee/rpc/ahx` port): binds
//! the `AHX_IRX` (0xC001D0E) IOP server, uploads song data
//! into the module's IOP buffer through the EE uncached
//! IOP window, and drives init/play/pause/sub-song/volume/
//! boost/oversampling/quit.
//!
//! Deviations from upstream (all documented):
//! - The bind loop is bounded (upstream spins forever);
//!   failures surface as typed `SifError`s instead of
//!   hangs or silent success.
//! - `load_song` takes a caller scratch buffer instead of
//!   `malloc` (this crate is `no_std` without a heap
//!   guarantee), and rejects songs larger than the
//!   50 KiB IOP buffer (upstream would overflow it).
//! - Two upstream EE-client bugs are PRESERVED for wire
//!   compatibility: `subsong()` sends the `AHX_PAUSE`
//!   command (not `AHX_SUBSONG`), and `set_volume()`
//!   sends the `AHX_QUIT` command (not `AHX_SETVOLUME`)
//!   with the percentage in `sbuff[0]` (the IOP handler
//!   reads `sbuff[1]`). Both are marked at their sites.

use prussia_fileio::{FileIo, O_RDONLY};
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `AHX_IRX` service id.
pub const AHX_IRX: i32 = 0x0C00_1D0E;
/// `AHX_INIT`.
pub const CMD_INIT: i32 = 0x01;
/// `AHX_PLAY`.
pub const CMD_PLAY: i32 = 0x02;
/// `AHX_PAUSE`.
pub const CMD_PAUSE: i32 = 0x03;
/// `AHX_QUIT`.
pub const CMD_QUIT: i32 = 0x04;
/// `AHX_LOADSONG`.
pub const CMD_LOADSONG: i32 = 0x05;
/// `AHX_SETVOLUME`.
pub const CMD_SETVOLUME: i32 = 0x06;
/// `AHX_SETBOOST`.
pub const CMD_SETBOOST: i32 = 0x07;
/// `AHX_OVERSAMPLING`.
pub const CMD_OVERSAMPLING: i32 = 0x08;
/// `AHX_SUBSONG`.
pub const CMD_SUBSONG: i32 = 0x09;

/// IOP song buffer capacity (upstream `mod_buffer[50*1024]`).
pub const SONG_BUFFER_CAP: usize = 50 * 1024;

/// EE mapped IOP memory base.
const IOP_MEM: usize = 0xBC00_0000;

/// AHX player client.
pub struct Ahx {
    client: Client,
    sbuff: [u32; 16],
    songbuffer_addr: u32,
}

impl Ahx {
    /// Bind (bounded) and `AHX_Init`; captures the IOP
    /// song-buffer address from reply word 1.
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut bound = None;
        for _ in 0..2000 {
            let c = Client::bind(AHX_IRX)?;
            if c.server_bound() {
                bound = Some(c);
                break;
            }
        }
        let client = match bound {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        let mut ahx = Self {
            client,
            sbuff: [0; 16],
            songbuffer_addr: 0,
        };
        ahx.call_cmd(CMD_INIT)?;
        ahx.songbuffer_addr = ahx.sbuff[1];
        Ok(ahx)
    }

    fn call_cmd(&mut self, cmd: i32) -> Result<()> {
        let send: &[u8] = unsafe {
            core::slice::from_raw_parts(self.sbuff.as_ptr() as *const u8, 64)
        };
        let mut recv = [0u8; 64];
        self.client.call(cmd, send, &mut recv)?;
        let words: &[u32] = unsafe {
            core::slice::from_raw_parts(recv.as_ptr() as *const u32, 16)
        };
        self.sbuff.copy_from_slice(words);
        Ok(())
    }

    /// IOP song-buffer address reported by `AHX_Init`.
    pub fn songbuffer_addr(&self) -> u32 {
        self.songbuffer_addr
    }

    /// `AHX_Play`.
    pub fn play(&mut self) -> Result<()> {
        self.call_cmd(CMD_PLAY)
    }

    /// `AHX_Pause`.
    pub fn pause(&mut self) -> Result<()> {
        self.call_cmd(CMD_PAUSE)
    }

    /// `AHX_SubSong` — PRESERVED UPSTREAM BUG: sends the
    /// `AHX_PAUSE` command with the subsong number in
    /// `sbuff[0]` (upstream `ahx_rpc.c`).
    pub fn subsong(&mut self, song_no: i32) -> Result<()> {
        self.sbuff[0] = song_no as u32;
        self.call_cmd(CMD_PAUSE)
    }

    /// `AHX_SetVolume` — PRESERVED UPSTREAM BUG: sends the
    /// `AHX_QUIT` command with the percentage in
    /// `sbuff[0]`; the IOP handler reads `sbuff[1]`, so a
    /// real volume change can't happen through this path
    /// upstream either (upstream `ahx_rpc.c`).
    pub fn set_volume(&mut self, volume_percentage: i32) -> Result<()> {
        self.sbuff[0] = volume_percentage as u32;
        self.call_cmd(CMD_QUIT)
    }

    /// `AHX_SetBoost` (each increment ≈ +100% level).
    pub fn set_boost(&mut self, boost_value: i32) -> Result<()> {
        self.sbuff[0] = boost_value as u32;
        self.call_cmd(CMD_SETBOOST)
    }

    /// `AHX_ToggleOversampling`.
    pub fn toggle_oversampling(&mut self) -> Result<()> {
        self.call_cmd(CMD_OVERSAMPLING)
    }

    /// `AHX_Quit`.
    pub fn quit(&mut self) -> Result<()> {
        self.call_cmd(CMD_QUIT)
    }

    /// Upload `data` to the IOP song buffer and load it;
    /// returns the subsong count (reply word 1).
    pub fn load_song_buffer(&mut self, data: &[u8]) -> Result<i32> {
        if data.len() > SONG_BUFFER_CAP {
            return Err(SifError(-1));
        }
        // EE kernel threads run privileged: no kmode shim
        // needed (interrupts::free replaces DI/EI).
        prussia_rt::interrupts::free(|| {
            let dst = (self.songbuffer_addr as usize).wrapping_add(IOP_MEM) as *mut u8;
            for (i, &b) in data.iter().enumerate() {
                unsafe {
                    core::ptr::write_volatile(dst.add(i), b);
                }
            }
        });
        self.sbuff[0] = data.len() as u32;
        self.call_cmd(CMD_LOADSONG)?;
        Ok(self.sbuff[1] as i32)
    }

    /// Read `path` into `scratch` and load it as a song.
    /// `scratch` must hold the whole file (upstream uses
    /// `malloc`); files that don't fit return `Err`.
    pub fn load_song_file(&mut self, io: &FileIo, path: &str, scratch: &mut [u8]) -> Result<i32> {
        let mut file = io.open(path, O_RDONLY)?;
        let mut total = 0usize;
        loop {
            if total >= scratch.len() {
                return Err(SifError(-1));
            }
            match file.read(&mut scratch[total..]) {
                Ok(0) => break,
                Ok(n) => total += n,
                Err(e) => return Err(e),
            }
        }
        self.load_song_buffer(&scratch[..total])
    }
}
