//! Memory-card access via the fileio client (`mc0:` device paths).
//! Modern ps2sdk libmc uses its own RPC; the fileio device path is the
//! compatible subset (open/read/write/seek/getstat/remove/mkdir) and is
//! what this module exposes.

use prussia_fileio::{File, FileIo, IoStat};
use prussia_sif::{Result, SifError};

fn mc_path(name: &str, out: &mut [u8; 280]) -> Result<usize> {
    // "mc0:" + name (name may already contain '/') -> byte length.
    let prefix = b"mc0:";
    if name.len() + prefix.len() >= out.len() {
        return Err(SifError(-22)); // EINVAL-ish, name too long
    }
    out[..4].copy_from_slice(prefix);
    out[4..4 + name.len()].copy_from_slice(name.as_bytes());
    let len = 4 + name.len();
    out[len] = 0;
    Ok(len)
}

fn path_str(buf: &[u8; 280], len: usize) -> &str {
    core::str::from_utf8(&buf[..len]).unwrap_or("")
}

/// Open a memory-card file (`mc0:<name>`).
pub fn open<'a>(io: &'a FileIo, name: &str, mode: i32) -> Result<File<'a>> {
    let mut buf = [0u8; 280];
    let len = mc_path(name, &mut buf)?;
    io.open(path_str(&buf, len), mode)
}

/// Stats for a memory-card path.
pub fn getstat(io: &FileIo, name: &str) -> Result<IoStat> {
    let mut buf = [0u8; 280];
    let len = mc_path(name, &mut buf)?;
    io.getstat(path_str(&buf, len))
}

/// Remove a memory-card file.
pub fn remove(io: &FileIo, name: &str) -> Result<i32> {
    let mut buf = [0u8; 280];
    let len = mc_path(name, &mut buf)?;
    io.remove(path_str(&buf, len))
}

/// Create a memory-card directory.
pub fn mkdir(io: &FileIo, name: &str) -> Result<i32> {
    let mut buf = [0u8; 280];
    let len = mc_path(name, &mut buf)?;
    io.mkdir(path_str(&buf, len))
}
