//! Runtime `ET_EXEC` ELF loader for the EE (ps2sdk `elf-loader*`
//! equivalent, AFL 2.0 upstream): parses 32-bit little-endian MIPS
//! executables, copies `PT_LOAD` segments to their linked virtual
//! addresses, zeroes the rest of each segment, flushes caches, and
//! can call the entry point **in-process with controlled return**.
//!
//! Deliberate deviation from upstream: ps2sdk's loader stages a
//! second loader ELF in BRAM and replaces the running program via
//! `ExecPS2` (never returns). This crate loads in place and returns
//! control to the caller, which is what embedders/bootloaders in
//! Rust need. Partition arguments (`LoadELFFromFileWithPartition`)
//! have no equivalent because there is no program replacement; the
//! caller reads files via fileio itself.
//!
//! Safety: segments are range-checked (bounds, overflow, alignment
//! congruence, inter-segment overlap, entry inside an executable
//! segment, optional caller-protected ranges) before any byte is
//! written. Calling the entry is `unsafe`: the payload runs with
//! the caller's gp/sp unless its own entry sets them up.

#![no_std]
#![deny(missing_docs)]

extern crate alloc;

use alloc::vec::Vec;
use core::fmt::Write;

/// Loader options.
#[derive(Clone, Copy)]
pub struct LoadOptions {
    /// Print progress markers to the EE debug console (the
    /// "coloured" upstream variant; `false` = nocolour).
    pub verbose: bool,
    /// Address ranges `(start, end)` no segment may overlap
    /// (e.g. the loader's own image and stack).
    pub protected: &'static [(u32, u32)],
}

impl Default for LoadOptions {
    fn default() -> Self {
        Self {
            verbose: false,
            protected: &[],
        }
    }
}

/// A loaded executable image.
#[derive(Clone, Debug)]
pub struct LoadedElf {
    /// Entry point address (`e_entry`).
    pub entry: u32,
    /// Loaded segments as `(vaddr, memsz)` pairs.
    pub segments: Vec<(u32, u32)>,
}

/// Loader errors.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ElfLoadError {
    /// Not an ELF file.
    BadMagic,
    /// Not ELF32.
    UnsupportedClass,
    /// Not little-endian.
    UnsupportedData,
    /// `e_type` is not `ET_EXEC` (2).
    NotExecutable(u16),
    /// `e_machine` is not MIPS (8).
    UnsupportedMachine(u16),
    /// Header/program table/segment data runs past the buffer.
    Truncated,
    /// Program header is malformed (entry size, alignment, filesz>memsz).
    BadProgramHeader,
    /// Segment range overflows the address space.
    SegmentOverflow,
    /// Two segments overlap each other.
    OverlappingSegments,
    /// A segment overlaps a protected range.
    OverlappingProtected,
    /// Entry point is outside every executable segment.
    EntryOutsideSegments,
    /// Reading the file failed.
    Io,
}

const ET_EXEC: u16 = 2;
const EM_MIPS: u16 = 8;
const PT_LOAD: u32 = 1;
const PF_X: u32 = 1;
const EHDR_SIZE: usize = 52;
const PHDR_SIZE: usize = 32;
const MAX_IMAGE_BYTES: usize = 32 * 1024 * 1024;

fn rd_u16(data: &[u8], off: usize) -> Result<u16, ElfLoadError> {
    let b = data.get(off..off + 2).ok_or(ElfLoadError::Truncated)?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}

fn rd_u32(data: &[u8], off: usize) -> Result<u32, ElfLoadError> {
    let b = data.get(off..off + 4).ok_or(ElfLoadError::Truncated)?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn ranges_overlap(a: (u32, u32), b: (u32, u32)) -> bool {
    // Ranges are (start, end) with u64 math to avoid overflow games.
    let (a0, a1) = (a.0 as u64, a.1 as u64);
    let (b0, b1) = (b.0 as u64, b.1 as u64);
    a0 < b1 && b0 < a1
}

/// Load an `ET_EXEC` image from memory.
pub fn load_from_memory(bytes: &[u8], opts: &LoadOptions) -> Result<LoadedElf, ElfLoadError> {
    if bytes.len() < 16 || bytes[0] != 0x7f || bytes[1] != b'E' || bytes[2] != b'L' || bytes[3] != b'F' {
        return Err(ElfLoadError::BadMagic);
    }
    if bytes[4] != 1 {
        return Err(ElfLoadError::UnsupportedClass);
    }
    if bytes[5] != 1 {
        return Err(ElfLoadError::UnsupportedData);
    }
    let ty = rd_u16(bytes, 16)?;
    if ty != ET_EXEC {
        return Err(ElfLoadError::NotExecutable(ty));
    }
    let machine = rd_u16(bytes, 18)?;
    if machine != EM_MIPS {
        return Err(ElfLoadError::UnsupportedMachine(machine));
    }
    let entry = rd_u32(bytes, 24)?;
    let phoff = rd_u32(bytes, 28)? as usize;
    let phentsize = rd_u16(bytes, 42)? as usize;
    let phnum = rd_u16(bytes, 44)? as usize;
    if phentsize < PHDR_SIZE {
        return Err(ElfLoadError::BadProgramHeader);
    }
    let table_end = phoff
        .checked_add(phnum.checked_mul(phentsize).ok_or(ElfLoadError::Truncated)?)
        .ok_or(ElfLoadError::Truncated)?;
    if phoff < EHDR_SIZE || table_end > bytes.len() {
        return Err(ElfLoadError::Truncated);
    }

    // First pass: validate everything before writing a byte.
    let mut segments: Vec<(u32, u32)> = Vec::new(); // (vaddr, memsz)
    let mut entry_ok = false;
    for i in 0..phnum {
        let base = phoff + i * phentsize;
        let ptype = rd_u32(bytes, base)?;
        if ptype != PT_LOAD {
            continue;
        }
        let offset = rd_u32(bytes, base + 4)?;
        let vaddr = rd_u32(bytes, base + 8)?;
        let filesz = rd_u32(bytes, base + 16)?;
        let memsz = rd_u32(bytes, base + 20)?;
        let flags = rd_u32(bytes, base + 24)?;
        let align = rd_u32(bytes, base + 28)?;
        if filesz > memsz {
            return Err(ElfLoadError::BadProgramHeader);
        }
        if align > 1 {
            if !align.is_power_of_two()
                || (vaddr % align) != (offset % align)
            {
                return Err(ElfLoadError::BadProgramHeader);
            }
        }
        let off_end = (offset as u64) + (filesz as u64);
        if off_end > bytes.len() as u64 {
            return Err(ElfLoadError::Truncated);
        }
        let va_end = (vaddr as u64) + (memsz as u64);
        if va_end > u32::MAX as u64 {
            return Err(ElfLoadError::SegmentOverflow);
        }
        let range = (vaddr, vaddr + memsz);
        for &existing in segments.iter() {
            if ranges_overlap(range, existing) {
                return Err(ElfLoadError::OverlappingSegments);
            }
        }
        for &prot in opts.protected {
            if ranges_overlap(range, prot) {
                return Err(ElfLoadError::OverlappingProtected);
            }
        }
        if flags & PF_X != 0 && entry >= range.0 && entry < range.1 {
            entry_ok = true;
        }
        segments.push(range);
    }
    if segments.is_empty() || !entry_ok {
        return Err(ElfLoadError::EntryOutsideSegments);
    }

    // Second pass: copy + zero, then flush caches.
    let mut idx = 0usize;
    for i in 0..phnum {
        let base = phoff + i * phentsize;
        if rd_u32(bytes, base)? != PT_LOAD {
            continue;
        }
        let offset = rd_u32(bytes, base + 4)? as usize;
        let vaddr = rd_u32(bytes, base + 8)?;
        let filesz = rd_u32(bytes, base + 16)? as usize;
        let memsz = rd_u32(bytes, base + 20)? as usize;
        unsafe {
            let dst = vaddr as *mut u8;
            core::ptr::copy_nonoverlapping(bytes.as_ptr().add(offset), dst, filesz);
            if memsz > filesz {
                core::ptr::write_bytes(dst.add(filesz), 0, memsz - filesz);
            }
            prussia_kernel::sync_dcache(dst, dst.add(memsz));
        }
        if opts.verbose {
            let _ = writeln!(
                prussia_debug::EEOut,
                "[elfloader] segment {} vaddr={:#x} filesz={} memsz={}",
                idx,
                vaddr,
                filesz,
                memsz
            );
        }
        idx += 1;
    }
    prussia_kernel::flush_cache(0);
    prussia_kernel::flush_cache(2);
    if opts.verbose {
        let _ = writeln!(prussia_debug::EEOut, "[elfloader] entry={:#x}", entry);
    }
    Ok(LoadedElf { entry, segments })
}

/// Load an `ET_EXEC` image from a file via `prussia_fileio`.
pub fn load_from_file(path: &str, opts: &LoadOptions) -> Result<LoadedElf, ElfLoadError> {
    let io = prussia_fileio::FileIo::init().map_err(|_| ElfLoadError::Io)?;
    let mut file = io
        .open(path, prussia_fileio::O_RDONLY)
        .map_err(|_| ElfLoadError::Io)?;
    let mut data: Vec<u8> = Vec::new();
    let mut buf = [0u8; 8192];
    loop {
        let n = file.read(&mut buf).map_err(|_| ElfLoadError::Io)?;
        if n == 0 {
            break;
        }
        data.extend_from_slice(&buf[..n]);
        if data.len() > MAX_IMAGE_BYTES {
            return Err(ElfLoadError::Truncated);
        }
    }
    load_from_memory(&data, opts)
}

/// Call the loaded entry point and return its `i32` result.
///
/// # Safety
/// The payload must be a valid EE program that returns to its
/// caller (e.g. sets up its own gp/sp or needs none). Jumping into
/// a payload that calls `KExit`/never returns will not come back.
pub unsafe fn call_entry(loaded: &LoadedElf) -> i32 {
    let entry_fn: extern "C" fn() -> i32 = core::mem::transmute(loaded.entry as usize);
    entry_fn()
}

/// Convenience: load from memory and immediately call the entry.
///
/// # Safety
/// Same requirements as [`call_entry`].
pub unsafe fn load_and_call(bytes: &[u8], opts: &LoadOptions) -> Result<i32, ElfLoadError> {
    let loaded = load_from_memory(bytes, opts)?;
    Ok(call_entry(&loaded))
}
