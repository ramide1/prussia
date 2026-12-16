//! Relocatable ELF (ERL) loader for the EE, Rust equivalent of
//! ps2sdk `ee/erl` (`erl.c`/`lookupa.c`/`recycle.c`).
//!
//! Loads ELF32 little-endian MIPS *relocatable* objects (`ET_REL`)
//! into freshly allocated (or caller-supplied) memory, copies their
//! `PROGBITS`/`NOBITS` sections, applies `R_MIPS_32`, `R_MIPS_26`,
//! `R_MIPS_HI16` and `R_MIPS_LO16` relocations (the same set
//! `erl.c:apply_reloc` implements), resolves external symbols
//! against a registry of host globals plus the exports of
//! previously loaded modules, flushes the caches, and hands back
//! module ids whose symbols can be looked up for calling.
//!
//! Deviations from ps2sdk, deliberate:
//! - Unresolved external relocations are a typed error at load
//!   time instead of ps2sdk's deferred "loosy" relocations: the
//!   caller registers host symbols (or loads providers) before
//!   loading dependents, and a bad module can never half-apply.
//! - The symbol hash table is a plain vector scan; loaded-module
//!   counts in EE homebrew are tiny.
//!
//! Executing loaded code is the caller's responsibility: look up a
//! symbol address with [`Erloader::find_symbol`] and transmute it
//! to a function pointer in `unsafe` code, as with any dynamic
//! loading. All parsing and relocation targets are range-checked
//! before any byte is written.

#![no_std]
#![deny(missing_docs)]

extern crate alloc;

use alloc::string::String;
use alloc::vec::Vec;
use core::alloc::Layout;

/// Errors returned by the ERL loader.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ErlError {
    /// Buffer does not start with the ELF magic.
    BadMagic,
    /// `EI_CLASS` is not ELF32.
    UnsupportedClass,
    /// `EI_DATA` is not little-endian.
    UnsupportedData,
    /// `e_type` is not `ET_REL` (1).
    NotRelocatable,
    /// `e_machine` is not MIPS (8).
    UnsupportedMachine,
    /// Header or section/symbol/relocation table runs past the buffer.
    Truncated,
    /// Section header table or a section's alignment is malformed.
    BadSectionHeader,
    /// No `SHT_SYMTAB` section.
    MissingSymtab,
    /// The symbol table's linked string table is missing or malformed.
    MissingStrtab,
    /// Symbol entries are malformed (bad index, bad name offset, ...).
    BadSymbolTable,
    /// Relocation section header is malformed.
    BadRelocationSection,
    /// Relocation type is not implemented (only NONE/32/26/HI16/LO16).
    UnsupportedRelocation(u32),
    /// Symbol type of a relocation target is not understood.
    UnsupportedSymbolType(u8),
    /// Relocation offset lies outside its target section.
    RelocationOutOfRange,
    /// A relocation (or lookup) names a symbol nobody provides.
    /// `name` holds the symbol name truncated to 32 bytes.
    UnresolvedSymbol {
        /// Truncated symbol name bytes.
        name: [u8; 32],
        /// Number of valid bytes in `name`.
        len: u8,
    },
    /// No module with that id (invalid or already unloaded).
    UnknownModule,
    /// No memory available for the loaded image.
    OutOfMemory,
    /// File I/O while loading from a file failed.
    Io,
}

fn unresolved(name: &str) -> ErlError {
    let bytes = name.as_bytes();
    let mut buf = [0u8; 32];
    let n = core::cmp::min(bytes.len(), 32);
    buf[..n].copy_from_slice(&bytes[..n]);
    ErlError::UnresolvedSymbol {
        name: buf,
        len: n as u8,
    }
}

/// A loaded ERL module image and its exported symbols.
pub struct ErModule {
    /// Base address of the loaded image (owned allocation or caller memory).
    base: *mut u8,
    /// Loaded image size in bytes.
    size: usize,
    /// Allocation size (>=16, the layout used when freeing).
    alloc_size: usize,
    /// Whether the image is owned by this module (freed on unload).
    owned: bool,
    /// Module name from its `erl_id` pointer symbol, when present.
    name: Option<String>,
    /// Exported `name -> address` pairs.
    exports: Vec<(String, u32)>,
}

/// Registry of loaded modules and host-provided global symbols.
pub struct Erloader {
    modules: Vec<Option<ErModule>>,
    globals: Vec<(String, u32)>,
}

impl Default for Erloader {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Erloader {
    fn drop(&mut self) {
        for slot in self.modules.drain(..) {
            if let Some(module) = slot {
                module.release();
            }
        }
    }
}

impl ErModule {
    fn release(self) {
        if self.owned && !self.base.is_null() && self.alloc_size > 0 {
            if let Ok(layout) = Layout::from_size_align(self.alloc_size, 16) {
                unsafe { alloc::alloc::dealloc(self.base, layout) };
            }
        }
        // exports/name drop normally here, recycling their buffers.
    }
}

/// ELF32 constants.
const ET_REL: u16 = 1;
const EM_MIPS: u16 = 8;
const SHT_PROGBITS: u32 = 1;
const SHT_SYMTAB: u32 = 2;
const SHT_STRTAB: u32 = 3;
const SHT_NOBITS: u32 = 8;
const SHT_REL: u32 = 9;
const SHT_RELA: u32 = 4;
const SHN_UNDEF: u16 = 0;
const SHN_ABS: u16 = 0xfff1;
const STT_NOTYPE: u8 = 0;
const STT_OBJECT: u8 = 1;
const STT_FUNC: u8 = 2;
const STT_SECTION: u8 = 3;
const STB_GLOBAL: u8 = 1;
const STB_WEAK: u8 = 2;
const R_MIPS_NONE: u32 = 0;
const R_MIPS_32: u32 = 2;
const R_MIPS_26: u32 = 4;
const R_MIPS_HI16: u32 = 5;
const R_MIPS_LO16: u32 = 6;

const EHDR_SIZE: usize = 52;
const SHDR_SIZE: usize = 40;
const SYM_SIZE: usize = 16;
const MAX_ALIGN: u32 = 4096;

#[derive(Clone, Copy)]
struct Section {
    typ: u32,
    offset: u32,
    size: u32,
    link: u32,
    info: u32,
    addralign: u32,
    entsize: u32,
    loaded_off: u32,
    loaded: bool,
}

#[derive(Clone, Copy)]
struct Symbol {
    name_off: u32,
    value: u32,
    info: u8,
    shndx: u16,
}

fn rd_u16(data: &[u8], off: usize) -> Result<u16, ErlError> {
    let b = data.get(off..off + 2).ok_or(ErlError::Truncated)?;
    Ok(u16::from_le_bytes([b[0], b[1]]))
}

fn rd_u32(data: &[u8], off: usize) -> Result<u32, ErlError> {
    let b = data.get(off..off + 4).ok_or(ErlError::Truncated)?;
    Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
}

fn align_up(value: u32, align: u32) -> Result<u32, ErlError> {
    if align <= 1 {
        return Ok(value);
    }
    if !align.is_power_of_two() || align > MAX_ALIGN {
        return Err(ErlError::BadSectionHeader);
    }
    let mask = align - 1;
    value
        .checked_add(mask)
        .map(|v| v & !mask)
        .ok_or(ErlError::BadSectionHeader)
}

fn strtab_str<'a>(strtab: &'a [u8], name_off: u32) -> Result<&'a str, ErlError> {
    let start = name_off as usize;
    let rest = strtab.get(start..).ok_or(ErlError::BadSymbolTable)?;
    let end = rest
        .iter()
        .position(|&c| c == 0)
        .ok_or(ErlError::BadSymbolTable)?;
    core::str::from_utf8(&rest[..end]).map_err(|_| ErlError::BadSymbolTable)
}

fn apply_reloc(word_ptr: *mut u8, typ: u32, addr: u32) -> Result<(), ErlError> {
    let word = unsafe { core::ptr::read_unaligned(word_ptr as *const u32) };
    let new_word = match typ {
        R_MIPS_NONE => word,
        R_MIPS_32 => word.wrapping_add(addr),
        R_MIPS_26 => {
            (word & 0xfc00_0000) | (((word & 0x03ff_ffff).wrapping_add(addr >> 2)) & 0x03ff_ffff)
        }
        R_MIPS_HI16 => {
            let imm = (word as i16) as i32;
            let carry = if (addr & 0xffff) >= 0x8000 && (word & 0xf) == 0 {
                1
            } else {
                0
            };
            let v = (imm + (addr >> 16) as i32 + carry) & 0xffff;
            (word & 0xffff_0000) | (v as u32)
        }
        R_MIPS_LO16 => {
            let imm = (word as i16) as i32;
            let v = (imm + (addr & 0xffff) as i32) & 0xffff;
            (word & 0xffff_0000) | (v as u32)
        }
        other => return Err(ErlError::UnsupportedRelocation(other)),
    };
    if typ != R_MIPS_NONE {
        unsafe { core::ptr::write_unaligned(word_ptr as *mut u32, new_word) };
    }
    Ok(())
}

impl Erloader {
    /// Create an empty loader (no modules, no host globals).
    pub fn new() -> Self {
        Self {
            modules: Vec::new(),
            globals: Vec::new(),
        }
    }

    /// Register a host-program symbol (label -> address) that ERL
    /// relocations may resolve against. Re-registering a name
    /// replaces its address.
    pub fn add_global_symbol(&mut self, name: &str, addr: u32) {
        for entry in self.globals.iter_mut() {
            if entry.0 == name {
                entry.1 = addr;
                return;
            }
        }
        self.globals.push((String::from(name), addr));
    }

    fn lookup_external(&self, name: &str) -> Option<u32> {
        for (n, addr) in self.globals.iter() {
            if n == name {
                return Some(*addr);
            }
        }
        for slot in self.modules.iter().rev() {
            if let Some(module) = slot {
                for (n, addr) in module.exports.iter() {
                    if n == name {
                        return Some(*addr);
                    }
                }
            }
        }
        None
    }

    /// Load and relocate an ERL image from `buffer`, allocating the
    /// loaded image from the global allocator. Returns the module
    /// id for [`unload`](Self::unload) and per-module lookups.
    pub fn load(&mut self, buffer: &[u8]) -> Result<usize, ErlError> {
        self.load_inner(buffer, None)
    }

    /// Load and relocate an ERL image into caller-supplied memory
    /// at `addr` (the `*_to_addr` variant of ps2sdk: no allocation;
    /// the caller guarantees `addr` has room and alignment for the
    /// image, and keeps it alive while the module is loaded).
    ///
    /// # Safety
    /// `addr` must be 16-byte aligned and reserved for the whole
    /// loaded size (see [`module_size`](Self::module_size) of a
    /// failed dynamic load, or the section sizes of the image).
    pub unsafe fn load_to_addr(
        &mut self,
        buffer: &[u8],
        addr: *mut u8,
    ) -> Result<usize, ErlError> {
        self.load_inner(buffer, Some(addr))
    }

    /// Load and relocate an ERL image read from `path` via fileio
    /// (the `load_erl_from_file` equivalent).
    fn read_erl_file(io: &prussia_fileio::FileIo, path: &str) -> Result<Vec<u8>, ErlError> {
        let mut file = io
            .open(path, prussia_fileio::O_RDONLY)
            .map_err(|_| ErlError::Io)?;
        let size = file
            .seek(0, prussia_fileio::SeekFrom::End)
            .map_err(|_| ErlError::Io)?;
        file.seek(0, prussia_fileio::SeekFrom::Start)
            .map_err(|_| ErlError::Io)?;
        if size < 0 {
            return Err(ErlError::Io);
        }
        let size = size as usize;
        let mut buf: Vec<u8> = Vec::new();
        buf.resize(size, 0);
        let mut read = 0usize;
        while read < size {
            let n = file
                .read(&mut buf[read..])
                .map_err(|_| ErlError::Io)?;
            if n == 0 {
                break;
            }
            read += n;
        }
        if read != size {
            return Err(ErlError::Io);
        }
        Ok(buf)
    }

    /// Load and relocate an ERL image read from `path` via fileio
    /// (the `load_erl_from_file` equivalent).
    pub fn load_file(
        &mut self,
        io: &prussia_fileio::FileIo,
        path: &str,
    ) -> Result<usize, ErlError> {
        let buf = Self::read_erl_file(io, path)?;
        self.load(&buf)
    }

    /// `load_erl_from_file_to_addr` equivalent: read the image
    /// from `path` and load it into caller-supplied memory.
    ///
    /// # Safety
    /// Same requirements as [`load_to_addr`](Self::load_to_addr).
    pub unsafe fn load_file_to_addr(
        &mut self,
        io: &prussia_fileio::FileIo,
        path: &str,
        addr: *mut u8,
    ) -> Result<usize, ErlError> {
        let buf = Self::read_erl_file(io, path)?;
        self.load_to_addr(&buf, addr)
    }

    /// `find_erl` equivalent: module id by its `erl_id` name, if
    /// a module with that name is currently loaded.
    pub fn find_module_by_name(&self, name: &str) -> Option<usize> {
        self.modules.iter().position(|slot| {
            matches!(slot, Some(m) if m.name.as_deref() == Some(name))
        })
    }

    /// `erl_flush_symbols` equivalent: drop every resolvable
    /// symbol (host globals plus all loaded modules' exports).
    /// Modules stay loaded (images intact); later loads can
    /// re-register symbols. Upstream flushes per-module on
    /// unload and globally via the symbol hash table; here the
    /// tables are the `globals`/`exports` vectors.
    pub fn flush_symbols(&mut self) {
        self.globals.clear();
        for slot in self.modules.iter_mut() {
            if let Some(module) = slot {
                module.exports.clear();
            }
        }
    }

    /// Unload a module: its exports stop resolving and its image
    /// memory is recycled to the allocator (caller memory from
    /// [`load_to_addr`](Self::load_to_addr) is simply released).
    pub fn unload(&mut self, id: usize) -> Result<(), ErlError> {
        let slot = self.modules.get_mut(id).ok_or(ErlError::UnknownModule)?;
        match slot.take() {
            Some(module) => {
                module.release();
                Ok(())
            }
            None => Err(ErlError::UnknownModule),
        }
    }

    /// Resolve `name` against host globals first, then the exports
    /// of loaded modules from newest to oldest (the
    /// `erl_find_symbol` search order in ps2sdk).
    pub fn find_symbol(&self, name: &str) -> Result<u32, ErlError> {
        self.lookup_external(name)
            .ok_or_else(|| unresolved(name))
    }

    /// Resolve `name` in one module's exports only.
    pub fn module_symbol(&self, id: usize, name: &str) -> Result<u32, ErlError> {
        let module = self
            .modules
            .get(id)
            .and_then(|s| s.as_ref())
            .ok_or(ErlError::UnknownModule)?;
        for (n, addr) in module.exports.iter() {
            if n == name {
                return Ok(*addr);
            }
        }
        Err(unresolved(name))
    }

    /// Base address of a loaded module image, if still loaded.
    pub fn module_base(&self, id: usize) -> Option<u32> {
        self.modules
            .get(id)
            .and_then(|s| s.as_ref())
            .map(|m| m.base as u32)
    }

    /// Size in bytes of a loaded module image, if still loaded.
    pub fn module_size(&self, id: usize) -> Option<usize> {
        self.modules.get(id).and_then(|s| s.as_ref()).map(|m| m.size)
    }

    /// `erl_id` name of a module, when it defines that symbol.
    pub fn module_name(&self, id: usize) -> Option<&str> {
        self.modules
            .get(id)
            .and_then(|s| s.as_ref())
            .and_then(|m| m.name.as_deref())
    }

    /// Number of module slots (loaded plus unloaded).
    pub fn module_count(&self) -> usize {
        self.modules.len()
    }

    fn load_inner(&mut self, buffer: &[u8], at: Option<*mut u8>) -> Result<usize, ErlError> {
        if buffer.len() < EHDR_SIZE {
            return Err(ErlError::Truncated);
        }
        if &buffer[0..4] != b"\x7fELF" {
            return Err(ErlError::BadMagic);
        }
        if buffer[4] != 1 {
            return Err(ErlError::UnsupportedClass);
        }
        if buffer[5] != 1 {
            return Err(ErlError::UnsupportedData);
        }
        if rd_u16(buffer, 16)? != ET_REL {
            return Err(ErlError::NotRelocatable);
        }
        if rd_u16(buffer, 18)? != EM_MIPS {
            return Err(ErlError::UnsupportedMachine);
        }
        let shoff = rd_u32(buffer, 32)? as usize;
        let shentsize = rd_u16(buffer, 46)? as usize;
        let shnum = rd_u16(buffer, 48)? as usize;
        if shentsize != SHDR_SIZE {
            return Err(ErlError::BadSectionHeader);
        }
        let sh_end = shoff
            .checked_add(shnum.checked_mul(SHDR_SIZE).ok_or(ErlError::Truncated)?)
            .ok_or(ErlError::Truncated)?;
        if sh_end > buffer.len() {
            return Err(ErlError::Truncated);
        }

        let mut sections: Vec<Section> = Vec::with_capacity(shnum);
        for i in 0..shnum {
            let off = shoff + i * SHDR_SIZE;
            sections.push(Section {
                typ: rd_u32(buffer, off + 4)?,
                offset: rd_u32(buffer, off + 16)?,
                size: rd_u32(buffer, off + 20)?,
                link: rd_u32(buffer, off + 24)?,
                info: rd_u32(buffer, off + 28)?,
                addralign: rd_u32(buffer, off + 32)?,
                entsize: rd_u32(buffer, off + 36)?,
                loaded_off: 0,
                loaded: false,
            });
        }

        // Symbol table and its linked string table.
        let symtab_idx = sections
            .iter()
            .position(|s| s.typ == SHT_SYMTAB)
            .ok_or(ErlError::MissingSymtab)?;
        let symtab = sections[symtab_idx];
        if symtab.entsize as usize != SYM_SIZE || symtab.size % SYM_SIZE as u32 != 0 {
            return Err(ErlError::BadSymbolTable);
        }
        let strtab_idx = symtab.link as usize;
        let strtab_sec = sections
            .get(strtab_idx)
            .ok_or(ErlError::MissingStrtab)?;
        if strtab_sec.typ != SHT_STRTAB {
            return Err(ErlError::MissingStrtab);
        }
        let strtab_end = (strtab_sec.offset as usize)
            .checked_add(strtab_sec.size as usize)
            .ok_or(ErlError::Truncated)?;
        let strtab = buffer
            .get(strtab_sec.offset as usize..strtab_end)
            .ok_or(ErlError::Truncated)?;
        let sym_off = symtab.offset as usize;
        let sym_count = (symtab.size / SYM_SIZE as u32) as usize;
        if sym_off + sym_count * SYM_SIZE > buffer.len() {
            return Err(ErlError::Truncated);
        }
        let mut symbols: Vec<Symbol> = Vec::with_capacity(sym_count);
        for i in 0..sym_count {
            let off = sym_off + i * SYM_SIZE;
            symbols.push(Symbol {
                name_off: rd_u32(buffer, off)?,
                value: rd_u32(buffer, off + 4)?,
                info: buffer[off + 12],
                shndx: rd_u16(buffer, off + 14)?,
            });
        }

        // Lay out loadable sections contiguously, mirroring erl.c.
        let mut fullsize: u32 = 0;
        for sec in sections.iter_mut() {
            if sec.typ == SHT_PROGBITS || sec.typ == SHT_NOBITS {
                fullsize = align_up(fullsize, sec.addralign)?;
                sec.loaded_off = fullsize;
                sec.loaded = true;
                fullsize = fullsize
                    .checked_add(sec.size)
                    .ok_or(ErlError::BadSectionHeader)?;
                if sec.typ == SHT_PROGBITS {
                    let end = (sec.offset as usize)
                        .checked_add(sec.size as usize)
                        .ok_or(ErlError::Truncated)?;
                    if end > buffer.len() {
                        return Err(ErlError::Truncated);
                    }
                }
            }
        }
        let total = align_up(fullsize, 16)? as usize;

        let (base, owned) = match at {
            Some(addr) => (addr, false),
            None => {
                let layout = Layout::from_size_align(core::cmp::max(total, 16), 16)
                    .map_err(|_| ErlError::OutOfMemory)?;
                let ptr = unsafe { alloc::alloc::alloc_zeroed(layout) };
                if ptr.is_null() {
                    return Err(ErlError::OutOfMemory);
                }
                (ptr, true)
            }
        };

        // RAII guard: free the image on any error below.
        struct Guard {
            base: *mut u8,
            size: usize,
            owned: bool,
            armed: bool,
        }
        impl Drop for Guard {
            fn drop(&mut self) {
                if self.armed && self.owned && !self.base.is_null() {
                    if let Ok(layout) = Layout::from_size_align(core::cmp::max(self.size, 16), 16)
                    {
                        unsafe { alloc::alloc::dealloc(self.base, layout) };
                    }
                }
            }
        }
        let mut guard = Guard {
            base,
            size: total,
            owned,
            armed: true,
        };
        let base_addr = base as u32;

        for sec in sections.iter() {
            if sec.typ == SHT_PROGBITS && sec.size > 0 {
                let src = &buffer
                    [sec.offset as usize..(sec.offset as usize + sec.size as usize)];
                unsafe {
                    core::ptr::copy_nonoverlapping(
                        src.as_ptr(),
                        base.add(sec.loaded_off as usize),
                        sec.size as usize,
                    );
                }
            }
        }

        // Relocations.
        for sec in sections.iter() {
            let is_rela = match sec.typ {
                SHT_REL => false,
                SHT_RELA => true,
                _ => continue,
            };
            let expect_ent = if is_rela { 12u32 } else { 8u32 };
            if sec.entsize != expect_ent || sec.size % expect_ent != 0 {
                return Err(ErlError::BadRelocationSection);
            }
            let target = sections
                .get(sec.info as usize)
                .ok_or(ErlError::BadRelocationSection)?;
            if !target.loaded {
                return Err(ErlError::BadRelocationSection);
            }
            let target_off = target.loaded_off;
            let target_size = target.size;
            let count = (sec.size / expect_ent) as usize;
            for j in 0..count {
                let off = sec.offset as usize + j * expect_ent as usize;
                let r_offset = rd_u32(buffer, off)?;
                let r_info = rd_u32(buffer, off + 4)?;
                let addend = if is_rela { rd_u32(buffer, off + 8)? } else { 0 };
                let sym_idx = (r_info >> 8) as usize;
                let rtype = r_info & 0xff;
                let sym = symbols.get(sym_idx).ok_or(ErlError::BadSymbolTable)?;

                if r_offset.checked_add(4).map(|e| e > target_size).unwrap_or(true) {
                    return Err(ErlError::RelocationOutOfRange);
                }

                let s_addr: u32 = match sym.info & 0xf {
                    STT_SECTION => {
                        let ssec = sections
                            .get(sym.shndx as usize)
                            .ok_or(ErlError::BadSymbolTable)?;
                        if !ssec.loaded {
                            return Err(ErlError::BadSymbolTable);
                        }
                        base_addr.wrapping_add(ssec.loaded_off)
                    }
                    STT_NOTYPE => {
                        let name = strtab_str(strtab, sym.name_off)?;
                        self.lookup_external(name)
                            .ok_or_else(|| unresolved(name))?
                    }
                    STT_OBJECT | STT_FUNC => {
                        let name = strtab_str(strtab, sym.name_off)?;
                        match self.lookup_external(name) {
                            Some(addr) if !name.is_empty() => addr,
                            _ => {
                                if sym.shndx == SHN_ABS {
                                    sym.value
                                } else if sym.shndx != SHN_UNDEF {
                                    let ssec = sections
                                        .get(sym.shndx as usize)
                                        .ok_or(ErlError::BadSymbolTable)?;
                                    if !ssec.loaded {
                                        return Err(ErlError::BadSymbolTable);
                                    }
                                    base_addr
                                        .wrapping_add(ssec.loaded_off)
                                        .wrapping_add(sym.value)
                                } else {
                                    return Err(unresolved(name));
                                }
                            }
                        }
                    }
                    other => return Err(ErlError::UnsupportedSymbolType(other)),
                };

                let value = s_addr.wrapping_add(addend);
                let reloc_ptr = unsafe { base.add((target_off + r_offset) as usize) };
                apply_reloc(reloc_ptr, rtype, value)?;
            }
        }

        // Exports: defined GLOBAL/WEAK symbols of non-NOTYPE kind
        // (the `add_symbol` rule in erl.c).
        let mut exports: Vec<(String, u32)> = Vec::new();
        for sym in symbols.iter() {
            let bind = sym.info >> 4;
            let typ = sym.info & 0xf;
            if (bind == STB_GLOBAL || bind == STB_WEAK) && typ != STT_NOTYPE {
                if sym.shndx == SHN_UNDEF {
                    continue;
                }
                let name = strtab_str(strtab, sym.name_off)?;
                if name.is_empty() {
                    continue;
                }
                let addr = if sym.shndx == SHN_ABS {
                    sym.value
                } else {
                    let ssec = sections
                        .get(sym.shndx as usize)
                        .ok_or(ErlError::BadSymbolTable)?;
                    if !ssec.loaded {
                        continue;
                    }
                    base_addr
                        .wrapping_add(ssec.loaded_off)
                        .wrapping_add(sym.value)
                };
                exports.push((String::from(name), addr));
            }
        }

        // Optional erl_id module name: a char* symbol pointing at a
        // C string inside the loaded image.
        let module_name = exports
            .iter()
            .find(|(n, _)| n == "erl_id")
            .and_then(|(_, addr)| {
                let rel = addr.wrapping_sub(base_addr) as usize;
                if rel + 4 > total {
                    return None;
                }
                let str_ptr = unsafe {
                    core::ptr::read_unaligned(base.add(rel) as *const u32) as usize
                };
                let srel = str_ptr.wrapping_sub(base_addr as usize);
                if srel >= total {
                    return None;
                }
                let mut out = String::new();
                let mut i = srel;
                while i < total && out.len() < 128 {
                    let c = unsafe { *base.add(i) };
                    if c == 0 {
                        break;
                    }
                    out.push(c as char);
                    i += 1;
                }
                if out.is_empty() {
                    None
                } else {
                    Some(out)
                }
            });

        // Make the relocated image visible to instruction fetch.
        prussia_kernel::flush_cache(0);
        prussia_kernel::flush_cache(2);

        guard.armed = false;
        let module = ErModule {
            base,
            size: total,
            alloc_size: core::cmp::max(total, 16),
            owned,
            name: module_name,
            exports,
        };
        for (i, slot) in self.modules.iter_mut().enumerate() {
            if slot.is_none() {
                *slot = Some(module);
                return Ok(i);
            }
        }
        self.modules.push(Some(module));
        Ok(self.modules.len() - 1)
    }
}
