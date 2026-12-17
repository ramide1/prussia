//! `SDSQ` IOP module (ps2sdk `iop/sound/sdsq` port, `Sound_Data_SQ` 2.1):
//! the Sound Data SQ library, a reader for the SCE sequence files that
//! carry MIDI and song data. It exports the `sceSdSq*` parser API
//! (`sdsq` library, version 1.1) and registers it at module start.
//!
//! Transliteration of `sdsq.c` (AFL 2.0, ps2dev; based on the SCE SDK
//! 3.1.0 module). There is no SD SQ hardware in this environment:
//! evidence is build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `ModuleInfo_t` flags are not available from the Prussia
//! IOP runtime (the `mi->newflags` update after the return is
//! unreachable upstream anyway); the `memcpy` import is not needed (no
//! copies in the ported code paths besides struct assignment).

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, RegisterLibraryEntries, ReleaseLibraryEntries,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_REMOVABLE_END};

irx_id!("Sound_Data_SQ", 2, 1);

// ---- error codes (SCE library error space) ----------------------------

const E_PARAM: u32 = 0x8104_000E;
const E_DATA: u32 = 0x8104_002F;
const E_STATE: u32 = 0x8104_8001;
const E_NO_MIDI: u32 = 0x8104_9024;
const E_NO_SONG: u32 = 0x8104_9025;
const E_NO_MIDI_DATA: u32 = 0x8104_9026;
const E_NO_SONG_DATA: u32 = 0x8104_9027;
const E_NO_COMP: u32 = 0x8104_9028;
const E_NO_COMP_DATA: u32 = 0x8104_9029;
const E_NOTEON: u32 = 0x8104_902A;

// ---- sequence file structures ----------------------------------------

/// `sceSeqVersionChunk` (also `sceHardSynthVersionChunk`).
#[repr(C)]
struct SceSeqVersionChunk {
    creator: u32,
    type_: u32,
    chunk_size: u32,
    reserved: u16,
    version_major: u8,
    version_minor: u8,
}

/// `sceSeqHeaderChunk`.
#[repr(C)]
struct SceSeqHeaderChunk {
    creator: u32,
    type_: u32,
    chunk_size: u32,
    file_size: u32,
    song_chunk_addr: u32,
    midi_chunk_addr: u32,
    se_sequence_chunk_addr: u32,
    se_song_chunk_addr: u32,
}

/// `sceSeqMidiChunk`; `midiOffsetAddr[]` follows at offset 16.
#[repr(C)]
struct SceSeqMidiChunk {
    creator: u32,
    type_: u32,
    chunk_size: u32,
    max_midi_number: u32,
}

/// `sceSeqSongChunk`; `songOffsetAddr[]` follows at offset 16.
#[repr(C)]
struct SceSeqSongChunk {
    creator: u32,
    type_: u32,
    chunk_size: u32,
    max_song_number: u32,
}

/// `sceSeqMidiDataBlock`; `compBlock[]` follows at offset 6.
#[repr(C)]
struct SceSeqMidiDataBlock {
    sequence_data_offset: u32,
    division: u16,
}

/// `struct sdsq_info`.
struct SdsqInfo {
    m_vers: *const SceSeqVersionChunk,
    m_sequ: *const SceSeqHeaderChunk,
    m_midi: *const SceSeqMidiChunk,
    m_song: *const SceSeqSongChunk,
}

impl SdsqInfo {
    const fn empty() -> Self {
        Self {
            m_vers: core::ptr::null(),
            m_sequ: core::ptr::null(),
            m_midi: core::ptr::null(),
            m_song: core::ptr::null(),
        }
    }
}

/// `SceSdSqMidiData`.
#[repr(C)]
pub struct SceSdSqMidiData {
    read_status: u32,
    midi_number: u32,
    midi_data: *mut SceSeqMidiDataBlock,
    offset: u32,
    next_offset: u32,
    division: u32,
    comp_mode: u32,
    comp_table_size: u32,
    delta_time: u32,
    last_status: u8,
    reserve: [u8; 3],
    message_length: u32,
    message: [u8; 8],
    original_message_length: u32,
    original_message: [u8; 12],
}

/// `SceSdSqSongData`.
#[repr(C)]
pub struct SceSdSqSongData {
    read_status: u32,
    song_number: u32,
    top_addr: *mut u8,
    offset: u32,
    next_offset: u32,
    message: [u8; 3],
    reserve: u8,
}

/// `SceSdSqCompTableData` (also `SceSdSqPolyKeyData`).
#[repr(C)]
pub struct SceSdSqCompTableData {
    status: u8,
    data: u8,
}

/// `SceSdSqCompTableNoteOnEvent`.
#[repr(C)]
pub struct SceSdSqCompTableNoteOnEvent {
    status: u8,
    note: u8,
    velocity: u8,
    reserve: u8,
}

// ---- chunk helpers -----------------------------------------------------

unsafe fn do_get_vers_sequ_chunk(
    indata: *const SceSeqVersionChunk,
    dinfo: &mut SdsqInfo,
) -> u32 {
    dinfo.m_vers = core::ptr::null();
    dinfo.m_sequ = core::ptr::null();
    dinfo.m_midi = core::ptr::null();
    dinfo.m_song = core::ptr::null();
    dinfo.m_vers = indata;
    if (*indata).creator != 0x5343_4549 || (*indata).type_ != 0x5665_7273 {
        dinfo.m_vers = core::ptr::null();
        return E_PARAM;
    }
    if ((*indata).chunk_size & 0x8000_0000) != 0 {
        dinfo.m_vers = core::ptr::null();
        return E_DATA;
    }
    dinfo.m_sequ = (indata as *const u8).add((*indata).chunk_size as usize)
        as *const SceSeqHeaderChunk;
    if (*dinfo.m_sequ).creator != 0x5343_4549 || (*dinfo.m_sequ).type_ != 0x5365_7175 {
        dinfo.m_vers = core::ptr::null();
        dinfo.m_sequ = core::ptr::null();
        return E_DATA;
    }
    0
}

unsafe fn do_get_midi_chunk(indata: *const u8, dinfo: &mut SdsqInfo) -> u32 {
    if (*dinfo.m_sequ).midi_chunk_addr == 0xFFFF_FFFF {
        return E_NO_MIDI;
    }
    if ((*dinfo.m_sequ).midi_chunk_addr & 0x8000_0000) != 0 {
        return E_DATA;
    }
    dinfo.m_midi =
        indata.add((*dinfo.m_sequ).midi_chunk_addr as usize) as *const SceSeqMidiChunk;
    if (*dinfo.m_midi).creator != 0x5343_4549 || (*dinfo.m_midi).type_ != 0x4D69_6469 {
        dinfo.m_midi = core::ptr::null();
        return E_DATA;
    }
    0
}

unsafe fn do_get_song_chunk(indata: *const u8, dinfo: &mut SdsqInfo) -> u32 {
    if (*dinfo.m_sequ).song_chunk_addr == 0xFFFF_FFFF {
        return E_NO_SONG;
    }
    if ((*dinfo.m_sequ).song_chunk_addr & 0x8000_0000) != 0 {
        return E_DATA;
    }
    dinfo.m_song =
        indata.add((*dinfo.m_sequ).song_chunk_addr as usize) as *const SceSeqSongChunk;
    if (*dinfo.m_song).creator != 0x5343_4549 || (*dinfo.m_song).type_ != 0x536F_6E67 {
        dinfo.m_song = core::ptr::null();
        return E_DATA;
    }
    0
}

/// `midiOffsetAddr[idx]`.
unsafe fn midi_offset(d: *const SceSeqMidiChunk, idx: u32) -> u32 {
    *((d as *const u8).add(16 + 4 * idx as usize) as *const u32)
}

/// `songOffsetAddr[idx]`.
unsafe fn song_offset(d: *const SceSeqSongChunk, idx: u32) -> u32 {
    *((d as *const u8).add(16 + 4 * idx as usize) as *const u32)
}

/// `compBlock[0].compTableSize`.
unsafe fn comp_table_size(d: *const SceSeqMidiDataBlock) -> u16 {
    *((d as *const u8).add(8) as *const u16)
}

/// `((u8 *)&compBlock[1].compOption)[i]`.
unsafe fn comp_option_byte(d: *const SceSeqMidiDataBlock, i: usize) -> u8 {
    *((d as *const u8).add(10 + i))
}

unsafe fn do_get_midi_data_block(
    indata: *const u8,
    idx: u32,
    datablk: *mut *mut SceSeqMidiDataBlock,
) -> u32 {
    let mut dinfo = SdsqInfo::empty();
    let mut result = do_get_vers_sequ_chunk(indata as *const SceSeqVersionChunk, &mut dinfo);
    if result != 0 {
        return result;
    }
    result = do_get_midi_chunk(indata, &mut dinfo);
    if result != 0 {
        return result;
    }
    if (*dinfo.m_midi).max_midi_number < idx {
        return E_NO_MIDI_DATA;
    }
    let off = midi_offset(dinfo.m_midi, idx);
    if off == 0xFFFF_FFFF {
        return E_NO_MIDI_DATA;
    }
    *datablk = (dinfo.m_midi as *const u8).add(off as usize) as *mut SceSeqMidiDataBlock;
    0
}

// ---- exported API ------------------------------------------------------

/// `sceSdSqGetMaxMidiNumber`.
#[no_mangle]
pub extern "C" fn sceSdSqGetMaxMidiNumber(addr: *mut u8) -> i32 {
    unsafe {
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(addr as *const SceSeqVersionChunk, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        result = do_get_midi_chunk(addr, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        (*dinfo.m_midi).max_midi_number as i32
    }
}

/// `sceSdSqGetMaxSongNumber`.
#[no_mangle]
pub extern "C" fn sceSdSqGetMaxSongNumber(addr: *mut u8) -> i32 {
    unsafe {
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(addr as *const SceSeqVersionChunk, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        result = do_get_song_chunk(addr, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        (*dinfo.m_song).max_song_number as i32
    }
}

/// `sceSdSqInitMidiData`.
#[no_mangle]
pub extern "C" fn sceSdSqInitMidiData(
    addr: *mut u8,
    midi_number: u32,
    midi_data: *mut SceSdSqMidiData,
) -> i32 {
    unsafe {
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(addr as *const SceSeqVersionChunk, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        result = do_get_midi_chunk(addr, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        if (*dinfo.m_midi).max_midi_number < midi_number {
            return E_NO_MIDI_DATA as i32;
        }
        let off = midi_offset(dinfo.m_midi, midi_number);
        if off == 0xFFFF_FFFF {
            return E_NO_MIDI_DATA as i32;
        }
        let md = &mut *midi_data;
        md.read_status = 0;
        md.midi_number = midi_number;
        md.midi_data =
            (dinfo.m_midi as *const u8).add(off as usize) as *mut SceSeqMidiDataBlock;
        md.offset = 0;
        md.next_offset = (*md.midi_data).sequence_data_offset;
        md.division = (*md.midi_data).division as u32;
        md.comp_mode = if md.next_offset == 6 { 0 } else { 1 };
        md.comp_table_size = if md.next_offset == 6 {
            0
        } else {
            comp_table_size(md.midi_data) as u32
        };
        md.delta_time = 0;
        md.last_status = 0;
        md.reserve = [0; 3];
        md.message_length = 1;
        md.message = [0; 8];
        md.original_message_length = 1;
        md.original_message = [0; 12];
        0
    }
}

/// `sceSdSqReadMidiData`.
#[no_mangle]
pub extern "C" fn sceSdSqReadMidiData(midi_data: *mut SceSdSqMidiData) -> i32 {
    unsafe {
        let md = &mut *midi_data;
        let mut endflg: i32 = 3;
        let mut niceflag: i8 = 0;
        if md.read_status != 0 {
            return E_STATE as i32;
        }
        if md.original_message_length == 0 {
            md.read_status = 2;
            return E_DATA as i32;
        }
        let om = md.original_message.as_mut_ptr();
        let msg = md.message.as_mut_ptr();
        let cur_message = *om.add(md.original_message_length as usize - 1);
        let midi_data_1 = md.midi_data;
        let next_offset = md.next_offset;
        let last_status = md.last_status;
        md.original_message_length = 0;
        md.message_length = 0;
        let mut midi_data_offs = (midi_data_1 as *mut u8).add(next_offset as usize);
        md.offset = next_offset;
        let mut midi_data_curval1_1: u32 = 0;
        if (cur_message & 0x80) == 0 || last_status == 255 {
            let mut midi_data_curval1 = *midi_data_offs;
            *om.add(md.original_message_length as usize) = *midi_data_offs;
            md.original_message_length += 1;
            midi_data_offs = midi_data_offs.add(1);
            midi_data_curval1_1 = (midi_data_curval1 & 0x7F) as u32;
            while (midi_data_curval1 & 0x80) != 0 {
                midi_data_curval1 = *midi_data_offs;
                midi_data_offs = midi_data_offs.add(1);
                *om.add(md.original_message_length as usize) = midi_data_curval1;
                md.original_message_length += 1;
                midi_data_curval1_1 = (midi_data_curval1_1 << 7)
                    + (midi_data_curval1 & 0x7F) as u32;
            }
        }
        md.delta_time = midi_data_curval1_1;
        let mut midi_data_curval2 = *midi_data_offs;
        *om.add(md.original_message_length as usize) = *midi_data_offs;
        if (midi_data_curval2 & 0x80) != 0 {
            midi_data_offs = midi_data_offs.add(1);
            md.original_message_length += 1;
        } else {
            midi_data_curval2 = last_status;
        }
        *msg.add(0) = midi_data_curval2;
        md.last_status = midi_data_curval2;
        let mut midi_data_offs_plusone: *mut u8 = core::ptr::null_mut();
        match midi_data_curval2 & 0xF0 {
            0x90 | 0xB0 | 0xE0 => {
                endflg = 4;
            }
            0x80 | 0xC0 | 0xD0 => {}
            0xA0 => {
                if md.comp_mode == 0 {
                    endflg = 4;
                } else {
                    let idx = md.original_message_length as usize;
                    *om.add(idx) = *midi_data_offs;
                    *msg.add(1) = *om.add(idx);
                    *msg.add(2) = 8 * (*om.add(idx) & 0xF);
                    md.original_message_length = idx as u32 + 1;
                    let someoffsx = 2 * (((*msg.add(0)) & 0xF) as usize
                        | ((*msg.add(1)) & 0x70) as usize);
                    *msg.add(1) &= 0x7F;
                    midi_data_offs_plusone = midi_data_offs.add(1);
                    *msg.add(0) = comp_option_byte(midi_data_1, someoffsx);
                    *msg.add(1) = comp_option_byte(midi_data_1, someoffsx + 1);
                    md.message_length = 3;
                    endflg = 1;
                }
            }
            0xF0 => {
                if midi_data_curval2 != 255 {
                    md.read_status = 2;
                    return E_DATA as i32;
                }
                md.message_length = 1;
                *om.add(md.original_message_length as usize) = *midi_data_offs;
                *msg.add(1) = *om.add(md.original_message_length as usize);
                md.message_length += 1;
                md.original_message_length += 1;
                let someaddoffsone = midi_data_offs.add(1);
                let midi_data_curval7 = *someaddoffsone;
                *om.add(md.original_message_length as usize) = *someaddoffsone;
                *msg.add(2) = *om.add(md.original_message_length as usize);
                md.message_length += 1;
                midi_data_offs_plusone = someaddoffsone.add(1);
                md.original_message_length += 1;
                let mut msg2ew = midi_data_curval7 as i32;
                let mut i = 1;
                while msg2ew >= i {
                    *om.add(md.original_message_length as usize) = *midi_data_offs_plusone;
                    midi_data_offs_plusone = midi_data_offs_plusone.add(1);
                    *msg.add((i + 2) as usize) = *om.add(md.original_message_length as usize);
                    msg2ew = *msg.add(2) as i32;
                    md.message_length += 1;
                    md.original_message_length += 1;
                    i += 1;
                }
                niceflag = 1;
                if *msg.add(0) == 0xFF && *msg.add(1) == 0x2F && *msg.add(2) == 0x00 {
                    md.read_status = 1;
                }
                endflg = 1;
            }
            _ => {
                md.read_status = 2;
                return E_DATA as i32;
            }
        }
        let mut next_message_length: u32 = 0;
        if endflg >= 4 {
            *om.add(md.original_message_length as usize) = *midi_data_offs;
            *msg.add(1) = *midi_data_offs;
            md.original_message_length += 1;
            let currofssplusone = midi_data_offs.add(1);
            *om.add(md.original_message_length as usize) = *currofssplusone;
            midi_data_offs_plusone = currofssplusone.add(1);
            *msg.add(2) = *om.add(md.original_message_length as usize);
            next_message_length = 3;
            endflg = 2;
        }
        if endflg >= 3 {
            *om.add(md.original_message_length as usize) = *midi_data_offs;
            midi_data_offs_plusone = midi_data_offs.add(1);
            *msg.add(1) = *om.add(md.original_message_length as usize);
            next_message_length = 2;
        }
        if endflg >= 2 {
            md.message_length = next_message_length;
            md.original_message_length += 1;
        }
        if niceflag == 0 {
            let i = md.message_length as usize - 1;
            *msg.add(i) &= !0x80u8;
        }
        md.next_offset =
            (midi_data_offs_plusone as usize).wrapping_sub(midi_data_1 as usize) as u32;
        0
    }
}

/// `sceSdSqInitSongData`.
#[no_mangle]
pub extern "C" fn sceSdSqInitSongData(
    addr: *mut u8,
    song_number: u32,
    song_data: *mut SceSdSqSongData,
) -> i32 {
    unsafe {
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(addr as *const SceSeqVersionChunk, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        result = do_get_song_chunk(addr, &mut dinfo);
        if result != 0 {
            return result as i32;
        }
        if (*dinfo.m_song).max_song_number < song_number {
            return E_NO_SONG_DATA as i32;
        }
        let off = song_offset(dinfo.m_song, song_number);
        if off == 0xFFFF_FFFF {
            return E_NO_SONG_DATA as i32;
        }
        let sd = &mut *song_data;
        sd.read_status = 0;
        sd.song_number = song_number;
        sd.top_addr = (dinfo.m_song as *mut u8).add(off as usize);
        sd.offset = 0;
        sd.next_offset = 0;
        sd.message = [0; 3];
        sd.reserve = 0;
        0
    }
}

/// `sceSdSqReadSongData`.
#[no_mangle]
pub extern "C" fn sceSdSqReadSongData(song_data: *mut SceSdSqSongData) -> i32 {
    unsafe {
        let sd = &mut *song_data;
        if sd.read_status != 0 {
            return E_STATE as i32;
        }
        let cur_offset = sd.top_addr.add(sd.next_offset as usize);
        if (*cur_offset & 0xF0) != 160 || (*cur_offset.add(1) & 0x80) != 0 {
            sd.read_status = 2;
            return E_DATA as i32;
        }
        sd.offset = sd.next_offset;
        sd.message[0] = *cur_offset;
        sd.message[1] = *cur_offset.add(1);
        sd.message[2] = *cur_offset.add(2);
        if sd.message[0] == 0xA0 && sd.message[1] == 0x7F && sd.message[2] == 0x7F {
            sd.read_status = 1;
        } else {
            sd.next_offset += 3;
        }
        0
    }
}

/// `sceSdSqGetMaxCompTableIndex`.
#[no_mangle]
pub extern "C" fn sceSdSqGetMaxCompTableIndex(addr: *mut u8, midi_number: u32) -> i32 {
    unsafe {
        let mut dblk: *mut SceSeqMidiDataBlock = core::ptr::null_mut();
        let result = do_get_midi_data_block(addr, midi_number, &mut dblk);
        if result != 0 {
            return result as i32;
        }
        if (*dblk).sequence_data_offset == 6 {
            return E_NO_COMP as i32;
        }
        (comp_table_size(dblk) >> 1) as i32
    }
}

/// `sceSdSqGetCompTableOffset`.
#[no_mangle]
pub extern "C" fn sceSdSqGetCompTableOffset(
    addr: *mut u8,
    midi_number: u32,
    offset: *mut u32,
) -> i32 {
    unsafe {
        let mut dblk: *mut SceSeqMidiDataBlock = core::ptr::null_mut();
        let result = do_get_midi_data_block(addr, midi_number, &mut dblk);
        if result != 0 {
            return result as i32;
        }
        if (*dblk).sequence_data_offset == 6 {
            return E_NO_COMP as i32;
        }
        *offset = (dblk as usize).wrapping_sub(addr as usize) as u32 - 10;
        0
    }
}

/// `sceSdSqGetCompTableDataByIndex`.
#[no_mangle]
pub extern "C" fn sceSdSqGetCompTableDataByIndex(
    addr: *mut u8,
    midi_number: u32,
    comp_table_index: u32,
    data: *mut SceSdSqCompTableData,
) -> i32 {
    unsafe {
        let mut dblk: *mut SceSeqMidiDataBlock = core::ptr::null_mut();
        let result = do_get_midi_data_block(addr, midi_number, &mut dblk);
        if result != 0 {
            return result as i32;
        }
        if (*dblk).sequence_data_offset == 6 {
            return E_NO_COMP as i32;
        }
        if ((comp_table_size(dblk) >> 1) as u32) < comp_table_index {
            return E_NO_COMP_DATA as i32;
        }
        let i = (comp_table_index << 1) as usize;
        (*data).status = comp_option_byte(dblk, i);
        (*data).data = comp_option_byte(dblk, i + 1);
        0
    }
}

/// `sceSdSqGetNoteOnEventByPolyKeyPress`.
#[no_mangle]
pub extern "C" fn sceSdSqGetNoteOnEventByPolyKeyPress(
    addr: *mut u8,
    midi_number: u32,
    p_data: *const SceSdSqCompTableData,
    k_data: *mut SceSdSqCompTableNoteOnEvent,
) -> i32 {
    unsafe {
        if ((*p_data).status & 0xF0) != 160 {
            return E_NOTEON as i32;
        }
        let comp_table_index =
            ((*p_data).status & 0xF) as u32 + ((*p_data).data & 0xF0) as u32;
        if comp_table_index >= 0x80 {
            return E_NOTEON as i32;
        }
        let mut data = SceSdSqCompTableData { status: 0, data: 0 };
        let result = sceSdSqGetCompTableDataByIndex(
            addr,
            midi_number,
            comp_table_index,
            &mut data,
        );
        if result != 0 {
            return result;
        }
        (*k_data).status = data.status;
        (*k_data).note = data.data;
        (*k_data).velocity = 8 * ((*p_data).data & 0xF);
        0
    }
}

/// `sceSdSqCopyMidiData`.
#[no_mangle]
pub extern "C" fn sceSdSqCopyMidiData(
    to: *mut SceSdSqMidiData,
    from: *const SceSdSqMidiData,
) -> i32 {
    unsafe {
        core::ptr::copy_nonoverlapping(from, to, 1);
    }
    0
}

/// `sceSdSqCopySongData`.
#[no_mangle]
pub extern "C" fn sceSdSqCopySongData(
    to: *mut SceSdSqSongData,
    from: *const SceSdSqSongData,
) -> i32 {
    unsafe {
        core::ptr::copy_nonoverlapping(from, to, 1);
    }
    0
}

/// Empty export slot (`_retonly` in exports.tab).
#[no_mangle]
pub extern "C" fn _retonly() {}

// ---- export table ------------------------------------------------------

extern "C" {
    static _exp_sdsq: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(unsafe { core::ptr::addr_of!(_exp_sdsq) })
}

/// `int _start(int ac, char *av[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub extern "C" fn iop_main(ac: i32, _av: *mut *mut u8) -> i32 {
    let mut state = 0i32;
    if ac < 0 {
        unsafe {
            CpuSuspendIntr(&mut state);
        }
        let regres = unsafe { ReleaseLibraryEntries(exp_ptr()) };
        unsafe {
            CpuResumeIntr(state);
        }
        return if regres == 0 {
            MODULE_NO_RESIDENT_END
        } else {
            MODULE_REMOVABLE_END
        };
    }
    unsafe {
        CpuSuspendIntr(&mut state);
    }
    let regres = unsafe { RegisterLibraryEntries(exp_ptr()) };
    unsafe {
        CpuResumeIntr(state);
    }
    if regres != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    MODULE_REMOVABLE_END
}

core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_sdsq\n",
    "_exp_sdsq:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"sdsq\\0\\0\\0\\0\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word sceSdSqGetMaxMidiNumber\n",
    ".word sceSdSqGetMaxSongNumber\n",
    ".word sceSdSqInitMidiData\n",
    ".word sceSdSqReadMidiData\n",
    ".word sceSdSqInitSongData\n",
    ".word sceSdSqReadSongData\n",
    ".word sceSdSqGetMaxCompTableIndex\n",
    ".word sceSdSqGetCompTableOffset\n",
    ".word sceSdSqGetCompTableDataByIndex\n",
    ".word sceSdSqGetNoteOnEventByPolyKeyPress\n",
    ".word sceSdSqCopyMidiData\n",
    ".word sceSdSqCopySongData\n",
);
