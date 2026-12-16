//! `Sound_Data_SQ` IOP module (ps2sdk `iop/sound/sdsq` port, v2.1):
//! SQ sequencer data parser over the `sdsq` library. Decodes the
//! SCEI "Vers"/"Sequ"/"Midi"/"Song" chunk layout and exposes MIDI and
//! song stream readers plus the compressed-table accessors.
//! Exports (`sdsq` v1.1): `_start` (0), `sceSdSqGetMaxMidiNumber` (4),
//! `sceSdSqGetMaxSongNumber` (5), `sceSdSqInitMidiData` (6),
//! `sceSdSqReadMidiData` (7), `sceSdSqInitSongData` (8),
//! `sceSdSqReadSongData` (9), `sceSdSqGetMaxCompTableIndex` (10),
//! `sceSdSqGetCompTableOffset` (11), `sceSdSqGetCompTableDataByIndex`
//! (12), `sceSdSqGetNoteOnEventByPolyKeyPress` (13),
//! `sceSdSqCopyMidiData` (14), `sceSdSqCopySongData` (15).
//!
//! Transliteration of `sdsq.c` (AFL 2.0, ps2dev; based on the SCE SDK
//! 3.1.0 module). The file-format structs are read through unaligned
//! byte accesses exactly like the C builds them; all magic values,
//! error codes and the original parser's state machine (including its
//! odd variable reuse) are preserved.
//!
//! Deviations: the loadcore `ModuleInfo_t` `newflags` tweak in
//! `_start` is not carried (the Prussia IOP runtime entry receives
//! only `argc`/`argv`); `argc < 0` still takes the unload path.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    CpuResumeIntr, CpuSuspendIntr, RegisterLibraryEntries, ReleaseLibraryEntries,
};
use prussia_iop_rt::imports::IrxExportTable;
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("Sound_Data_SQ", 2, 1);

// ---- fixed-layout public types (sdsq.h) ---------------------------------

/// `sceSeqMidiCompBlock` (header only; `compTable[]` follows).
#[repr(C)]
pub struct SceSeqMidiCompBlock {
    /// Compression option.
    pub comp_option: u16,
    /// Size of the compression table in bytes.
    pub comp_table_size: u16,
}

/// `sceSeqMidiDataBlock` (header only; `compBlock[]` follows).
#[repr(C)]
pub struct SceSeqMidiDataBlock {
    /// Offset of the sequence data.
    pub sequence_data_offset: u32,
    /// MIDI division.
    pub division: u16,
}

/// `SceSdSqMidiData`.
#[repr(C)]
pub struct SceSdSqMidiData {
    /// Read status (0 = ok, 1 = end, 2 = error).
    pub read_status: u32,
    /// MIDI number.
    pub midi_number: u32,
    /// MIDI data block.
    pub midi_data: *mut u8,
    /// Current offset.
    pub offset: u32,
    /// Next offset.
    pub next_offset: u32,
    /// Division.
    pub division: u32,
    /// Compression mode.
    pub comp_mode: u32,
    /// Compression table size.
    pub comp_table_size: u32,
    /// Delta time.
    pub delta_time: u32,
    /// Last status byte.
    pub last_status: u8,
    /// Reserved.
    pub reserve: [u8; 3],
    /// Decoded message length.
    pub message_length: u32,
    /// Decoded message.
    pub message: [u8; 8],
    /// Raw message length.
    pub original_message_length: u32,
    /// Raw message.
    pub original_message: [u8; 12],
}

/// `SceSdSqSongData`.
#[repr(C)]
pub struct SceSdSqSongData {
    /// Read status.
    pub read_status: u32,
    /// Song number.
    pub song_number: u32,
    /// Base address of the song data.
    pub top_addr: *mut u8,
    /// Current offset.
    pub offset: u32,
    /// Next offset.
    pub next_offset: u32,
    /// Message.
    pub message: [u8; 3],
    /// Reserved.
    pub reserve: u8,
}

/// `SceSdSqCompTableData` / `SceSdSqPolyKeyData`.
#[repr(C)]
pub struct SceSdSqCompTableData {
    /// Status byte.
    pub status: u8,
    /// Data byte.
    pub data: u8,
}

/// Alias of [`SceSdSqCompTableData`] (`SceSdSqPolyKeyData`).
pub type SceSdSqPolyKeyData = SceSdSqCompTableData;

/// `SceSdSqCompTableNoteOnEvent`.
#[repr(C)]
pub struct SceSdSqCompTableNoteOnEvent {
    /// Status byte.
    pub status: u8,
    /// Note.
    pub note: u8,
    /// Velocity.
    pub velocity: u8,
    /// Reserved.
    pub reserve: u8,
}

// ---- unaligned chunk accessors ------------------------------------------

#[inline(always)]
unsafe fn u32_at(p: *const u8, off: usize) -> u32 {
    core::ptr::read_unaligned(p.add(off) as *const u32)
}

#[inline(always)]
unsafe fn u16_at(p: *const u8, off: usize) -> u16 {
    core::ptr::read_unaligned(p.add(off) as *const u16)
}

/// `struct sdsq_info`: parsed chunk pointers.
#[derive(Clone, Copy)]
struct SdsqInfo {
    m_vers: *mut u8,
    m_sequ: *mut u8,
    m_midi: *mut u8,
    m_song: *mut u8,
}

impl SdsqInfo {
    const fn empty() -> Self {
        SdsqInfo {
            m_vers: core::ptr::null_mut(),
            m_sequ: core::ptr::null_mut(),
            m_midi: core::ptr::null_mut(),
            m_song: core::ptr::null_mut(),
        }
    }
}

/// Magic "SCEI".
const CREATOR: u32 = 0x5343_4549;
/// Magic "Vers".
const TYPE_VERS: u32 = 0x5665_7273;
/// Magic "Sequ".
const TYPE_SEQU: u32 = 0x5365_7175;
/// Magic "Midi".
const TYPE_MIDI: u32 = 0x4D69_6469;
/// Magic "Song".
const TYPE_SONG: u32 = 0x536F_6E67;

/// `do_get_vers_sequ_chunk`.
unsafe fn do_get_vers_sequ_chunk(indata: *mut u8, dinfo: &mut SdsqInfo) -> u32 {
    *dinfo = SdsqInfo::empty();
    dinfo.m_vers = indata;
    if u32_at(indata, 0) != CREATOR || u32_at(indata, 4) != TYPE_VERS {
        dinfo.m_vers = core::ptr::null_mut();
        return 0x8104_000E;
    }
    if u32_at(indata, 8) & 0x8000_0000 != 0 {
        dinfo.m_vers = core::ptr::null_mut();
        return 0x8104_002F;
    }
    dinfo.m_sequ = indata.add(u32_at(indata, 8) as usize);
    if u32_at(dinfo.m_sequ, 0) != CREATOR || u32_at(dinfo.m_sequ, 4) != TYPE_SEQU {
        dinfo.m_vers = core::ptr::null_mut();
        dinfo.m_sequ = core::ptr::null_mut();
        return 0x8104_002F;
    }
    0
}

/// `do_get_midi_chunk`.
unsafe fn do_get_midi_chunk(indata: *mut u8, dinfo: &mut SdsqInfo) -> u32 {
    let addr = u32_at(dinfo.m_sequ, 20); // sceSeqHeaderChunk::midiChunkAddr
    if addr == 0xFFFF_FFFF {
        return 0x8104_9024;
    }
    if addr & 0x8000_0000 != 0 {
        return 0x8104_002F;
    }
    dinfo.m_midi = indata.add(addr as usize);
    if u32_at(dinfo.m_midi, 0) != CREATOR || u32_at(dinfo.m_midi, 4) != TYPE_MIDI {
        dinfo.m_midi = core::ptr::null_mut();
        return 0x8104_002F;
    }
    0
}

/// `do_get_song_chunk`.
unsafe fn do_get_song_chunk(indata: *mut u8, dinfo: &mut SdsqInfo) -> u32 {
    let addr = u32_at(dinfo.m_sequ, 16); // sceSeqHeaderChunk::songChunkAddr
    if addr == 0xFFFF_FFFF {
        return 0x8104_9025;
    }
    if addr & 0x8000_0000 != 0 {
        return 0x8104_002F;
    }
    dinfo.m_song = indata.add(addr as usize);
    if u32_at(dinfo.m_song, 0) != CREATOR || u32_at(dinfo.m_song, 4) != TYPE_SONG {
        dinfo.m_song = core::ptr::null_mut();
        return 0x8104_002F;
    }
    0
}

/// `do_get_midi_data_block`.
unsafe fn do_get_midi_data_block(
    indata: *mut u8,
    idx: u32,
    datablk: &mut *mut u8,
) -> u32 {
    let mut dinfo = SdsqInfo::empty();
    let mut result = do_get_vers_sequ_chunk(indata, &mut dinfo);
    if result != 0 {
        return result;
    }
    result = do_get_midi_chunk(indata, &mut dinfo);
    if result != 0 {
        return result;
    }
    if u32_at(dinfo.m_midi, 12) < idx {
        return 0x8104_9026;
    }
    let off = u32_at(dinfo.m_midi, 16 + idx as usize * 4);
    if off == 0xFFFF_FFFF {
        return 0x8104_9026;
    }
    *datablk = dinfo.m_midi.add(off as usize);
    0
}

// ---- public library surface --------------------------------------------

/// `int sceSdSqGetMaxMidiNumber(void *addr)`.
#[no_mangle]
pub extern "C" fn sceSdSqGetMaxMidiNumber(addr: *mut c_void) -> i32 {
    unsafe {
        let indata = addr as *mut u8;
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        result = do_get_midi_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        u32_at(dinfo.m_midi, 12) as i32
    }
}

/// `int sceSdSqGetMaxSongNumber(void *addr)`.
#[no_mangle]
pub extern "C" fn sceSdSqGetMaxSongNumber(addr: *mut c_void) -> i32 {
    unsafe {
        let indata = addr as *mut u8;
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        result = do_get_song_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        u32_at(dinfo.m_song, 12) as i32
    }
}

/// `int sceSdSqInitMidiData(void *addr, u32 midiNumber, SceSdSqMidiData *midiData)`.
#[no_mangle]
pub extern "C" fn sceSdSqInitMidiData(
    addr: *mut c_void,
    midi_number: u32,
    midi_data: *mut SceSdSqMidiData,
) -> i32 {
    unsafe {
        let indata = addr as *mut u8;
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        result = do_get_midi_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        if u32_at(dinfo.m_midi, 12) < midi_number {
            return 0x8104_9026u32 as i32;
        }
        let off = u32_at(dinfo.m_midi, 16 + midi_number as usize * 4);
        if off == 0xFFFF_FFFF {
            return 0x8104_9026u32 as i32;
        }
        let md = &mut *midi_data;
        md.read_status = 0;
        md.midi_number = midi_number;
        md.midi_data = dinfo.m_midi.add(off as usize);
        md.offset = 0;
        md.next_offset = u32_at(md.midi_data, 0);
        md.division = u16_at(md.midi_data, 4) as u32;
        md.comp_mode = if md.next_offset == 6 { 0 } else { 1 };
        md.comp_table_size = if md.next_offset == 6 {
            0
        } else {
            u16_at(md.midi_data, 8) as u32 // compBlock[0].compTableSize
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

/// `int sceSdSqReadMidiData(SceSdSqMidiData *midiData)`.
#[no_mangle]
pub extern "C" fn sceSdSqReadMidiData(midi_data: *mut SceSdSqMidiData) -> i32 {
    unsafe {
        let md = &mut *midi_data;
        let mut endflg: i32 = 3;
        let mut niceflag: u8 = 0;
        if md.read_status != 0 {
            return 0x8104_8001u32 as i32;
        }
        if md.original_message_length == 0 {
            md.read_status = 2;
            return 0x8104_002Fu32 as i32;
        }
        let om = md.original_message.as_mut_ptr();
        let msg = md.message.as_mut_ptr();
        let mut cur_message = *om.add(md.original_message_length as usize - 1);
        let midi_data_1 = md.midi_data;
        let mut next_offset = md.next_offset;
        let mut last_status = md.last_status;
        md.original_message_length = 0;
        md.message_length = 0;
        let mut midi_data_offs = midi_data_1.add(next_offset as usize);
        md.offset = next_offset;
        let mut midi_data_curval1_1: u32 = 0;
        if cur_message & 0x80 == 0 || last_status == 255 {
            let mut midi_data_curval1 = *midi_data_offs;
            *om.add(md.original_message_length as usize) = *midi_data_offs;
            md.original_message_length += 1;
            midi_data_offs = midi_data_offs.add(1);
            midi_data_curval1_1 = (midi_data_curval1 & 0x7F) as u32;
            while midi_data_curval1 & 0x80 != 0 {
                midi_data_curval1 = *midi_data_offs;
                midi_data_offs = midi_data_offs.add(1);
                *om.add(md.original_message_length as usize) = midi_data_curval1;
                md.original_message_length += 1;
                midi_data_curval1_1 = (midi_data_curval1_1 << 7) + (midi_data_curval1 & 0x7F) as u32;
            }
        }
        md.delta_time = midi_data_curval1_1;
        let mut midi_data_curval2 = *midi_data_offs;
        *om.add(md.original_message_length as usize) = *midi_data_offs;
        if midi_data_curval2 & 0x80 != 0 {
            midi_data_offs = midi_data_offs.add(1);
            md.original_message_length += 1;
        } else {
            midi_data_curval2 = last_status;
        }
        *msg = midi_data_curval2;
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
                    *om.add(md.original_message_length as usize) = *midi_data_offs;
                    *msg.add(1) = *om.add(md.original_message_length as usize);
                    *msg.add(2) = 8 * (*om.add(md.original_message_length as usize) & 0xF);
                    md.original_message_length += 1;
                    let someoffsx = 2 * ((*msg as u32 & 0xF) | (*msg.add(1) as u32 & 0x70));
                    *msg.add(1) &= 0x7F;
                    midi_data_offs_plusone = midi_data_offs.add(1);
                    let comp_base = md.midi_data.add(10); // compBlock[1].compOption
                    *msg = *comp_base.add(someoffsx as usize);
                    *msg.add(1) = *comp_base.add(someoffsx as usize + 1);
                    md.message_length = 3;
                    endflg = 1;
                }
            }
            0xF0 => {
                if midi_data_curval2 != 255 {
                    md.read_status = 2;
                    return 0x8104_002Fu32 as i32;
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
                let mut i: i32 = 1;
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
                if *msg == 0xFF && *msg.add(1) == 0x2F && *msg.add(2) == 0x00 {
                    md.read_status = 1;
                }
                endflg = 1;
            }
            _ => {
                md.read_status = 2;
                return 0x8104_002Fu32 as i32;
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
            let idx = md.message_length as usize - 1;
            *msg.add(idx) &= !0x80;
        }
        md.next_offset = midi_data_offs_plusone.offset_from(md.midi_data) as u32;
        let _ = &mut next_offset; // upstream reuses the local; value kept in md
        let _ = &mut last_status;
        0
    }
}

/// `int sceSdSqInitSongData(void *addr, u32 songNumber, SceSdSqSongData *songData)`.
#[no_mangle]
pub extern "C" fn sceSdSqInitSongData(
    addr: *mut c_void,
    song_number: u32,
    song_data: *mut SceSdSqSongData,
) -> i32 {
    unsafe {
        let indata = addr as *mut u8;
        let mut dinfo = SdsqInfo::empty();
        let mut result = do_get_vers_sequ_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        result = do_get_song_chunk(indata, &mut dinfo) as i32;
        if result != 0 {
            return result;
        }
        if u32_at(dinfo.m_song, 12) < song_number {
            return 0x8104_9027u32 as i32;
        }
        let off = u32_at(dinfo.m_song, 16 + song_number as usize * 4);
        if off == 0xFFFF_FFFF {
            return 0x8104_9027u32 as i32;
        }
        let sd = &mut *song_data;
        sd.read_status = 0;
        sd.song_number = song_number;
        sd.top_addr = dinfo.m_song.add(off as usize);
        sd.offset = 0;
        sd.next_offset = 0;
        sd.message = [0; 3];
        sd.reserve = 0;
        0
    }
}

/// `int sceSdSqReadSongData(SceSdSqSongData *songData)`.
#[no_mangle]
pub extern "C" fn sceSdSqReadSongData(song_data: *mut SceSdSqSongData) -> i32 {
    unsafe {
        let sd = &mut *song_data;
        if sd.read_status != 0 {
            return 0x8104_8001u32 as i32;
        }
        let cur_offset = sd.top_addr.add(sd.next_offset as usize);
        if (*cur_offset & 0xF0) != 160 || (*cur_offset.add(1) & 0x80) != 0 {
            sd.read_status = 2;
            return 0x8104_002Fu32 as i32;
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

/// `int sceSdSqGetMaxCompTableIndex(void *addr, u32 midiNumber)`.
#[no_mangle]
pub extern "C" fn sceSdSqGetMaxCompTableIndex(addr: *mut c_void, midi_number: u32) -> i32 {
    unsafe {
        let mut dblk: *mut u8 = core::ptr::null_mut();
        let result = do_get_midi_data_block(addr as *mut u8, midi_number, &mut dblk) as i32;
        if result != 0 {
            return result;
        }
        if u32_at(dblk, 0) == 6 {
            return 0x8104_9028u32 as i32;
        }
        (u16_at(dblk, 8) >> 1) as i32 // compBlock[0].compTableSize
    }
}

/// `int sceSdSqGetCompTableOffset(void *addr, u32 midiNumber, u32 *offset)`.
#[no_mangle]
pub extern "C" fn sceSdSqGetCompTableOffset(
    addr: *mut c_void,
    midi_number: u32,
    offset: *mut u32,
) -> i32 {
    unsafe {
        let mut dblk: *mut u8 = core::ptr::null_mut();
        let result = do_get_midi_data_block(addr as *mut u8, midi_number, &mut dblk) as i32;
        if result != 0 {
            return result;
        }
        if u32_at(dblk, 0) == 6 {
            return 0x8104_9028u32 as i32;
        }
        *offset = (dblk.offset_from(addr as *mut u8) as u32).wrapping_sub(10);
        0
    }
}

/// `int sceSdSqGetCompTableDataByIndex(void *addr, u32 midiNumber, u32 compTableIndex, SceSdSqCompTableData *data)`.
#[no_mangle]
pub extern "C" fn sceSdSqGetCompTableDataByIndex(
    addr: *mut c_void,
    midi_number: u32,
    comp_table_index: u32,
    data: *mut SceSdSqCompTableData,
) -> i32 {
    unsafe {
        let mut dblk: *mut u8 = core::ptr::null_mut();
        let result = do_get_midi_data_block(addr as *mut u8, midi_number, &mut dblk) as i32;
        if result != 0 {
            return result;
        }
        if u32_at(dblk, 0) == 6 {
            return 0x8104_9028u32 as i32;
        }
        if ((u16_at(dblk, 8) >> 1) as u32) < comp_table_index {
            return 0x8104_9029u32 as i32;
        }
        let base = dblk.add(10); // &compBlock[1].compOption
        (*data).status = *base.add((comp_table_index << 1) as usize);
        (*data).data = *base.add((comp_table_index << 1) as usize + 1);
        0
    }
}

/// `int sceSdSqGetNoteOnEventByPolyKeyPress(void *addr, u32 midiNumber, const SceSdSqPolyKeyData *pData, SceSdSqCompTableNoteOnEvent *kData)`.
#[no_mangle]
pub extern "C" fn sceSdSqGetNoteOnEventByPolyKeyPress(
    addr: *mut c_void,
    midi_number: u32,
    p_data: *const SceSdSqPolyKeyData,
    k_data: *mut SceSdSqCompTableNoteOnEvent,
) -> i32 {
    unsafe {
        if ((*p_data).status & 0xF0) != 160 {
            return 0x8104_902Au32 as i32;
        }
        let comp_table_index = ((*p_data).status & 0xF) as u32 + ((*p_data).data & 0xF0) as u32;
        if comp_table_index >= 0x80 {
            return 0x8104_902Au32 as i32;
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

/// `int sceSdSqCopyMidiData(SceSdSqMidiData *to, const SceSdSqMidiData *from)`.
#[no_mangle]
pub extern "C" fn sceSdSqCopyMidiData(to: *mut SceSdSqMidiData, from: *const SceSdSqMidiData) -> i32 {
    unsafe {
        core::ptr::copy_nonoverlapping(from, to, 1);
    }
    0
}

/// `int sceSdSqCopySongData(SceSdSqSongData *to, const SceSdSqSongData *from)`.
#[no_mangle]
pub extern "C" fn sceSdSqCopySongData(to: *mut SceSdSqSongData, from: *const SceSdSqSongData) -> i32 {
    unsafe {
        core::ptr::copy_nonoverlapping(from, to, 1);
    }
    0
}

// ---- module entry (sdsq.c `_start`) -------------------------------------

extern "C" {
    /// `sdsq` v1.1 export table (defined in asm below).
    static _exp_sdsq: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_sdsq))
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `int _start(int ac, char *av[], void *startaddr, ModuleInfo_t *mi)`.
#[no_mangle]
pub extern "C" fn iop_main(ac: i32, _av: *mut u8) -> i32 {
    let mut state: i32 = 0;
    unsafe {
        if ac < 0 {
            CpuSuspendIntr(&mut state);
            let regres = ReleaseLibraryEntries(exp_ptr());
            CpuResumeIntr(state);
            return if regres == 0 {
                MODULE_NO_RESIDENT_END
            } else {
                prussia_iop_rt::MODULE_REMOVABLE_END
            };
        }
        CpuSuspendIntr(&mut state);
        let regres = RegisterLibraryEntries(exp_ptr());
        CpuResumeIntr(state);
        if regres != 0 {
            return MODULE_NO_RESIDENT_END;
        }
    }
    MODULE_RESIDENT_END
}

// sdsq v1.1 export table (upstream src/exports.tab).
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
    ".word 0\n",
);