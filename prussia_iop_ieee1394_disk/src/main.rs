//! `IEEE1394_disk` IOP module (ps2sdk `iop/iLink/IEEE1394_disk` port):
//! SBP-2 mass storage over IEEE 1394 / i.Link, exposing the FAT
//! filesystem of the attached disk as the iomanX device `sd:` through
//! the shared `prussia_iop_vfat` stack.
//!
//! Transliteration of `main.c`, `sbp2_driver.c` and `scsi.c` (AFL 2.0,
//! ps2dev). There is no i.Link hardware in this environment: evidence
//! is build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `M_PRINTF`/`M_DEBUG`/`XPRINTF` diagnostics are omitted;
//! `memset`/`memcpy` are `core::ptr` intrinsics; `malloc`/`free` keep
//! the upstream interrupt-suspended `AllocSysMemory`/`FreeSysMemory`
//! wrappers; the vfat stack is the shared `prussia_iop_vfat` rlib
//! (its `fs_driver` is the IEEE1394_disk flavour, so `devctl`/`ioctl2`
//! stay `EIO` stubs upstream fills them with); `scache_kill` is only
//! called for a non-null cache where upstream would crash on a
//! half-configured device; the thread/event parameter blocks are built
//! at start time instead of being mutable globals.

#![no_std]
#![no_main]

extern crate panic_halt;

use core::ffi::c_void;

use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::imports::{
    AllocSysMemory, CreateEventFlag, CreateThread, CpuResumeIntr, CpuSuspendIntr, DelayThread,
    DeleteEventFlag, DeleteThread, FreeSysMemory, SetEventFlag, StartThread, TerminateThread,
    WaitEventFlag,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    iLinkEnableSBus, iLinkFindUnit, iLinkGetLocalNodeID,
    iLinkGetNodeCount, iLinkGetNodeMaxSpeed, iLinkGetNodeTrSpeed, iLinkReadCROM,
    iLinkSetTrCallbackHandler, iLinkTrAlloc, iLinkTrFree, iLinkTrRead, iLinkTrWrite,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};
use prussia_iop_vfat::common::BLOCK_SIZE_IEEE1394_DISK;
use prussia_iop_vfat::fat_driver::init_fat;
use prussia_iop_vfat::fs_driver::init_fs;
use prussia_iop_vfat::part_driver::{part_connect, part_disconnect};
use prussia_iop_vfat::scache::{scache_init, scache_kill, CacheSet};

irx_id!("IEEE1394_disk", 1, 7);

// ---- constants -------------------------------------------------------

/// `XFER_BLOCK_SIZE`: max transfer (65536 - 512, the Oxford 934 limit).
const XFER_BLOCK_SIZE: u32 = 65024;
/// `READ_TRANSACTION`.
const READ_TRANSACTION: u32 = 0;
/// `WRITE_TRANSACTION`.
const WRITE_TRANSACTION: u32 = 1;

/// `MAX_DEVICES`.
const MAX_DEVICES: usize = 5;
/// `MAX_ORBS`.
const MAX_ORBS: usize = 256;

// Event flag bits (only the bus-reset bit is signalled: the write/read
// request and timeout paths are disabled upstream with `#if 0`).
const BUS_RESET_COMPLETE: u32 = 4;

// kernel constants.
const WEF_AND: i32 = 0;
const WEF_CLEAR: i32 = 0x10;
const EA_MULTI: u32 = 2;
const TH_C: u32 = 0x0200_0000;
const ALLOC_FIRST: i32 = 0;

// SBP-2 management ORB opcodes.
const SBP2_LOGIN_REQUEST: i32 = 0x0;

// Configuration ROM keys.
const IEEE1394_CROM_LOGICAL_UNIT_NUM: u32 = 0x14;
const IEEE1394_CROM_UNIT_CHARA: u32 = 0x3A;
const IEEE1394_CROM_CSR_OFFSET: u32 = 0x54;
const IEEE1394_CROM_UNIT_DIRECTORY: u32 = 0xD1;

// iLink transaction callback reasons.
const ILINK_CB_BUS_RESET: i32 = 0x08;

const fn management_orb_lun(v: u16) -> u32 {
    v as u32
}
const fn management_orb_function(v: i32) -> u32 {
    (v as u32) << 16
}
const fn management_orb_reconnect(v: u32) -> u32 {
    v << 20
}
const fn management_orb_exclusive(v: u32) -> u32 {
    if v != 0 {
        1 << 28
    } else {
        0
    }
}
const fn orb_request_format(v: u32) -> u32 {
    v << 29
}
const ORB_NOTIFY: u32 = 1 << 31;
const fn management_orb_response_length(v: u32) -> u32 {
    v & 0x0000_FFFF
}
const fn management_orb_password_length(v: u32) -> u32 {
    v << 16
}
const NULL_POINTER: u16 = 1 << 15;

const fn resp_sbp_status(v: u32) -> u32 {
    (v >> 16) & 0xFF
}
const fn resp_len(v: u32) -> u32 {
    (v >> 24) & 0x07
}
const fn resp_dead(v: u32) -> u32 {
    (v >> 27) & 0x01
}
const fn resp_resp(v: u32) -> u32 {
    (v >> 28) & 0x03
}
const fn resp_src(v: u32) -> u32 {
    (v >> 30) & 0x03
}

// CDB misc-word fields.
const fn cdb_max_payload(v: u32) -> u32 {
    v << 20
}
const fn cdb_speed(v: u32) -> u32 {
    v << 24
}
const fn cdb_direction(v: u32) -> u32 {
    v << 27
}
const fn cdb_data_size(v: u32) -> u32 {
    v
}

// SCSI opcodes.
const TEST_UNIT_READY: u8 = 0x00;
const REQUEST_SENSE: u8 = 0x03;
const INQUIRY: u8 = 0x12;
const START_STOP_UNIT: u8 = 0x1B;
const READ_CAPACITY_10: u8 = 0x25;
const READ_10: u8 = 0x28;
const WRITE_10: u8 = 0x2A;

// ---- SBP-2 structures ------------------------------------------------

/// `struct sbp2_status`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sbp2Status {
    status: u32,
    orb_low: u32,
    data: [u8; 24],
}

/// `struct sbp2_pointer` (the fields are big endian on the wire; the
/// drivers store native values as upstream does).
#[repr(C)]
#[derive(Clone, Copy)]
struct Sbp2Pointer {
    high: u16,
    node_id: u16,
    low: u32,
}

/// `struct sbp2_ORB_pointer`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sbp2OrbPointer {
    high: u16,
    reserved: u16,
    low: u32,
}

/// `struct sbp2_login_response`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sbp2LoginResponse {
    login_id: u16,
    length: u16,
    command_block_agent: Sbp2Pointer,
    reconnect_hold: u32,
}

/// `struct management_ORB` (32 bytes; the C unions are flattened).
#[repr(C)]
#[derive(Clone, Copy)]
struct ManagementOrb {
    /// Login union: password part.
    password: Sbp2Pointer,
    /// Login union: response part.
    response: Sbp2Pointer,
    /// ORB flags.
    flags: u32,
    /// Response/password length union.
    length: u32,
    /// Address of the status FIFO.
    status_fifo: Sbp2Pointer,
}

/// `struct CommandDescriptorBlock`.
#[repr(C)]
#[derive(Clone, Copy)]
struct CommandDescriptorBlock {
    next_orb: Sbp2OrbPointer,
    data_descriptor: Sbp2Pointer,
    misc: u32,
    cdbs: [u8; 12],
}

const EMPTY_CDB: CommandDescriptorBlock = CommandDescriptorBlock {
    next_orb: Sbp2OrbPointer {
        high: 0,
        reserved: 0,
        low: 0,
    },
    data_descriptor: Sbp2Pointer {
        high: 0,
        node_id: 0,
        low: 0,
    },
    misc: 0,
    cdbs: [0; 12],
};

/// `struct SBP2Device`.
#[repr(C)]
#[derive(Clone, Copy)]
struct Sbp2Device {
    tr_context: i32,
    node_id: u16,
    initiator_node_id: u16,
    max_payload: u16,
    lun: u16,
    login_id: u16,
    is_connected: u8,
    mgt_orb_timeout: u8,
    orb_size: u8,
    speed: u8,
    management_agent_high: u32,
    management_agent_low: u32,
    command_block_agent_high: u32,
    command_block_agent_low: u32,
    sector_size: u32,
    max_lba: u32,
    cache: *mut CacheSet,
}

const EMPTY_DEVICE: Sbp2Device = Sbp2Device {
    tr_context: 0,
    node_id: 0,
    initiator_node_id: 0,
    max_payload: 0,
    lun: 0,
    login_id: 0,
    is_connected: 0,
    mgt_orb_timeout: 0,
    orb_size: 0,
    speed: 0,
    management_agent_high: 0,
    management_agent_low: 0,
    command_block_agent_high: 0,
    command_block_agent_low: 0,
    sector_size: 0,
    max_lba: 0,
    cache: core::ptr::null_mut(),
};

/// `inquiry_data`.
#[repr(C)]
struct InquiryData {
    peripheral_device_type: u8,
    removable_media: u8,
    iso_ecma_ansi: u8,
    response_data_format: u8,
    additional_length: u8,
    res: [u8; 3],
    vendor: [u8; 8],
    product: [u8; 16],
    revision: [u8; 4],
}

/// `sense_data`.
#[repr(C)]
struct SenseData {
    error_code: u8,
    res1: u8,
    sense_key: u8,
    information: [u8; 4],
    add_sense_len: u8,
    res3: [u8; 4],
    add_sense_code: u8,
    add_sense_qual: u8,
    res4: [u8; 4],
}

/// `read_capacity_data`.
#[repr(C)]
struct ReadCapacityData {
    last_lba: u32,
    block_length: u32,
}

// ---- global state ------------------------------------------------------

/// Driver-global state (upstream file statics).
struct Globals {
    /// `SBP2Devices[MAX_DEVICES]`.
    devices: [Sbp2Device; MAX_DEVICES],
    /// `sbp2_event_flag`.
    event_flag: i32,
    /// `iLinkIntrCBThreadID`.
    thread_id: i32,
    /// `statusFIFO` (written by the device).
    status_fifo: Sbp2Status,
    /// `cdb[MAX_ORBS]` (the SCSI ORB chain).
    cdb: [CommandDescriptorBlock; MAX_ORBS],
}

const GLOBALS_INIT: Globals = Globals {
    devices: [EMPTY_DEVICE; MAX_DEVICES],
    event_flag: 0,
    thread_id: 0,
    status_fifo: Sbp2Status {
        status: 0,
        orb_low: 0,
        data: [0; 24],
    },
    cdb: [EMPTY_CDB; MAX_ORBS],
};

static mut GLOBALS: Globals = GLOBALS_INIT;

#[inline(never)]
fn g() -> *mut Globals {
    core::hint::black_box(core::ptr::addr_of_mut!(GLOBALS))
}

/// Native `BSWAP32`.
#[inline(always)]
fn bswap32(x: u32) -> u32 {
    x.swap_bytes()
}

/// The status FIFO address (written into ORBs).
#[inline]
unsafe fn status_fifo_addr() -> u32 {
    core::ptr::addr_of_mut!((*g()).status_fifo) as u32
}

/// Volatile read of the SBP-2 status word (the device writes it).
#[inline]
unsafe fn status_fifo_status() -> u32 {
    core::ptr::read_volatile(core::ptr::addr_of!((*g()).status_fifo.status))
}

/// Volatile read of the first status data byte.
#[inline]
unsafe fn status_fifo_data0() -> u8 {
    core::ptr::read_volatile(core::ptr::addr_of!((*g()).status_fifo.data[0]))
}

/// Clear the status FIFO.
#[inline]
unsafe fn clear_status_fifo() {
    core::ptr::write_bytes(
        core::ptr::addr_of_mut!((*g()).status_fifo) as *mut u8,
        0,
        core::mem::size_of::<Sbp2Status>(),
    );
}

/// `malloc` (upstream's sysmem wrapper: interrupts suspended).
unsafe fn malloc(num_bytes: u32) -> *mut c_void {
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    let buffer = AllocSysMemory(ALLOC_FIRST, num_bytes as i32, core::ptr::null_mut());
    CpuResumeIntr(old_state);
    buffer
}

/// `free`.
unsafe fn free(buffer: *mut c_void) {
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    FreeSysMemory(buffer);
    CpuResumeIntr(old_state);
}

// ---- SBP-2 driver ------------------------------------------------------

/// `ieee1394_callback`: bus-reset notification from iLinkman.
extern "C" fn ieee1394_callback(reason: i32, _offset: u32, _size: u32) {
    if reason == ILINK_CB_BUS_RESET {
        unsafe {
            SetEventFlag((*g()).event_flag, BUS_RESET_COMPLETE);
        }
    }
}

/// `iLinkIntrCBHandlingThread`: bus-reset worker.
extern "C" fn ilink_intr_cb_handling_thread(_arg: *mut c_void) {
    // Speed (S100/S200/S400) to maximum payload nibble.
    let payload_size_lookup_table: [u8; 3] = [7, 8, 9];

    unsafe {
        loop {
            WaitEventFlag(
                (*g()).event_flag,
                BUS_RESET_COMPLETE,
                WEF_AND | WEF_CLEAR,
                core::ptr::null_mut(),
            );

            // Disconnect every currently connected device.
            let devices = core::ptr::addr_of_mut!((*g()).devices[0]);
            let mut i = 0;
            while i < MAX_DEVICES {
                let dev = devices.add(i);
                if (*dev).tr_context >= 0 {
                    release_sbp2_device(dev);
                    iLinkTrFree((*dev).tr_context);
                    (*dev).tr_context = -1;
                }
                i += 1;
            }

            let n_nodes = iLinkGetNodeCount();
            let mut target_device_id = 0;

            let mut i = 0;
            while i < n_nodes {
                if target_device_id >= MAX_DEVICES {
                    break;
                }

                let node_id = iLinkFindUnit(i, 0x0609e, 0x010483);
                if node_id < 0 {
                    i += 1;
                    continue;
                }

                let dev = devices.add(target_device_id);
                (*dev).initiator_node_id = iLinkGetLocalNodeID() as u16;
                (*dev).is_connected = 0;

                // Attempt a login into the device.
                (*dev).node_id = node_id as u16;
                let result = init_sbp2_disk(dev);
                if result < 0 {
                    i += 1;
                    continue;
                }

                (*dev).tr_context = iLinkTrAlloc(
                    (*dev).node_id,
                    iLinkGetNodeMaxSpeed((*dev).node_id) as u8,
                );

                if (*dev).tr_context >= 0 {
                    (*dev).speed = iLinkGetNodeTrSpeed((*dev).tr_context) as u8;
                    (*dev).max_payload = *payload_size_lookup_table
                        .as_ptr()
                        .add((*dev).speed as usize) as u16;
                    if init_configure_sbp2_device(dev) >= 0 {
                        (*dev).is_connected = 1;
                        target_device_id += 1;
                    }
                }
                i += 1;
            }

            // Mark the remaining slots as unused.
            while target_device_id < MAX_DEVICES {
                (*devices.add(target_device_id)).is_connected = 0;
                target_device_id += 1;
            }
        }
    }
}

/// `initSBP2Disk`: read the unit directory of the configuration ROM.
unsafe fn init_sbp2_disk(dev: *mut Sbp2Device) -> i32 {
    let mut leaf_data: u32 = 0;

    // Offsets are in quadlets from the start of the configuration ROM.
    let mut configuration_rom_offset: u32 = 5; // 0x14 / 4
    let mut unit_directory_offset: u32 = 0;

    let mut result = iLinkReadCROM(
        (*dev).node_id,
        configuration_rom_offset,
        1,
        &mut leaf_data,
    );
    if result < 0 {
        return result;
    }
    configuration_rom_offset += 1;

    // Get the unit directory's offset from the root directory.
    let directory_size = leaf_data >> 16;
    let mut i = 0;
    while i < directory_size {
        result = iLinkReadCROM(
            (*dev).node_id,
            configuration_rom_offset,
            1,
            &mut leaf_data,
        );
        if result < 0 {
            return result;
        }
        if (leaf_data >> 24) == IEEE1394_CROM_UNIT_DIRECTORY {
            unit_directory_offset = configuration_rom_offset + (leaf_data & 0x00FF_FFFF);
            break;
        }
        configuration_rom_offset += 1;
        i += 1;
    }
    if i == directory_size {
        return -1;
    }

    result = iLinkReadCROM(
        (*dev).node_id,
        unit_directory_offset,
        1,
        &mut leaf_data,
    );
    if result < 0 {
        return result;
    }

    let directory_size = leaf_data >> 16;
    let mut i = 0;
    while i < directory_size {
        // Get the offset in the configuration ROM of the unit record.
        result = iLinkReadCROM(
            (*dev).node_id,
            unit_directory_offset + 1 + i,
            1,
            &mut leaf_data,
        );
        if result < 0 {
            return result;
        }

        match leaf_data >> 24 {
            // Management Agent CSR address.
            IEEE1394_CROM_CSR_OFFSET => {
                let management_agent_addr = leaf_data & 0x00FF_FFFF;
                (*dev).management_agent_low = management_agent_addr
                    .wrapping_mul(4)
                    .wrapping_add(0xf000_0000);
                (*dev).management_agent_high = 0x0000_ffff;
            }
            IEEE1394_CROM_UNIT_CHARA => {
                (*dev).mgt_orb_timeout = ((leaf_data & 0x0000_FF00) >> 8) as u8;
                (*dev).orb_size = (leaf_data & 0x0000_00FF) as u8;
            }
            IEEE1394_CROM_LOGICAL_UNIT_NUM => {
                (*dev).lun = (leaf_data & 0x0000_FFFF) as u16;
            }
            _ => {}
        }
        i += 1;
    }

    1
}

/// `initConfigureSBP2Device`.
unsafe fn init_configure_sbp2_device(dev: *mut Sbp2Device) -> i32 {
    let mut retries: u8 = 10;
    loop {
        if ieee1394_send_management_orb(SBP2_LOGIN_REQUEST, dev) < 0 {
            retries -= 1;
        } else {
            break;
        }
        if retries == 0 {
            return -1;
        }
    }

    if ieee1394_initialize_fetch_agent(dev) < 0 {
        return -2;
    }

    if configure_sbp2_device(dev) < 0 {
        return -3;
    }

    0
}

/// `ieee1394_SendManagementORB`.
unsafe fn ieee1394_send_management_orb(mode: i32, dev: *mut Sbp2Device) -> i32 {
    clear_status_fifo();
    let mut login_result: Sbp2LoginResponse = core::mem::zeroed();
    let mut new_management_orb: ManagementOrb = core::mem::zeroed();

    new_management_orb.status_fifo.low = status_fifo_addr();
    new_management_orb.flags =
        ORB_NOTIFY | orb_request_format(0) | management_orb_function(mode);

    match mode {
        SBP2_LOGIN_REQUEST => {
            new_management_orb.flags |= management_orb_reconnect(0)
                | management_orb_exclusive(1)
                | management_orb_lun((*dev).lun);

            new_management_orb.response.low = &mut login_result as *mut Sbp2LoginResponse as u32;
            new_management_orb.length = management_orb_response_length(
                core::mem::size_of::<Sbp2LoginResponse>() as u32,
            ) | management_orb_password_length(0);
        }
        _ => {}
    }

    let mut address = Sbp2Pointer {
        high: 0,
        node_id: (*dev).initiator_node_id,
        low: &mut new_management_orb as *mut ManagementOrb as u32,
    };

    let mut result = iLinkTrWrite(
        (*dev).tr_context,
        (*dev).management_agent_high as u16,
        (*dev).management_agent_low,
        &mut address as *mut Sbp2Pointer as *mut c_void,
        8,
    );
    if result < 0 {
        return result;
    }

    result = ieee1394_sync_with_timeout((*dev).mgt_orb_timeout as u32);

    if result >= 0 {
        match mode {
            SBP2_LOGIN_REQUEST => {
                (*dev).command_block_agent_high = login_result.command_block_agent.high as u32;
                (*dev).command_block_agent_low = login_result.command_block_agent.low;
                (*dev).login_id = login_result.login_id;
            }
            _ => {}
        }

        // Validate the fetch agent's CSR address.
        if ((*dev).command_block_agent_low < 0xF001_0000)
            || (((*dev).command_block_agent_high & 0xFFFF) != 0x0000_FFFF)
        {
            result = -1;
        }
    }

    result
}

/// `ieee1394_ResetFetchAgent`.
unsafe fn ieee1394_reset_fetch_agent(dev: *mut Sbp2Device) {
    let mut dummy: u32 = 0;
    let _ = iLinkTrWrite(
        (*dev).tr_context,
        (*dev).command_block_agent_high as u16,
        (*dev).command_block_agent_low.wrapping_add(0x04),
        &mut dummy as *mut u32 as *mut c_void,
        4,
    );
}

/// `ieee1394_GetFetchAgentState`.
unsafe fn ieee1394_get_fetch_agent_state(dev: *mut Sbp2Device) -> i32 {
    let mut fetch_agent_state: u32 = 0;
    let result = iLinkTrRead(
        (*dev).tr_context,
        (*dev).command_block_agent_high as u16,
        (*dev).command_block_agent_low,
        &mut fetch_agent_state as *mut u32 as *mut c_void,
        4,
    );
    if result < 0 {
        -1
    } else {
        bswap32(fetch_agent_state) as i32
    }
}

/// `ieee1394_InitializeFetchAgent`.
unsafe fn ieee1394_initialize_fetch_agent(dev: *mut Sbp2Device) -> i32 {
    let dummy_orb = malloc((*dev).orb_size as u32 * 4);
    if dummy_orb.is_null() {
        return -1;
    }
    core::ptr::write_bytes(dummy_orb as *mut u8, 0, (*dev).orb_size as usize * 4);

    ieee1394_reset_fetch_agent(dev);

    // Write the address of the dummy ORB to the ORB_POINTER register.
    let mut address = Sbp2Pointer {
        low: dummy_orb as u32,
        node_id: (*dev).initiator_node_id,
        high: 0,
    };

    let orb_pointer = dummy_orb as *mut Sbp2OrbPointer;
    (*orb_pointer).reserved = NULL_POINTER;
    (*orb_pointer).high = 0;
    (*orb_pointer).low = 0;
    let management_orb = dummy_orb as *mut ManagementOrb;
    (*management_orb).flags = ORB_NOTIFY | orb_request_format(3);

    let mut retries = 0;
    loop {
        let result = iLinkTrWrite(
            (*dev).tr_context,
            (*dev).command_block_agent_high as u16,
            (*dev).command_block_agent_low.wrapping_add(0x08),
            &mut address as *mut Sbp2Pointer as *mut c_void,
            8,
        );
        if result >= 0 {
            break;
        }
        ieee1394_reset_fetch_agent(dev);
        retries += 1;
        if retries > 3 {
            free(dummy_orb);
            return -1;
        }
    }

    ieee1394_sync();
    ieee1394_get_fetch_agent_state(dev);

    free(dummy_orb);

    1
}

/// `ieee1394_SendCommandBlockORB`.
unsafe fn ieee1394_send_command_block_orb(
    dev: *mut Sbp2Device,
    first_cdb: *mut CommandDescriptorBlock,
) -> i32 {
    clear_status_fifo();

    let mut address = Sbp2Pointer {
        low: first_cdb as u32,
        node_id: (*dev).initiator_node_id,
        high: 0,
    };

    let mut retries = 0;
    loop {
        let result = iLinkTrWrite(
            (*dev).tr_context,
            (*dev).command_block_agent_high as u16,
            (*dev).command_block_agent_low.wrapping_add(0x08),
            &mut address as *mut Sbp2Pointer as *mut c_void,
            8,
        );
        if result >= 0 {
            break;
        }

        DelayThread(200_000);
        ieee1394_reset_fetch_agent(dev);

        retries += 1;
        if retries > 3 {
            return -1;
        }
    }

    1
}

/// `ProcessStatus`: decode the status FIFO.
fn process_status() -> i32 {
    unsafe {
        let status_fifo_result = status_fifo_status();
        let status = resp_sbp_status(status_fifo_result);
        let resp = resp_resp(status_fifo_result);
        let dead = resp_dead(status_fifo_result);
        let len = resp_len(status_fifo_result);
        // Upstream shifts a byte by 16 (always zero), then defaults to 1.
        let mut sense = ((status_fifo_data0() as u32) >> 16) & 0xF;

        if sense == 0 {
            sense = 1;
        }

        let result = if (status == 0 || status == 0x0B) && resp == 0 && dead == 0 && len == 1 {
            0
        } else {
            -(sense as i32)
        };
        result
    }
}

/// `ieee1394_Sync_withTimeout`.
unsafe fn ieee1394_sync_with_timeout(n_500ms_units: u32) -> i32 {
    let mut i: u32 = 0;

    while resp_src(status_fifo_status()) == 0 {
        if i > n_500ms_units.wrapping_mul(10000) {
            return -1;
        }
        DelayThread(50);
        i += 1;
    }
    process_status()
}

/// `ieee1394_Sync`.
unsafe fn ieee1394_sync() -> i32 {
    while resp_src(status_fifo_status()) == 0 {
        DelayThread(50);
    }
    process_status()
}

/// `DeinitIEEE1394`.
#[allow(dead_code)]
unsafe fn deinit_ieee1394() {
    TerminateThread((*g()).thread_id);
    DeleteThread((*g()).thread_id);
    DeleteEventFlag((*g()).event_flag);
}

// ---- SCSI layer --------------------------------------------------------

/// Fill the common ORB fields of a CDB.
unsafe fn cdb_prepare(
    cdb: *mut CommandDescriptorBlock,
    dev: *mut Sbp2Device,
    data_size: u32,
    direction: u32,
) {
    (*cdb).misc = ORB_NOTIFY
        | orb_request_format(0)
        | cdb_max_payload((*dev).max_payload as u32)
        | cdb_direction(direction)
        | cdb_speed((*dev).speed as u32)
        | cdb_data_size(data_size);

    (*cdb).data_descriptor.high = 0;
    (*cdb).data_descriptor.node_id = (*dev).initiator_node_id;

    (*cdb).next_orb.high = 0;
    (*cdb).next_orb.low = 0;
    (*cdb).next_orb.reserved = NULL_POINTER;
}

/// `scsiTestUnitReady`.
unsafe fn scsi_test_unit_ready(dev: *mut Sbp2Device) -> i32 {
    let mut cdb: CommandDescriptorBlock = EMPTY_CDB;

    cdb_prepare(&mut cdb, dev, 0, WRITE_TRANSACTION);
    cdb.data_descriptor.low = 0;
    cdb.cdbs[3] = TEST_UNIT_READY;

    ieee1394_send_command_block_orb(dev, &mut cdb);
    ieee1394_sync()
}

/// `scsiRequestSense`.
unsafe fn scsi_request_sense(dev: *mut Sbp2Device, buffer: *mut c_void, size: i32) -> i32 {
    let mut cdb: CommandDescriptorBlock = EMPTY_CDB;

    cdb_prepare(&mut cdb, dev, size as u32, WRITE_TRANSACTION);
    cdb.data_descriptor.low = buffer as u32;
    cdb.cdbs[3] = REQUEST_SENSE;
    cdb.cdbs[7] = size as u8; // allocation length

    ieee1394_send_command_block_orb(dev, &mut cdb);
    ieee1394_sync()
}

/// `scsiInquiry`.
unsafe fn scsi_inquiry(dev: *mut Sbp2Device, buffer: *mut c_void, size: i32) -> i32 {
    let mut cdb: CommandDescriptorBlock = EMPTY_CDB;

    cdb_prepare(&mut cdb, dev, size as u32, WRITE_TRANSACTION);
    cdb.data_descriptor.low = buffer as u32;
    cdb.cdbs[3] = INQUIRY;
    cdb.cdbs[1] = 0; // page code
    cdb.cdbs[7] = size as u8; // reply length

    ieee1394_send_command_block_orb(dev, &mut cdb);
    let ret = ieee1394_sync();

    if ret == 0 {
        let p = buffer as *mut u32;
        let mut i = 0;
        while i < (size as u32 / 4) as usize {
            *p.add(i) = bswap32(*p.add(i));
            i += 1;
        }
    }

    ret
}

/// `scsiStartStopUnit`.
unsafe fn scsi_start_stop_unit(dev: *mut Sbp2Device) -> i32 {
    let mut cdb: CommandDescriptorBlock = EMPTY_CDB;

    cdb_prepare(&mut cdb, dev, 0, WRITE_TRANSACTION);
    cdb.data_descriptor.low = 0;
    cdb.cdbs[3] = START_STOP_UNIT;
    cdb.cdbs[2] = 1; // reserved/immed
    cdb.cdbs[7] = 1; // start the media and acquire the format type

    ieee1394_send_command_block_orb(dev, &mut cdb);
    ieee1394_sync()
}

/// `scsiReadCapacity`.
unsafe fn scsi_read_capacity(dev: *mut Sbp2Device, buffer: *mut c_void, size: i32) -> i32 {
    let mut cdb: CommandDescriptorBlock = EMPTY_CDB;

    cdb_prepare(&mut cdb, dev, size as u32, WRITE_TRANSACTION);
    cdb.data_descriptor.low = buffer as u32;
    cdb.cdbs[3] = READ_CAPACITY_10;

    ieee1394_send_command_block_orb(dev, &mut cdb);
    ieee1394_sync()
}

/// `scsiReadSector`: read `sector_count` device sectors at `lba`.
unsafe fn scsi_read_sector(
    dev: *mut Sbp2Device,
    lba: u32,
    buffer: *mut u8,
    sector_count: i32,
) -> i32 {
    let cdb = core::ptr::addr_of_mut!((*g()).cdb[0]);

    let sectors_per_block = XFER_BLOCK_SIZE / (*dev).sector_size;
    let mut orbs_remaining = sector_count as u32 / sectors_per_block;
    if (sector_count as u32 % sectors_per_block) != 0 {
        orbs_remaining += 1;
    }

    let mut starting_lba = lba;
    let mut sectors_remaining = sector_count as u32;
    let mut buffer_ptr = buffer;

    let mut result = 0;
    let mut previous_req_buffer: *mut u8 = core::ptr::null_mut();
    let mut block_num: u32 = 0;
    let mut sectors_to_read: u32 = 0;

    while orbs_remaining > 0 && result == 0 {
        let n_orbs = if orbs_remaining > MAX_ORBS as u32 {
            MAX_ORBS as u32
        } else {
            orbs_remaining
        };

        if block_num > 0 {
            // Byte-swap the previously read block while the new one is in flight.
            let p = previous_req_buffer as *mut u32;
            let mut i = 0;
            while i < (sectors_to_read << 7) as usize {
                *p.add(i) = bswap32(*p.add(i));
                i += 1;
            }
            result = ieee1394_sync();
        }

        previous_req_buffer = buffer_ptr;

        let mut i: u32 = 0;
        while i < n_orbs {
            sectors_to_read = if sectors_remaining > sectors_per_block {
                sectors_per_block
            } else {
                sectors_remaining
            };

            let orb = cdb.add(i as usize);
            (*orb).misc = ORB_NOTIFY
                | orb_request_format(0)
                | cdb_max_payload((*dev).max_payload as u32)
                | cdb_direction(WRITE_TRANSACTION)
                | cdb_speed((*dev).speed as u32)
                | cdb_data_size((*dev).sector_size * sectors_to_read);

            (*orb).data_descriptor.low = buffer_ptr as u32;
            (*orb).data_descriptor.high = 0;
            (*orb).data_descriptor.node_id = (*dev).initiator_node_id;

            if i > 0 {
                let prev = orb.sub(1);
                (*prev).next_orb.high = 0;
                (*prev).next_orb.low = orb as u32;
                (*prev).next_orb.reserved = 0;
            }

            // SCSI read(10) command.
            (*orb).cdbs[3] = READ_10;
            (*orb).cdbs[2] = 0;
            (*orb).cdbs[1] = ((starting_lba & 0xFF00_0000) >> 24) as u8;
            (*orb).cdbs[0] = ((starting_lba & 0xFF_0000) >> 16) as u8;
            (*orb).cdbs[7] = ((starting_lba & 0xFF00) >> 8) as u8;
            (*orb).cdbs[6] = (starting_lba & 0xFF) as u8;
            (*orb).cdbs[5] = 0;
            (*orb).cdbs[4] = ((sectors_to_read & 0xFF00) >> 8) as u8;
            (*orb).cdbs[11] = (sectors_to_read & 0xFF) as u8;
            (*orb).cdbs[10] = 0;
            (*orb).cdbs[9] = 0;
            (*orb).cdbs[8] = 0;

            starting_lba = starting_lba.wrapping_add(sectors_to_read);
            sectors_remaining -= sectors_to_read;
            buffer_ptr = buffer_ptr.add(((*dev).sector_size * sectors_to_read) as usize);
            i += 1;
        }

        // NULL-terminate the last ORB.
        let last = cdb.add((i - 1) as usize);
        (*last).next_orb.high = 0;
        (*last).next_orb.low = 0;
        (*last).next_orb.reserved = NULL_POINTER;

        ieee1394_send_command_block_orb(dev, cdb);

        orbs_remaining -= n_orbs;
        block_num += 1;
    }

    // Sync and byte-swap the last block.
    result = ieee1394_sync();
    let p = previous_req_buffer as *mut u32;
    let mut i = 0;
    while i < (sectors_to_read << 7) as usize {
        *p.add(i) = bswap32(*p.add(i));
        i += 1;
    }

    result
}

/// `scsiWriteSector`: write `sector_count` device sectors at `lba`.
unsafe fn scsi_write_sector(
    dev: *mut Sbp2Device,
    lba: u32,
    buffer: *const u8,
    sector_count: i32,
) -> i32 {
    let cdb = core::ptr::addr_of_mut!((*g()).cdb[0]);

    let sectors_per_block = XFER_BLOCK_SIZE / (*dev).sector_size;
    let mut orbs_remaining = sector_count as u32 / sectors_per_block;
    if (sector_count as u32 % sectors_per_block) != 0 {
        orbs_remaining += 1;
    }

    let mut starting_lba = lba;
    let mut sectors_remaining = sector_count as u32;
    let mut buffer_ptr = buffer;

    // Do not let the maximum payload exceed 512 bytes.
    let max_payload = if (*dev).max_payload > 7 {
        7
    } else {
        (*dev).max_payload
    };

    let mut result = 0;
    while orbs_remaining > 0 && result == 0 {
        let n_orbs = if orbs_remaining > MAX_ORBS as u32 {
            MAX_ORBS as u32
        } else {
            orbs_remaining
        };

        let mut i: u32 = 0;
        while i < n_orbs {
            let sectors_to_read = if sectors_remaining > sectors_per_block {
                sectors_per_block
            } else {
                sectors_remaining
            };

            let orb = cdb.add(i as usize);
            (*orb).misc = ORB_NOTIFY
                | orb_request_format(0)
                | cdb_max_payload(max_payload as u32)
                | cdb_direction(READ_TRANSACTION)
                | cdb_speed((*dev).speed as u32)
                | cdb_data_size((*dev).sector_size * sectors_to_read);

            (*orb).data_descriptor.low = buffer_ptr as u32;
            (*orb).data_descriptor.high = 0;
            (*orb).data_descriptor.node_id = (*dev).initiator_node_id;

            if i > 0 {
                let prev = orb.sub(1);
                (*prev).next_orb.high = 0;
                (*prev).next_orb.low = orb as u32;
                (*prev).next_orb.reserved = 0;
            }

            // SCSI write(10) command.
            (*orb).cdbs[3] = WRITE_10;
            (*orb).cdbs[2] = 0;
            (*orb).cdbs[1] = ((starting_lba & 0xFF00_0000) >> 24) as u8;
            (*orb).cdbs[0] = ((starting_lba & 0xFF_0000) >> 16) as u8;
            (*orb).cdbs[7] = ((starting_lba & 0xFF00) >> 8) as u8;
            (*orb).cdbs[6] = (starting_lba & 0xFF) as u8;
            (*orb).cdbs[5] = 0;
            (*orb).cdbs[4] = ((sectors_to_read & 0xFF00) >> 8) as u8;
            (*orb).cdbs[11] = (sectors_to_read & 0xFF) as u8;
            (*orb).cdbs[10] = 0;
            (*orb).cdbs[9] = 0;
            (*orb).cdbs[8] = 0;

            starting_lba = starting_lba.wrapping_add(sectors_to_read);
            sectors_remaining -= sectors_to_read;
            buffer_ptr = buffer_ptr.add(((*dev).sector_size * sectors_to_read) as usize);
            i += 1;
        }

        // NULL-terminate the last ORB.
        let last = cdb.add((i - 1) as usize);
        (*last).next_orb.high = 0;
        (*last).next_orb.low = 0;
        (*last).next_orb.reserved = NULL_POINTER;

        ieee1394_send_command_block_orb(dev, cdb);
        result = ieee1394_sync();

        orbs_remaining -= n_orbs;
    }

    result
}

/// `InitializeSCSIDevice`.
unsafe fn initialize_scsi_device(dev: *mut Sbp2Device) -> i32 {
    let mut id: InquiryData = core::mem::zeroed();
    let mut sd: SenseData = core::mem::zeroed();
    let mut rcd: ReadCapacityData = core::mem::zeroed();

    let mut stat = scsi_inquiry(
        dev,
        &mut id as *mut InquiryData as *mut c_void,
        core::mem::size_of::<InquiryData>() as i32,
    );
    if stat < 0 {
        return -1;
    }

    stat = scsi_read_capacity(
        dev,
        &mut rcd as *mut ReadCapacityData as *mut c_void,
        core::mem::size_of::<ReadCapacityData>() as i32,
    );
    if stat != 0 {
        return -1;
    }

    (*dev).sector_size = rcd.block_length;
    (*dev).max_lba = rcd.last_lba;

    loop {
        stat = scsi_test_unit_ready(dev);
        if stat == 0 {
            break;
        }

        stat = scsi_request_sense(
            dev,
            &mut sd as *mut SenseData as *mut c_void,
            core::mem::size_of::<SenseData>() as i32,
        );
        let _ = stat;

        if sd.error_code == 0x70 && sd.sense_key != 0x00 {
            if sd.sense_key == 0x02 && sd.add_sense_code == 0x04 && sd.add_sense_qual == 0x02 {
                stat = scsi_start_stop_unit(dev);
                if stat != 0 {
                    return -1;
                }
            }
        }
    }

    0
}

/// `releaseSBP2Device`.
unsafe fn release_sbp2_device(dev: *mut Sbp2Device) {
    part_disconnect(dev as *mut c_void);
    if !(*dev).cache.is_null() {
        scache_kill((*dev).cache);
        (*dev).cache = core::ptr::null_mut();
    }
}

/// `ConfigureSBP2Device`.
unsafe fn configure_sbp2_device(dev: *mut Sbp2Device) -> i32 {
    let ret = initialize_scsi_device(dev);
    if ret < 0 {
        return ret;
    }

    (*dev).cache = scache_init(
        dev as *mut c_void,
        scsi_read_callback,
        scsi_write_callback,
        (*dev).sector_size,
        BLOCK_SIZE_IEEE1394_DISK,
    );
    if (*dev).cache.is_null() {
        return ret;
    }

    part_connect(dev as *mut c_void, (*dev).cache, (*dev).max_lba)
}

/// Sector-cache read callback: `scsiReadSector`.
extern "C" fn scsi_read_callback(dev: *mut c_void, sector: u32, buf: *mut u8, count: u32) -> i32 {
    unsafe { scsi_read_sector(dev as *mut Sbp2Device, sector, buf, count as i32) }
}

/// Sector-cache write callback: `scsiWriteSector`.
extern "C" fn scsi_write_callback(
    dev: *mut c_void,
    sector: u32,
    buf: *const u8,
    count: u32,
) -> i32 {
    unsafe { scsi_write_sector(dev as *mut Sbp2Device, sector, buf, count as i32) }
}

// ---- module entry ------------------------------------------------------

/// `init_ieee1394DiskDriver`.
unsafe fn init_ieee1394_disk_driver() {
    let g = g();
    let devices = core::ptr::addr_of_mut!((*g).devices[0]);
    let mut i = 0;
    while i < MAX_DEVICES {
        (*(devices.add(i))).is_connected = 0;
        (*(devices.add(i))).node_id = 0;
        (*(devices.add(i))).tr_context = -1;
        i += 1;
    }

    let evfp = IopEvent {
        attr: EA_MULTI,
        option: 0,
        bits: 0,
    };
    (*g).event_flag = CreateEventFlag(&evfp as *const IopEvent as *const c_void);

    let thread_data = IopThread {
        attr: TH_C,
        option: 0,
        func: ilink_intr_cb_handling_thread as *const c_void,
        stack_size: 0x420,
        priority: 0x30,
    };
    (*g).thread_id = CreateThread(
        &thread_data as *const IopThread as *mut c_void,
    );
    StartThread((*g).thread_id, core::ptr::null_mut());

    iLinkSetTrCallbackHandler(ieee1394_callback as *mut c_void);

    iLinkEnableSBus();
}

/// Module entry: initialize FAT, the 1394 disk driver and the `sd:`
/// iomanX device.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        if init_fat() != 0 {
            return MODULE_NO_RESIDENT_END;
        }

        init_ieee1394_disk_driver();
        init_fs(b"sd\0".as_ptr(), b"IEEE1394_disk\0".as_ptr());

        MODULE_RESIDENT_END
    }
}
