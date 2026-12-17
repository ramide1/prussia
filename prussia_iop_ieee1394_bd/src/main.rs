//! `IEEE1394_bd` IOP module (ps2sdk `iop/iLink/IEEE1394_bd` port, v1.1):
//! SBP-2 mass-storage driver over IEEE 1394 / i.Link. It talks to
//! `iLinkman` for transactions, logs into SBP-2 targets found on the
//! bus, drives their fetch agent and command block agent, and exposes
//! the attached disk through the SCSI layer as a BDM block device
//! (`path = "ilink"`, name `sd<devNr>`). A bus-reset callback thread
//! re-scans the bus and (re)connects devices.
//!
//! Transliteration of `main.c`, `sbp2_driver.c` and `scsi.c` (AFL 2.0,
//! ps2dev). There is no i.Link hardware in this environment: evidence
//! is build + PCSX2 load (`modres`), not runtime behaviour.
//!
//! Deviations: `M_PRINTF`/`M_DEBUG` diagnostics are omitted (the
//! `module_debug.h` console output); `memset`/`memcpy` are `core::ptr`
//! intrinsics; `malloc`/`free` keep the upstream interrupt-suspended
//! `AllocSysMemory`/`FreeSysMemory` wrappers; the packed SBP-2
//! structures are declared `repr(C)` (identical field offsets, but
//! naturally aligned) instead of `packed`; `usbhdfsd-common.h` is not
//! needed (nothing from it is used by this module); the thread
//! parameter block is built at start time instead of being a mutable
//! global.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;

use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::imports::{
    AllocSysMemory, ClearEventFlag, CreateEventFlag, CreateThread, CpuResumeIntr, CpuSuspendIntr,
    DelayThread, DeleteEventFlag, DeleteThread, FreeSysMemory, SetEventFlag, StartThread,
    TerminateThread, WaitEventFlag,
};
use prussia_iop_kernel::thread::IopThread;
use prussia_iop_rt::imports::{
    bdm_connect_bd, bdm_disconnect_bd, iLinkEnableSBus, iLinkFindUnit, iLinkGetGenerationNumber,
    iLinkGetLocalNodeID, iLinkGetNodeCount, iLinkGetNodeMaxSpeed, iLinkGetNodeTrSpeed,
    iLinkReadCROM, iLinkResetSBus, iLinkSetNodeCapabilities, iLinkSetTrCallbackHandler,
    iLinkSetNodeTrSpeed, iLinkTrAlloc, iLinkTrFree, iLinkTrRead, iLinkTrWrite, BlockDevice,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("IEEE1394_bd", 1, 1);

// ---- constants -------------------------------------------------------

/// `XFER_BLOCK_SIZE`: max transfer (65536 - 512, the Oxford 934 limit).
const XFER_BLOCK_SIZE: u32 = 65024;
/// `READ_TRANSACTION`.
const READ_TRANSACTION: u32 = 0;
/// `WRITE_TRANSACTION`.
const WRITE_TRANSACTION: u32 = 1;

/// `MAX_DEVICES`.
const MAX_DEVICES: usize = 5;
/// `NUM_DEVICES`.
const NUM_DEVICES: usize = 2;
/// `SCSI_MAX_RETRIES`.
const SCSI_MAX_RETRIES: i32 = 16;

/// `WRITE_REQ_INCOMING`.
const WRITE_REQ_INCOMING: u32 = 1;
/// `READ_REQ_INCOMING`.
const READ_REQ_INCOMING: u32 = 2;
/// `BUS_RESET_COMPLETE`.
const BUS_RESET_COMPLETE: u32 = 4;
/// `ERROR_TIME_OUT`.
const ERROR_TIME_OUT: u32 = 8;

/// `WEF_AND`.
const WEF_AND: i32 = 0;
/// `WEF_CLEAR`.
const WEF_CLEAR: i32 = 0x10;
/// `EA_MULTI`.
const EA_MULTI: u32 = 2;
/// `TH_C`.
const TH_C: u32 = 0x0200_0000;
/// `ALLOC_FIRST`.
const ALLOC_FIRST: i32 = 0;

// Management ORB opcodes.
const SBP2_LOGIN_REQUEST: i32 = 0x0;
const SBP2_QUERY_LOGINS_REQUEST: i32 = 0x1;
const SBP2_RECONNECT_REQUEST: i32 = 0x3;
const SBP2_SET_PASSWORD_REQUEST: i32 = 0x4;
const SBP2_LOGOUT_REQUEST: i32 = 0x7;
const SBP2_ABORT_TASK_REQUEST: i32 = 0xb;
const SBP2_ABORT_TASK_SET: i32 = 0xc;
const SBP2_LOGICAL_UNIT_RESET: i32 = 0xe;
const SBP2_TARGET_RESET_REQUEST: i32 = 0xf;

// Configuration ROM keys.
const IEEE1394_CROM_LOGICAL_UNIT_NUM: u32 = 0x14;
const IEEE1394_CROM_UNIT_CHARA: u32 = 0x3A;
const IEEE1394_CROM_CSR_OFFSET: u32 = 0x54;
const IEEE1394_CROM_UNIT_DIRECTORY: u32 = 0xD1;

// ORB/management macros.
const fn management_orb_loginid(v: u32) -> u32 {
    v
}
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

// SCSI CDB payload macros.
const fn cdb_page_size(v: u32) -> u32 {
    v << 16
}
const fn cdb_page_table_present(v: u32) -> u32 {
    v << 19
}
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
    v & 0xFFFF
}

// SCSI opcodes (`scsi.h`).
const TEST_UNIT_READY: u8 = 0x00;
const REQUEST_SENSE: u8 = 0x03;
const INQUIRY: u8 = 0x12;
const START_STOP_UNIT: u8 = 0x1B;
const READ_CAPACITY_10: u8 = 0x25;
const READ_10: u8 = 0x28;
const WRITE_10: u8 = 0x2A;
const READ_16: u8 = 0x88;
const WRITE_16: u8 = 0x8A;
const SERVICE_ACTION_IN: u8 = 0x9E;

/// `EIO`.
const EIO: i32 = 5;

/// Byte-swap a 32-bit word (`BSWAP32`).
#[inline(always)]
const fn bswap32(x: u32) -> u32 {
    x.swap_bytes()
}

// ---- wire structures -------------------------------------------------

/// `struct sbp2_status` (32 bytes).
#[repr(C)]
struct Sbp2Status {
    status: u32,
    orb_low: u32,
    data: [u8; 24],
}

/// `struct sbp2_pointer`.
#[repr(C)]
struct Sbp2Pointer {
    high: u16,
    node_id: u16,
    low: u32,
}

/// `struct sbp2_ORB_pointer`.
#[repr(C)]
struct Sbp2OrbPointer {
    high: u16,
    reserved: u16,
    low: u32,
}

/// `struct sbp2_login_response`.
#[repr(C)]
struct Sbp2LoginResponse {
    login_id: u16,
    length: u16,
    command_block_agent: Sbp2Pointer,
    reconnect_hold: u32,
}

/// `struct management_ORB` (the `function_data` union flattened).
#[repr(C)]
struct ManagementOrb {
    function_data: [u32; 4],
    flags: u32,
    length: u32,
    status_fifo: Sbp2Pointer,
}

/// `struct CommandDescriptorBlock`.
#[repr(C)]
struct CommandDescriptorBlock {
    next_orb: Sbp2OrbPointer,
    data_descriptor: Sbp2Pointer,
    misc: u32,
    cdbs: [u8; 16],
}

/// `struct scsi_interface`.
#[repr(C)]
struct ScsiInterface {
    priv_: *mut c_void,
    name: *const u8,
    dev_nr: u32,
    max_sectors: u32,
    get_max_lun: Option<extern "C" fn(*mut ScsiInterface) -> i32>,
    queue_cmd:
        Option<extern "C" fn(*mut ScsiInterface, *const u8, u32, *mut u8, u32, u32) -> i32>,
}

/// `struct SBP2Device`.
#[repr(C)]
struct SBP2Device {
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
    cache: *mut c_void,
    scsi: ScsiInterface,
}

const EMPTY_DEVICE: SBP2Device = SBP2Device {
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
    scsi: ScsiInterface {
        priv_: core::ptr::null_mut(),
        name: core::ptr::null(),
        dev_nr: 0,
        max_sectors: 0,
        get_max_lun: None,
        queue_cmd: None,
    },
};

const fn block_device_new() -> BlockDevice {
    BlockDevice {
        priv_: core::ptr::null_mut(),
        name: core::ptr::null(),
        dev_nr: 0,
        par_nr: 0,
        par_id: 0,
        sector_size: 0,
        sector_offset: 0,
        sector_count: 0,
        read: None,
        write: None,
        flush: None,
        stop: None,
        path: core::ptr::null(),
    }
}

// ---- module state ----------------------------------------------------

/// All mutable module state, kept in one BSS object reached through
/// [`g`] (one HI16/LO16 pair; the `srxfixup` IRX1 conversion needs each
/// pair adjacent).
struct Globals {
    devices: [SBP2Device; MAX_DEVICES],
    write_buffer: *mut u8,
    sbp2_event_flag: i32,
    intr_cb_thread_id: i32,
    status_fifo: Sbp2Status,
    scsi_bd: [BlockDevice; NUM_DEVICES],
}

const GLOBALS_INIT: Globals = Globals {
    devices: [EMPTY_DEVICE; MAX_DEVICES],
    write_buffer: core::ptr::null_mut(),
    sbp2_event_flag: 0,
    intr_cb_thread_id: 0,
    status_fifo: Sbp2Status {
        status: 0,
        orb_low: 0,
        data: [0; 24],
    },
    scsi_bd: [block_device_new(), block_device_new()],
};

static mut GLOBALS: Globals = GLOBALS_INIT;

#[inline(never)]
fn g() -> *mut Globals {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(GLOBALS) })
}

#[inline(always)]
unsafe fn sbp2_dev(i: usize) -> *mut SBP2Device {
    core::ptr::addr_of_mut!((*g()).devices[0]).add(i)
}

#[inline(always)]
unsafe fn scsi_bd(i: usize) -> *mut BlockDevice {
    core::ptr::addr_of_mut!((*g()).scsi_bd[0]).add(i)
}

/// `statusFIFO` (a union upstream; the byte view is debug-only).
#[inline(always)]
unsafe fn status_fifo() -> *mut Sbp2Status {
    core::ptr::addr_of_mut!((*g()).status_fifo)
}

/// Event flag creation data.
static EVFP: IopEvent = IopEvent {
    attr: EA_MULTI,
    option: 0,
    bits: 0,
};

#[inline(never)]
fn evfp() -> *const IopEvent {
    core::hint::black_box(core::ptr::addr_of!(EVFP))
}

/// `PayloadSizeLookupTable[speed]` (S100/S200/S400); speed is not
/// range-checked upstream.
#[inline(never)]
fn payload_size(speed: usize) -> u8 {
    static TABLE: [u8; 3] = [7, 8, 9];
    unsafe { *core::ptr::addr_of!(TABLE[0]).add(speed) }
}

// ---- sysmem-backed malloc/free ---------------------------------------

unsafe fn malloc(num_bytes: i32) -> *mut c_void {
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    let buffer = AllocSysMemory(ALLOC_FIRST, num_bytes, core::ptr::null_mut());
    CpuResumeIntr(old_state);
    buffer
}

unsafe fn free(buffer: *mut c_void) {
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    FreeSysMemory(buffer);
    CpuResumeIntr(old_state);
}

// ---- SBP-2 driver ----------------------------------------------------

/// `ieee1394_callback`: the only event handled is the bus reset (the
/// write-request check is `#if 0` upstream).
unsafe extern "C" fn ieee1394_callback(reason: i32, _offset: u32, _size: u32) {
    if reason == I_LINK_CB_BUS_RESET {
        SetEventFlag((*g()).sbp2_event_flag, BUS_RESET_COMPLETE);
    }
}

/// `init_ieee1394DiskDriver`.
unsafe fn init_ieee1394_disk_driver() {
    let mut i = 0;
    while i < MAX_DEVICES {
        let dev = sbp2_dev(i);
        (*dev).is_connected = 0;
        (*dev).node_id = 0;
        (*dev).tr_context = -1;

        (*dev).scsi.priv_ = dev as *mut c_void;
        (*dev).scsi.name = b"sd\0".as_ptr();
        (*dev).scsi.dev_nr = i as u32;
        (*dev).scsi.max_sectors = XFER_BLOCK_SIZE / 512;
        (*dev).scsi.get_max_lun = Some(sbp2_get_max_lun);
        (*dev).scsi.queue_cmd = Some(sbp2_queue_cmd);
        i += 1;
    }

    (*g()).write_buffer = malloc(XFER_BLOCK_SIZE as i32) as *mut u8;

    (*g()).sbp2_event_flag = CreateEventFlag(evfp() as *const c_void);

    let mut thread_data = IopThread {
        attr: TH_C,
        option: 0,
        func: i_link_intr_cb_handling_thread as *const c_void,
        stack_size: 0x1000,
        priority: 0x30,
    };
    (*g()).intr_cb_thread_id =
        CreateThread(&mut thread_data as *mut IopThread as *mut c_void);
    StartThread((*g()).intr_cb_thread_id, core::ptr::null_mut());

    iLinkSetTrCallbackHandler(ieee1394_callback as *mut c_void);

    iLinkEnableSBus();
}

/// `initConfigureSBP2Device`: log into the device and start its fetch
/// agent.
unsafe fn init_configure_sbp2_device(dev: *mut SBP2Device) -> i32 {
    let mut retries: u8 = 5;
    loop {
        if ieee1394_send_management_orb(SBP2_LOGIN_REQUEST, dev) >= 0 {
            break;
        }
        retries -= 1;
        if retries == 0 {
            break;
        }
        DelayThread(200 * 1000);
    }

    if retries == 0 {
        return -1;
    }

    if ieee1394_initialize_fetch_agent(dev) < 0 {
        return -2;
    }

    scsi_connect(core::ptr::addr_of_mut!((*dev).scsi));

    0
}

/// `initSBP2Disk`: read the target's configuration ROM for the
/// management agent, timeout/ORB size and LUN.
unsafe fn init_sbp2_disk(dev: *mut SBP2Device) -> i32 {
    let mut management_agent_addr: *mut c_void = core::ptr::null_mut();
    let mut configuration_rom_offset: u32;
    let mut directory_size: u32;
    let mut leaf_data: u32 = 0;
    let mut unit_directory_offset: u32 = 0;
    let mut result: i32;

    // Note: iLinkReadCROM() reads the configuration ROM from 0x400 on,
    // in quadlet units.
    configuration_rom_offset = 5;

    result = iLinkReadCROM(dev_ref(dev, |d| d.node_id), configuration_rom_offset, 1, &mut leaf_data);
    if result < 0 {
        return result;
    }

    configuration_rom_offset += 1;

    directory_size = leaf_data >> 16;
    let mut i: u32 = 0;
    while i < directory_size {
        result = iLinkReadCROM(dev_ref(dev, |d| d.node_id), configuration_rom_offset, 1, &mut leaf_data);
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

    result = iLinkReadCROM(dev_ref(dev, |d| d.node_id), unit_directory_offset, 1, &mut leaf_data);
    if result < 0 {
        return result;
    }

    directory_size = leaf_data >> 16;
    i = 0;
    while i < directory_size {
        result = iLinkReadCROM(
            dev_ref(dev, |d| d.node_id),
            unit_directory_offset + 1 + i,
            1,
            &mut leaf_data,
        );
        if result < 0 {
            return result;
        }

        match leaf_data >> 24 {
            IEEE1394_CROM_CSR_OFFSET => {
                management_agent_addr = (leaf_data & 0x00FF_FFFF) as *mut c_void;
                (*dev).management_agent_low = management_agent_addr as u32 * 4 + 0xF000_0000;
                (*dev).management_agent_high = 0x0000_FFFF;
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

/// Field read through a raw device pointer (keeps the `static mut`
/// array access unchecked like upstream).
#[inline(always)]
unsafe fn dev_ref<T>(dev: *mut SBP2Device, f: impl FnOnce(&SBP2Device) -> T) -> T {
    f(&*dev)
}

/// `iLinkIntrCBHandlingThread`: on every bus reset, drop the connected
/// devices, rescan the bus and reconnect SBP-2 disks.
extern "C" fn i_link_intr_cb_handling_thread(_arg: *mut c_void) {
    unsafe {
        loop {
            WaitEventFlag(
                (*g()).sbp2_event_flag,
                BUS_RESET_COMPLETE,
                WEF_AND | WEF_CLEAR,
                core::ptr::null_mut(),
            );

            // Disconnect all currently connected nodes.
            let mut i = 0;
            while i < MAX_DEVICES {
                let dev = sbp2_dev(i);
                if (*dev).tr_context >= 0 {
                    scsi_disconnect(core::ptr::addr_of_mut!((*dev).scsi));

                    iLinkTrFree((*dev).tr_context);
                    (*dev).tr_context = -1;
                }
                i += 1;
            }

            let n_nodes = iLinkGetNodeCount();

            let mut target_device_id = 0usize;

            let mut i: i32 = 0;
            while i < n_nodes {
                if target_device_id >= MAX_DEVICES {
                    break;
                }

                // 16-bit node ID: bus number (upper 10 bits) + node ID.
                let node_id = iLinkFindUnit(i, 0x0609e, 0x010483);
                if node_id < 0 {
                    i += 1;
                    continue;
                }

                let dev = sbp2_dev(target_device_id);
                (*dev).initiator_node_id = iLinkGetLocalNodeID() as u16;
                (*dev).is_connected = 0;

                // Attempt a login into the device.
                (*dev).node_id = node_id as u16;
                let result = init_sbp2_disk(dev);
                if result < 0 {
                    i += 1;
                    continue;
                }

                (*dev).tr_context =
                    iLinkTrAlloc((*dev).node_id, iLinkGetNodeMaxSpeed((*dev).node_id) as u8);

                if (*dev).tr_context >= 0 {
                    (*dev).speed = iLinkGetNodeTrSpeed((*dev).tr_context) as u8;
                    (*dev).max_payload = payload_size((*dev).speed as usize) as u16;

                    if init_configure_sbp2_device(dev) >= 0 {
                        (*dev).is_connected = 1;
                        target_device_id += 1;
                    }
                }

                i += 1;
            }

            while target_device_id < MAX_DEVICES {
                (*sbp2_dev(target_device_id)).is_connected = 0;
                target_device_id += 1;
            }
        }
    }
}

/// `ieee1394_ResetFetchAgent`.
unsafe fn ieee1394_reset_fetch_agent(dev: *mut SBP2Device) {
    let mut dummy: u32 = 0;
    let result = iLinkTrWrite(
        dev_ref(dev, |d| d.tr_context),
        dev_ref(dev, |d| d.command_block_agent_high) as u16,
        dev_ref(dev, |d| d.command_block_agent_low) + 0x04,
        &mut dummy as *mut u32 as *mut c_void,
        4,
    );
    let _ = result;
}

/// `ieee1394_GetFetchAgentState`.
unsafe fn ieee1394_get_fetch_agent_state(dev: *mut SBP2Device) -> i32 {
    let mut fetch_agent_state: u32 = 0;
    let result = iLinkTrRead(
        dev_ref(dev, |d| d.tr_context),
        dev_ref(dev, |d| d.command_block_agent_high) as u16,
        dev_ref(dev, |d| d.command_block_agent_low),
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
unsafe fn ieee1394_initialize_fetch_agent(dev: *mut SBP2Device) -> i32 {
    let orb_size = dev_ref(dev, |d| d.orb_size) as u32;
    let dummy_orb = malloc((orb_size * 4) as i32);
    core::ptr::write_bytes(dummy_orb as *mut u8, 0, (orb_size * 4) as usize);

    ieee1394_reset_fetch_agent(dev);

    let mut address = Sbp2Pointer {
        high: 0,
        node_id: dev_ref(dev, |d| d.initiator_node_id),
        low: dummy_orb as u32,
    };

    let orb_ptr = dummy_orb as *mut Sbp2OrbPointer;
    (*orb_ptr).reserved = NULL_POINTER;
    (*orb_ptr).high = 0;
    (*orb_ptr).low = 0;
    // Upstream writes ((struct management_ORB *)dummy_ORB)->flags, at
    // offset 16 of the (under-sized) ORB buffer.
    *((dummy_orb as *mut u8).add(16) as *mut u32) = ORB_NOTIFY | orb_request_format(3);

    let mut retries = 0;
    let mut result;
    loop {
        result = iLinkTrWrite(
            dev_ref(dev, |d| d.tr_context),
            dev_ref(dev, |d| d.command_block_agent_high) as u16,
            dev_ref(dev, |d| d.command_block_agent_low) + 0x08,
            &mut address as *mut Sbp2Pointer as *mut c_void,
            8,
        );
        if result >= 0 {
            break;
        }
        ieee1394_reset_fetch_agent(dev);

        retries += 1;
        if retries > 3 {
            return -1;
        }
    }

    ieee1394_sync();
    ieee1394_get_fetch_agent_state(dev);

    free(dummy_orb);

    1
}

/// `ieee1394_SendManagementORB`.
unsafe fn ieee1394_send_management_orb(mode: i32, dev: *mut SBP2Device) -> i32 {
    let mut login_result = Sbp2LoginResponse {
        login_id: 0,
        length: 0,
        command_block_agent: Sbp2Pointer {
            high: 0,
            node_id: 0,
            low: 0,
        },
        reconnect_hold: 0,
    };
    let mut new_management_orb = ManagementOrb {
        function_data: [0; 4],
        flags: 0,
        length: 0,
        status_fifo: Sbp2Pointer {
            high: 0,
            node_id: 0,
            low: 0,
        },
    };

    core::ptr::write_bytes(status_fifo() as *mut u8, 0, core::mem::size_of::<Sbp2Status>());
    core::ptr::write_bytes(
        &mut login_result as *mut Sbp2LoginResponse as *mut u8,
        0,
        core::mem::size_of::<Sbp2LoginResponse>(),
    );
    core::ptr::write_bytes(
        &mut new_management_orb as *mut ManagementOrb as *mut u8,
        0,
        core::mem::size_of::<ManagementOrb>(),
    );

    new_management_orb.status_fifo.low = status_fifo() as u32;
    new_management_orb.flags = ORB_NOTIFY | orb_request_format(0) | management_orb_function(mode);

    match mode {
        SBP2_LOGIN_REQUEST => {
            new_management_orb.flags |= management_orb_reconnect(0)
                | management_orb_exclusive(1)
                | management_orb_lun(dev_ref(dev, |d| d.lun));
            // login.response.low = &login_result (second word of the
            // response pointer, function_data[3]).
            new_management_orb.function_data[3] = &mut login_result as *mut Sbp2LoginResponse as u32;
            new_management_orb.length = management_orb_response_length(
                core::mem::size_of::<Sbp2LoginResponse>() as u32,
            ) | management_orb_password_length(0);
        }
        _ => {}
    }

    let mut address = Sbp2Pointer {
        high: 0,
        node_id: dev_ref(dev, |d| d.initiator_node_id),
        low: &mut new_management_orb as *mut ManagementOrb as u32,
    };

    let mut result = iLinkTrWrite(
        dev_ref(dev, |d| d.tr_context),
        dev_ref(dev, |d| d.management_agent_high) as u16,
        dev_ref(dev, |d| d.management_agent_low),
        &mut address as *mut Sbp2Pointer as *mut c_void,
        8,
    );
    if result < 0 {
        return result;
    }

    result = ieee1394_sync_with_timeout(dev_ref(dev, |d| d.mgt_orb_timeout) as u32);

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
        if dev_ref(dev, |d| d.command_block_agent_low) < 0xF001_0000
            || (dev_ref(dev, |d| d.command_block_agent_high) & 0xFFFF) != 0x0000_FFFF
        {
            result = -1;
        }
    }

    result
}

/// `ieee1394_SendCommandBlockORB`.
unsafe fn ieee1394_send_command_block_orb(
    dev: *mut SBP2Device,
    first_cdb: *mut CommandDescriptorBlock,
) -> i32 {
    core::ptr::write_bytes(status_fifo() as *mut u8, 0, core::mem::size_of::<Sbp2Status>());

    let mut address = Sbp2Pointer {
        high: 0,
        node_id: dev_ref(dev, |d| d.initiator_node_id),
        low: first_cdb as u32,
    };

    let mut retries = 0;
    loop {
        let result = iLinkTrWrite(
            dev_ref(dev, |d| d.tr_context),
            dev_ref(dev, |d| d.command_block_agent_high) as u16,
            dev_ref(dev, |d| d.command_block_agent_low) + 0x08,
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

/// `sbp2_get_max_lun`.
extern "C" fn sbp2_get_max_lun(_scsi: *mut ScsiInterface) -> i32 {
    0
}

/// `sbp2_queue_cmd`: build and execute one command block ORB.
extern "C" fn sbp2_queue_cmd(
    scsi: *mut ScsiInterface,
    cmd: *const u8,
    cmd_len: u32,
    data: *mut u8,
    data_len: u32,
    data_wr: u32,
) -> i32 {
    unsafe {
        let dev = (*scsi).priv_ as *mut SBP2Device;
        let mut cdb = CommandDescriptorBlock {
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
            cdbs: [0; 16],
        };

        cdb.misc = ORB_NOTIFY
            | orb_request_format(0)
            | cdb_max_payload(dev_ref(dev, |d| d.max_payload) as u32)
            | cdb_speed(dev_ref(dev, |d| d.speed) as u32);
        // Upstream flips the direction ("flipped").
        cdb.misc |= if data_wr != 0 {
            cdb_direction(READ_TRANSACTION)
        } else {
            cdb_direction(WRITE_TRANSACTION)
        };
        if data_len > 0 {
            cdb.misc |= cdb_data_size(data_len);
        }

        cdb.data_descriptor.low = if data_wr != 0 {
            (*g()).write_buffer as u32
        } else {
            data as u32
        };
        cdb.data_descriptor.high = 0;
        cdb.data_descriptor.node_id = dev_ref(dev, |d| d.initiator_node_id);

        cdb.next_orb.high = 0;
        cdb.next_orb.low = 0;
        cdb.next_orb.reserved = NULL_POINTER;

        // Copy and byte-swap the SCSI command.
        let cdb_words = core::ptr::addr_of_mut!(cdb.cdbs[0]) as *mut u32;
        let mut i: u32 = 0;
        while i < cmd_len / 4 {
            *cdb_words.add(i as usize) = bswap32(*(cmd as *const u32).add(i as usize));
            i += 1;
        }

        if data_len > 0 && data_wr == 1 {
            // Byte-swap all data we write.
            let wb = (*g()).write_buffer as *mut u32;
            let mut i: u32 = 0;
            while i < data_len / 4 {
                *wb.add(i as usize) = bswap32(*(data as *const u32).add(i as usize));
                i += 1;
            }
        }

        ieee1394_send_command_block_orb(dev, &mut cdb);
        let mut ret = ieee1394_sync();

        if ret != 0 {
        } else if data_len > 0 && data_wr == 0 {
            // Byte-swap all data we read.
            let mut i: u32 = 0;
            while i < data_len / 4 {
                *(data as *mut u32).add(i as usize) =
                    bswap32(*(data as *const u32).add(i as usize));
                i += 1;
            }
        }

        ret
    }
}

/// `ProcessStatus`: interpret the status FIFO write.
unsafe fn process_status() -> i32 {
    let status_fifo_result = (*status_fifo()).status;
    let status = resp_sbp_status(status_fifo_result);
    let resp = resp_resp(status_fifo_result);
    let dead = resp_dead(status_fifo_result);
    let len = resp_len(status_fifo_result);
    let mut sense = (((*status_fifo()).data[0] as u32) >> 16) & 0xF;

    // Workaround for faulty firmwares: the sense code is 0 or was not
    // sent when it was supposed to be.
    if sense == 0 {
        sense = 1;
    }

    let result = if ((status == 0) || (status == 0x0B)) && (resp == 0) && dead == 0 && len == 1 {
        0
    } else {
        -(sense as i32)
    };

    let _ = (WRITE_REQ_INCOMING, READ_REQ_INCOMING, ERROR_TIME_OUT);

    result
}

/// `ieee1394_Sync_withTimeout`: poll the status FIFO (the alarm-based
/// version is commented out upstream).
unsafe fn ieee1394_sync_with_timeout(n500m_sec_units: u32) -> i32 {
    let mut i: u32 = 0;

    while resp_src((*status_fifo()).status) == 0 {
        if i > n500m_sec_units * 10000 {
            return -1;
        }
        DelayThread(50);
        i += 1;
    }

    process_status()
}

/// `ieee1394_Sync`: poll the status FIFO until the target responds.
unsafe fn ieee1394_sync() -> i32 {
    while resp_src((*status_fifo()).status) == 0 {
        DelayThread(50);
    }

    process_status()
}

/// `DeinitIEEE1394`.
unsafe fn deinit_ieee1394() {
    TerminateThread((*g()).intr_cb_thread_id);
    DeleteThread((*g()).intr_cb_thread_id);
    DeleteEventFlag((*g()).sbp2_event_flag);
}

// ---- SCSI layer ------------------------------------------------------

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

#[repr(C)]
struct ReadCapacity10Data {
    last_lba: [u8; 4],
    block_length: [u8; 4],
}

#[repr(C)]
struct ReadCapacity16Data {
    last_lba_msb: [u8; 4],
    last_lba_lsb: [u8; 4],
    block_length: [u8; 4],
    args: [u8; 4],
    reserved: [u8; 16],
}

/// `getBI32`.
fn get_bi32(buf: *const u8) -> u32 {
    unsafe {
        ((*buf.add(3)) as u32)
            | (((*buf.add(2)) as u32) << 8)
            | (((*buf.add(1)) as u32) << 16)
            | (((*buf.add(0)) as u32) << 24)
    }
}

#[inline(never)]
fn queue_cmd(
    scsi: *mut ScsiInterface,
    cmd: *const u8,
    cmd_len: u32,
    buffer: *mut u8,
    buf_size: u32,
    write: u32,
) -> i32 {
    unsafe {
        match (*scsi).queue_cmd {
            Some(f) => f(scsi, cmd, cmd_len, buffer, buf_size, write),
            None => -EIO,
        }
    }
}

#[inline(never)]
fn scsi_cmd(bd: *mut BlockDevice, cmd: u8, buffer: *mut c_void, buf_size: i32, cmd_size: i32) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut com_data = [0u8; 12];
        com_data[0] = cmd;
        com_data[4] = cmd_size as u8;
        queue_cmd(scsi, com_data.as_ptr(), 12, buffer as *mut u8, buf_size as u32, 0)
    }
}

#[inline(never)]
fn scsi_cmd_test_unit_ready(bd: *mut BlockDevice) -> i32 {
    scsi_cmd(bd, TEST_UNIT_READY, core::ptr::null_mut(), 0, 0)
}

#[inline(never)]
fn scsi_cmd_request_sense(bd: *mut BlockDevice, buffer: *mut c_void, size: i32) -> i32 {
    scsi_cmd(bd, REQUEST_SENSE, buffer, size, size)
}

#[inline(never)]
fn scsi_cmd_inquiry(bd: *mut BlockDevice, buffer: *mut c_void, size: i32) -> i32 {
    scsi_cmd(bd, INQUIRY, buffer, size, size)
}

#[inline(never)]
fn scsi_cmd_start_stop_unit(bd: *mut BlockDevice, param: u8) -> i32 {
    scsi_cmd(bd, START_STOP_UNIT, core::ptr::null_mut(), 0, param as i32)
}

#[inline(never)]
fn scsi_cmd_read_capacity10(bd: *mut BlockDevice, buffer: *mut c_void, buf_size: i32) -> i32 {
    scsi_cmd(bd, READ_CAPACITY_10, buffer, buf_size, 0)
}

#[inline(never)]
fn scsi_cmd_read_capacity16(bd: *mut BlockDevice, buffer: *mut c_void, buf_size: i32) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut com_data = [0u8; 16];
        com_data[0] = SERVICE_ACTION_IN;
        com_data[1] = 0x10;
        com_data[13] = buf_size as u8;
        queue_cmd(scsi, com_data.as_ptr(), 16, buffer as *mut u8, buf_size as u32, 0)
    }
}

#[inline(never)]
fn scsi_cmd_rw_sector(
    bd: *mut BlockDevice,
    lba: u64,
    buffer: *const c_void,
    sector_count: u16,
    write: u32,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let total = (*bd).sector_size.wrapping_mul(sector_count as u32);
        if lba <= 0xFFFF_FFFF {
            let mut com_data = [0u8; 12];
            com_data[0] = if write != 0 { WRITE_10 } else { READ_10 };
            com_data[2] = ((lba >> 24) & 0xFF) as u8;
            com_data[3] = ((lba >> 16) & 0xFF) as u8;
            com_data[4] = ((lba >> 8) & 0xFF) as u8;
            com_data[5] = (lba & 0xFF) as u8;
            com_data[7] = ((sector_count >> 8) & 0xFF) as u8;
            com_data[8] = (sector_count & 0xFF) as u8;
            queue_cmd(scsi, com_data.as_ptr(), 12, buffer as *mut u8, total, write)
        } else {
            let mut com_data = [0u8; 16];
            com_data[0] = if write != 0 { WRITE_16 } else { READ_16 };
            com_data[2] = ((lba >> 56) & 0xFF) as u8;
            com_data[3] = ((lba >> 48) & 0xFF) as u8;
            com_data[4] = ((lba >> 40) & 0xFF) as u8;
            com_data[5] = ((lba >> 32) & 0xFF) as u8;
            com_data[6] = ((lba >> 24) & 0xFF) as u8;
            com_data[7] = ((lba >> 16) & 0xFF) as u8;
            com_data[8] = ((lba >> 8) & 0xFF) as u8;
            com_data[9] = (lba & 0xFF) as u8;
            com_data[10] = (((sector_count as u32) >> 24) & 0xFF) as u8;
            com_data[11] = (((sector_count as u32) >> 16) & 0xFF) as u8;
            com_data[12] = (((sector_count as u32) >> 8) & 0xFF) as u8;
            com_data[13] = ((sector_count as u32) & 0xFF) as u8;
            queue_cmd(scsi, com_data.as_ptr(), 16, buffer as *mut u8, total, write)
        }
    }
}

/// `scsi_warmup`: INQUIRY, TEST UNIT READY (with REQUEST SENSE), READ
/// CAPACITY 10 (and 16 when the LBA count is saturated).
#[inline(never)]
fn scsi_warmup(bd: *mut BlockDevice) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut stat = match (*scsi).get_max_lun {
            Some(f) => f(scsi),
            None => -1,
        };

        let mut id = InquiryData {
            peripheral_device_type: 0,
            removable_media: 0,
            iso_ecma_ansi: 0,
            response_data_format: 0,
            additional_length: 0,
            res: [0; 3],
            vendor: [0; 8],
            product: [0; 16],
            revision: [0; 4],
        };
        stat = scsi_cmd_inquiry(
            bd,
            core::ptr::addr_of_mut!(id) as *mut c_void,
            core::mem::size_of::<InquiryData>() as i32,
        );
        if stat < 0 {
            return -1;
        }

        loop {
            stat = scsi_cmd_test_unit_ready(bd);
            if stat == 0 {
                break;
            }
            let mut sd = SenseData {
                error_code: 0,
                res1: 0,
                sense_key: 0,
                information: [0; 4],
                add_sense_len: 0,
                res3: [0; 4],
                add_sense_code: 0,
                add_sense_qual: 0,
                res4: [0; 4],
            };
            stat = scsi_cmd_request_sense(
                bd,
                core::ptr::addr_of_mut!(sd) as *mut c_void,
                core::mem::size_of::<SenseData>() as i32,
            );
            if sd.error_code == 0x70 && sd.sense_key != 0x00 {
                if sd.sense_key == 0x02 && sd.add_sense_code == 0x04 && sd.add_sense_qual == 0x02 {
                    if scsi_cmd_start_stop_unit(bd, 1) != 0 {
                        return -1;
                    }
                }
            }
        }

        let mut rc10d = ReadCapacity10Data {
            last_lba: [0; 4],
            block_length: [0; 4],
        };
        if scsi_cmd_read_capacity10(
            bd,
            core::ptr::addr_of_mut!(rc10d) as *mut c_void,
            core::mem::size_of::<ReadCapacity10Data>() as i32,
        ) != 0
        {
            return -1;
        }

        (*bd).sector_count = get_bi32(rc10d.last_lba.as_ptr()) as u64;
        (*bd).sector_size = get_bi32(rc10d.block_length.as_ptr());
        (*bd).sector_offset = 0;

        if (*bd).sector_count == 0xFFFF_FFFF {
            let mut rc16d = ReadCapacity16Data {
                last_lba_msb: [0; 4],
                last_lba_lsb: [0; 4],
                block_length: [0; 4],
                args: [0; 4],
                reserved: [0; 16],
            };
            if scsi_cmd_read_capacity16(
                bd,
                core::ptr::addr_of_mut!(rc16d) as *mut c_void,
                core::mem::size_of::<ReadCapacity16Data>() as i32,
            ) == 0
            {
                (*bd).sector_count = ((get_bi32(rc16d.last_lba_msb.as_ptr()) as u64) << 32)
                    | (get_bi32(rc16d.last_lba_lsb.as_ptr()) as u64);
                (*bd).sector_size = get_bi32(rc16d.block_length.as_ptr());
                (*bd).sector_offset = 0;
            }
        }
        let _ = stat;
    }
    0
}

/// `scsi_read`.
#[inline(never)]
extern "C" fn scsi_read(
    bd: *mut BlockDevice,
    sector_in: u64,
    buffer_in: *mut c_void,
    count: u16,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut remaining = count;
        let mut sector = sector_in;
        let mut buffer = buffer_in as *mut u8;
        while remaining > 0 {
            let sc = if remaining > (*scsi).max_sectors as u16 {
                (*scsi).max_sectors as u16
            } else {
                remaining
            };
            let mut retries = SCSI_MAX_RETRIES;
            while retries > 0 {
                if scsi_cmd_rw_sector(bd, sector, buffer as *const c_void, sc, 0) == 0 {
                    break;
                }
                retries -= 1;
            }
            if retries == 0 {
                return -EIO;
            }
            remaining -= sc;
            sector += sc as u64;
            buffer = buffer.add((sc as u32 * (*bd).sector_size) as usize);
        }
    }
    count as i32
}

/// `scsi_write`.
#[inline(never)]
extern "C" fn scsi_write(
    bd: *mut BlockDevice,
    sector_in: u64,
    buffer_in: *const c_void,
    count: u16,
) -> i32 {
    unsafe {
        let scsi = (*bd).priv_ as *mut ScsiInterface;
        let mut remaining = count;
        let mut sector = sector_in;
        let mut buffer = buffer_in as *const u8;
        while remaining > 0 {
            let sc = if remaining > (*scsi).max_sectors as u16 {
                (*scsi).max_sectors as u16
            } else {
                remaining
            };
            let mut retries = SCSI_MAX_RETRIES;
            while retries > 0 {
                if scsi_cmd_rw_sector(bd, sector, buffer as *const c_void, sc, 1) == 0 {
                    break;
                }
                retries -= 1;
            }
            if retries == 0 {
                return -EIO;
            }
            remaining -= sc;
            sector += sc as u64;
            buffer = buffer.add((sc as u32 * (*bd).sector_size) as usize);
        }
    }
    count as i32
}

/// `scsi_flush` (dummy upstream).
extern "C" fn scsi_flush(_bd: *mut BlockDevice) {}

/// `scsi_stop`.
extern "C" fn scsi_stop(bd: *mut BlockDevice) -> i32 {
    scsi_cmd_start_stop_unit(bd, 0)
}

/// `scsi_connect`: register the block device with BDM.
#[inline(never)]
fn scsi_connect(scsi: *mut ScsiInterface) {
    unsafe {
        let mut i = 0;
        while i < NUM_DEVICES {
            let bd = scsi_bd(i);
            if (*bd).priv_.is_null() {
                (*bd).priv_ = scsi as *mut c_void;
                (*bd).name = (*scsi).name;
                (*bd).path = b"ilink\0".as_ptr();
                (*bd).dev_nr = (*scsi).dev_nr;
                scsi_warmup(bd);
                bdm_connect_bd(bd);
                break;
            }
            i += 1;
        }
    }
}

/// `scsi_disconnect`.
#[inline(never)]
fn scsi_disconnect(scsi: *mut ScsiInterface) {
    unsafe {
        let mut i = 0;
        while i < NUM_DEVICES {
            let bd = scsi_bd(i);
            if (*bd).priv_ == scsi as *mut c_void {
                bdm_disconnect_bd(bd);
                (*bd).priv_ = core::ptr::null_mut();
                break;
            }
            i += 1;
        }
    }
}

/// `scsi_init`: set up the block device operation tables.
#[inline(never)]
fn scsi_init() -> i32 {
    unsafe {
        let mut i = 0;
        while i < NUM_DEVICES {
            let bd = scsi_bd(i);
            (*bd).par_nr = 0;
            (*bd).par_id = 0x00;
            (*bd).priv_ = core::ptr::null_mut();
            (*bd).read = Some(scsi_read);
            (*bd).write = Some(scsi_write);
            (*bd).flush = Some(scsi_flush);
            (*bd).stop = Some(scsi_stop);
            i += 1;
        }
    }
    0
}

// ---- entry point -----------------------------------------------------

/// Module entry (upstream `_start`): initialise SCSI, then the IEEE 1394
/// disk driver. No export table upstream.
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut *mut u8) -> i32 {
    if scsi_init() != 0 {
        return MODULE_NO_RESIDENT_END;
    }
    unsafe {
        init_ieee1394_disk_driver();
    }
    MODULE_RESIDENT_END
}

/// `iLink_CB_BUS_RESET` (iLinkman.h value, used for the callback reason).
const I_LINK_CB_BUS_RESET: i32 = 0x08;

const _: () = assert!(core::mem::size_of::<Sbp2Status>() == 32);
const _: () = assert!(core::mem::size_of::<Sbp2Pointer>() == 8);
const _: () = assert!(core::mem::size_of::<ManagementOrb>() == 32);
const _: () = assert!(core::mem::size_of::<InquiryData>() == 36);
const _: () = assert!(core::mem::size_of::<ReadCapacity10Data>() == 8);
const _: () = assert!(core::mem::size_of::<ReadCapacity16Data>() == 32);
