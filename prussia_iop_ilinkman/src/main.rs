//! `iLinkman` IOP module (ps2sdk `iop/iLink/iLinkman` port,
//! `iLINK_HW_Manager` 0.98): the IEEE 1394 (i.Link) hardware manager of
//! the PS2. It owns the i.Link controller register window
//! (`0xBF808400`), the three DMA channels wired to it (DMAC 13-15) and
//! the PHY, services incoming requests and responses through the UBUF
//! FIFO, sends quadlet transactions through the UBUF and block
//! transactions through the PHTs, and maintains the bus configuration
//! ROM. It exports the `iLink*` transaction/PHY/CROM API as the
//! `iLinkman` library v1.1.
//!
//! Transliteration of `iLink.c`, `iLink_internal.c`, `iLink_PHY.c`,
//! `iLink_DMA.c`, `iLink_intr.c`, `iLink_TxRx.c` and `iLink_crom.c`
//! (AFL 2.0, ps2dev; programmer SP193). There is no i.Link hardware in
//! this environment: evidence is build + PCSX2 load (`modres`), not
//! runtime behaviour.
//!
//! Deviations: `memset`/`memcpy`/`strtoul` from sysclib are replaced by
//! `core::ptr` intrinsics and a local hexadecimal parser; the `ROMVER`
//! buffer is zero-initialised instead of left uninitialised on a failed
//! open; `ModuleInfo_t` flags are not available from the Prussia IOP
//! runtime; register and FIFO accesses go through
//! `read_volatile`/`write_volatile` helpers; `DEBUG_PRINTF`
//! diagnostics are omitted. Everything else (register sequences,
//! interrupt masks, transaction headers, retry counts, error codes and
//! the configuration ROM layout) follows upstream.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;

use prussia_iop_kernel::eventflag::IopEvent;
use prussia_iop_kernel::imports::{
    io_close, io_open, io_read, AllocSysMemory, CancelAlarm, ClearEventFlag, CpuResumeIntr,
    CpuSuspendIntr, CreateEventFlag, CreateSema, CreateThread, DelayThread, DeleteEventFlag,
    DeleteSema, DeleteThread, EnableIntr, FreeSysMemory, RegisterIntrHandler,
    RegisterLibraryEntries, ReleaseIntrHandler, ReleaseLibraryEntries, SetAlarm, SetEventFlag,
    SignalSema, StartThread, SysClock, TerminateThread, WaitEventFlag, WaitSema,
};

// The iop intrman `DisableIntr` takes the irq and an output pointer for
// the previous mask state (intrman.h); prussia_iop_kernel's wrapper
// exposes only the irq, so declare the upstream-accurate shape here.
extern "C" {
    fn DisableIntr(irq: i32, res: *mut i32) -> i32;
}
use prussia_iop_rt::imports::{
    sceDisableDMAChannel, sceEnableDMAChannel, IrxExportTable,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

use prussia_iop_rt::imports::{printf, sceCdRI, sceCdRM};

irx_id!("iLINK_HW_Manager", 0x00, 0x98);

// ---- iLink register window --------------------------------------------

/// `ILINK_REGISTER_BASE`.
const ILINK_BASE: u32 = 0xBF80_8400;

/// `ILINK_DMAC_REGISTER_BASE` (DMAC channels 13-15).
const ILINK_DMAC_BASE: u32 = 0xBF80_1580;
/// `ILINK_DMAC_DMAR_CTRL_BASE`.
const ILINK_DMAR_BASE: u32 = 0xBF80_15DC;

// Register offsets inside `struct ILINKMemMap`.
const REG_NODEID: u32 = 0x00;
const REG_CYCLE_TIME: u32 = 0x04;
const REG_CTRL0: u32 = 0x08;
const REG_CTRL1: u32 = 0x0C;
const REG_CTRL2: u32 = 0x10;
const REG_PHY_ACCESS: u32 = 0x14;
const REG_UNKNOWN18: u32 = 0x18;
const REG_UNKNOWN1C: u32 = 0x1C;
const REG_INTR0: u32 = 0x20;
const REG_INTR0_MASK: u32 = 0x24;
const REG_INTR1: u32 = 0x28;
const REG_INTR1_MASK: u32 = 0x2C;
const REG_INTR2: u32 = 0x30;
const REG_INTR2_MASK: u32 = 0x34;
const REG_DMAR: u32 = 0x38;
const REG_ACK_STATUS: u32 = 0x3C;
const REG_UBUF_TX_NEXT: u32 = 0x40;
const REG_UBUF_TX_LAST: u32 = 0x44;
const REG_UBUF_TX_CLEAR: u32 = 0x48;
const REG_UBUF_RX_CLEAR: u32 = 0x4C;
const REG_UBUF_RX: u32 = 0x50;
const REG_UBUF_RX_LEVEL: u32 = 0x54;
const REG_UNKNOWN70: u32 = 0x70;
const REG_UNKNOWN74: u32 = 0x74;
const REG_UNKNOWN78: u32 = 0x78;
const REG_UNKNOWN7C: u32 = 0x7C;
const REG_PHT_CTRL_ST_R0: u32 = 0x80;
const REG_PHT_SPLIT_TO_R0: u32 = 0x84;
const REG_PHT_REQRESHDR0_R0: u32 = 0x88;
const REG_PHT_REQRESHDR1_R0: u32 = 0x8C;
const REG_PHT_REQRESHDR2_R0: u32 = 0x90;
const REG_STRXNIDSEL0_R0: u32 = 0x94;
const REG_STRXNIDSEL1_R0: u32 = 0x98;
const REG_STRXHDR_R0: u32 = 0x9C;
const REG_STTXHDR_R0: u32 = 0xA0;
const REG_DTRANSCTRL0: u32 = 0xA4;
const REG_CIPHDRTX0_R0: u32 = 0xA8;
const REG_CIPHDRTX1_R0: u32 = 0xAC;
const REG_STTXTIMESTAMPOFFS_R0: u32 = 0xB4;
const REG_DMACTRLSR0: u32 = 0xB8;
const REG_DMATRANSTRSH0: u32 = 0xBC;
const REG_DBUFFIFO_LVLR0: u32 = 0xC0;
const REG_DBUFTXDATAR0: u32 = 0xC4;
const REG_DBUFRXDATAR0: u32 = 0xC8;
const REG_PHT_CTRL_ST_R1: u32 = 0x100;
const REG_PHT_SPLIT_TO_R1: u32 = 0x104;
const REG_PHT_REQRESHDR0_R1: u32 = 0x108;
const REG_PHT_REQRESHDR1_R1: u32 = 0x10C;
const REG_PHT_REQRESHDR2_R1: u32 = 0x110;
const REG_STRXNIDSEL0_R1: u32 = 0x114;
const REG_STRXNIDSEL1_R1: u32 = 0x118;
const REG_STRXHDR_R1: u32 = 0x11C;
const REG_STTXHDR_R1: u32 = 0x120;
const REG_DTRANSCTRL1: u32 = 0x124;
const REG_CIPHDRTX0_R1: u32 = 0x128;
const REG_CIPHDRTX1_R1: u32 = 0x12C;
const REG_STTXTIMESTAMPOFFS_R1: u32 = 0x134;
const REG_DMACTRLSR1: u32 = 0x138;
const REG_DMATRANSTRSH1: u32 = 0x13C;
const REG_DBUFFIFO_LVLR1: u32 = 0x140;
const REG_DBUFTXDATAR1: u32 = 0x144;
const REG_DBUFRXDATAR1: u32 = 0x148;

/// Volatile 32-bit register read.
#[inline(always)]
unsafe fn rd(offset: u32) -> u32 {
    core::ptr::read_volatile((ILINK_BASE + offset) as *const u32)
}

/// Volatile 32-bit register write.
#[inline(always)]
unsafe fn wr(offset: u32, value: u32) {
    core::ptr::write_volatile((ILINK_BASE + offset) as *mut u32, value);
}

/// Address of a DMAC channel register block (`iLinkDMACRegs[i].field`).
#[inline(always)]
fn dmac_reg(channel: u32, offset: u32) -> *mut u32 {
    (ILINK_DMAC_BASE + channel * 0x20 + offset) as *mut u32
}

const DMAC_MADR: u32 = 0x00;
const DMAC_DLEN: u32 = 0x04;
const DMAC_SLICE: u32 = 0x08;
const DMAC_CHCR: u32 = 0x0C;
const DMAC_DMAR_READ_START: u32 = 0x10;
const DMAC_DMAR_READ_END: u32 = 0x14;

/// `DMAC_CHCR_AR` automatic response.
const DMAC_CHCR_AR: u32 = 1 << 31;
/// `DMAC_CHCR_TR` transfer request.
const DMAC_CHCR_TR: u32 = 1 << 24;
/// `DMAC_CHCR_CO` continuous.
const DMAC_CHCR_CO: u32 = 1 << 9;

/// `IOP_DMAC_FDMA0` / `_FDMA1` / `_FDMA2` (DMAC channels 13-15).
const IOP_DMAC_FDMA0: u32 = 13;
const IOP_DMAC_FDMA1: u32 = 14;
const IOP_DMAC_FDMA2: u32 = 15;

/// `IOP_IRQ_ILINK` (intrman IRQ 24).
const IOP_IRQ_ILINK: i32 = 24;

// ---- INTR0 bits -------------------------------------------------------

const INTR0_DRFR: u32 = 0x0000_0001;
const INTR0_DRFO: u32 = 0x0000_0002;
const INTR0_TxStk: u32 = 0x0000_0040;
const INTR0_FmtE: u32 = 0x0000_0080;
const INTR0_UResp: u32 = 0x0000_0100;
const INTR0_PBCntR: u32 = 0x0000_0200;
const INTR0_STO: u32 = 0x0000_0400;
const INTR0_RetEx: u32 = 0x0000_0800;
const INTR0_InvAck: u32 = 0x0000_1000;
const INTR0_AckMiss: u32 = 0x0000_2000;
const INTR0_AckRcvd: u32 = 0x0000_4000;
const INTR0_CycArbFl: u32 = 0x0000_8000;
const INTR0_CycLost: u32 = 0x0001_0000;
const INTR0_CycSt: u32 = 0x0008_0000;
const INTR0_CycTL: u32 = 0x0020_0000;
const INTR0_URx: u32 = 0x0040_0000;
const INTR0_SubActGap: u32 = 0x0080_0000;
const INTR0_TCErr: u32 = 0x0100_0000;
const INTR0_HdrErr: u32 = 0x0200_0000;
const INTR0_SntBsyAck: u32 = 0x0400_0000;
const INTR0_CmdRst: u32 = 0x0800_0000;
const INTR0_ArbRstGap: u32 = 0x1000_0000;
const INTR0_PhyRst: u32 = 0x2000_0000;
const INTR0_PhyRRx: u32 = 0x4000_0000;
const INTR0_PhyInt: u32 = 0x8000_0000;

const INTR1_DTFO: u32 = 0x0000_0001;
const INTR1_UTD: u32 = 0x0000_0002;

// ---- CTRL0/CTRL2 bits -------------------------------------------------

const CTRL0_URcvM: u32 = 0x0000_0010;
const CTRL0_RSP0: u32 = 0x0000_0020;
const fn ctrl0_ret_lim(x: u32) -> u32 {
    x << 12
}
const CTRL0_LooseTightIso: u32 = 0x0001_0000;
const CTRL0_STardy: u32 = 0x0002_0000;
const CTRL0_BRDE: u32 = 0x0004_0000;
const CTRL0_Root: u32 = 0x0008_0000;
const CTRL0_ExtCyc: u32 = 0x0010_0000;
const CTRL0_CycTmrEn: u32 = 0x0020_0000;
const CTRL0_CMstr: u32 = 0x0040_0000;
const CTRL0_BusIDRst: u32 = 0x0080_0000;
const CTRL0_RxRst: u32 = 0x0100_0000;
const CTRL0_TxRst: u32 = 0x0200_0000;
const CTRL0_RxEn: u32 = 0x0400_0000;
const CTRL0_TxEn: u32 = 0x0800_0000;
const fn ctrl0_del_im(x: u32) -> u32 {
    x << 28
}
const CTRL0_SIDF: u32 = 0x4000_0000;
const CTRL0_RcvSelfID: u32 = 0x8000_0000;

const CTRL2_LPSRst: u32 = 0x0000_0001;
const CTRL2_LPSEn: u32 = 0x0000_0002;
const CTRL2_SRst: u32 = 0x0000_0004;
const CTRL2_SOK: u32 = 0x0000_0008;

// ---- DMA/PHT bits -----------------------------------------------------

const fn dma_ctrl_sr_dwidth(x: u32) -> u32 {
    x << 17
}
const DMA_CTRL_SR_DEn: u32 = 0x080000;
const DMA_CTRL_SR_RActl: u32 = 0x010000;
const DMA_CTRL_SR_LFirst: u32 = 0x100000;

const PHT_CTRL_ST_PRBR: u32 = 0x0000_0200;
const PHT_CTRL_ST_PStk: u32 = 0x0000_0400;
const PHT_CTRL_ST_EnDMAS: u32 = 0x0000_1000;
const PHT_CTRL_ST_EBCNT: u32 = 0x0000_8000;
const PHT_CTRL_ST_EWREQ: u32 = 0x0001_0000;
const PHT_CTRL_ST_ERREQ: u32 = 0x0002_0000;
const PHT_CTRL_ST_EPCNT: u32 = 0x0010_0000;
const PHT_CTRL_ST_PHTRst: u32 = 0x0020_0000;
const PHT_CTRL_ST_IHdr: u32 = 0x0040_0000;
const PHT_CTRL_ST_EHdr: u32 = 0x0200_0000;

const DBUF_FIFO_RESET_TX: u32 = 0x0000_8000;
const DBUF_FIFO_RESET_RX: u32 = 0x8000_0000;

// ---- PHY --------------------------------------------------------------

const PHY_CONFIG_PACKET: u32 = 0xE0;
const PHY_SELF_ID_PACKET: u32 = 0xE1;

const fn phy_config_gap_cnt(x: u32) -> u32 {
    (x >> 16) & 0x3F
}
const fn phy_config_t(x: u32) -> u32 {
    (x >> 22) & 0x01
}
const fn phy_config_r(x: u32) -> u32 {
    (x >> 23) & 0x01
}
const fn phy_config_root_id(x: u32) -> u32 {
    (x >> 24) & 0x3F
}

const fn self_id_signature(x: u32) -> u32 {
    (x >> 30) & 0x03
}
const fn self_id_nodeid(x: u32) -> u32 {
    (x >> 24) & 0x3F
}
const fn self_id_l(x: u32) -> u32 {
    (x >> 22) & 0x01
}
const fn self_id_gap_cnt(x: u32) -> u32 {
    (x >> 16) & 0x3F
}
const fn self_id_speed(x: u32) -> u32 {
    (x >> 14) & 0x03
}
const fn self_id_power(x: u32) -> u32 {
    (x >> 8) & 0x07
}
const fn self_id_m(x: u32) -> u32 {
    x & 0x01
}

const REG01_IBR: u8 = 0x40;
const REG01_RHB: u8 = 0x80;
const REG04_LCTRL: u8 = 0x80;
const REG05_ISBR: u8 = 0x40;
const REG05_EN_ACCL: u8 = 0x02;
const REG05_EN_MULTI: u8 = 0x01;

/// `RdPhy`.
const RD_PHY: u32 = 0x8000_0000;
/// `WrPhy`.
const WR_PHY: u32 = 0x4000_0000;

// ---- event flag bits --------------------------------------------------

const ILINK_EVENT_INTERRUPT: u32 = 0x0000_0001;
const ILINK_EVENT_BUS_READY: u32 = 0x0000_0002;
const ILINK_EVENT_GOT_SELFIDS: u32 = 0x0000_0004;
const ILINK_EVENT_DATA_SENT: u32 = 0x0000_0008;
const ILINK_EVENT_DATA_RECEIVED: u32 = 0x0000_0010;
const ILINK_EVENT_DMA_TRANS_END: u32 = 0x0000_0020;
const ILINK_EVENT_BUS_RESET: u32 = 0x0000_0040;
const ILINK_EVENT_URX: u32 = 0x0000_0080;
const ILINK_EVENT_ERROR: u32 = 0x8000_0000;

// ---- IEEE 1394 transaction codes --------------------------------------

const TCODE_WRITEQ: u8 = 0;
const TCODE_WRITEB: u8 = 1;
const TCODE_WRITE_RESPONSE: u8 = 2;
const TCODE_READQ: u8 = 4;
const TCODE_READB: u8 = 5;
const TCODE_READQ_RESPONSE: u8 = 6;
const TCODE_READB_RESPONSE: u8 = 7;

// ---- iLinkman public bits --------------------------------------------

const ILINK_NODE_IRMC: u32 = 0x10;
const ILINK_NODE_CMC: u32 = 0x08;
const ILINK_NODE_ISC: u32 = 0x04;
const ILINK_NODE_BMC: u32 = 0x02;
const ILINK_NODE_PMC: u32 = 0x01;

const ILINK_CB_WRITE_REQUEST: u32 = 0x01;
const ILINK_CB_READ_REQUEST: u32 = 0x02;
const ILINK_CB_LOCK_REQUEST: u32 = 0x04;
const ILINK_CB_BUS_RESET: u32 = 0x08;

const S100: u8 = 0;
const S200: u8 = 1;
const S400: u8 = 2;

// ---- kernel constants -------------------------------------------------

/// `WEF_AND` (wait for all bits).
const WEF_AND: i32 = 0;
/// `WEF_OR` (wait for any bit).
const WEF_OR: i32 = 1;
/// `EA_MULTI`.
const EA_MULTI: u32 = 2;
/// `TH_C`.
const TH_C: u32 = 0x0200_0000;
/// `IOP_MUTEX_UNLOCKED`.
const IOP_MUTEX_UNLOCKED: i32 = 1;
/// `O_RDONLY`.
const O_RDONLY: i32 = 1;
/// `ALLOC_FIRST`.
const ALLOC_FIRST: i32 = 0;

// ---- CROM keys --------------------------------------------------------

const IEEE1394_CROM_DESC: u32 = 0x01;
const IEEE1394_CROM_VENDOR: u32 = 0x03;
const IEEE1394_CROM_NODE_CAPS: u32 = 0x0C;
const IEEE1394_CROM_EUI64: u32 = 0x0D;
const IEEE1394_CROM_UNIT: u32 = 0x11;
const IEEE1394_CROM_UNIT_SPEC: u32 = 0x12;
const IEEE1394_CROM_UNIT_SW_VERSION: u32 = 0x13;
const IEEE1394_CROM_MODEL: u32 = 0x17;
const IEEE1394_CROM_MODEL_ID: u32 = 0x81;
const IEEE1394_CROM_NODE_UID: u32 = 0x8D;
const IEEE1394_CROM_MODULE_VENDOR_ID: u32 = 0xC3;
const IEEE1394_CROM_UNIT_DIRECTORY: u32 = 0xD1;

// ---- wire/layout structures ------------------------------------------

/// `struct ieee1394_TrPacketHdr`.
#[repr(C)]
struct TrPacketHdr {
    header: u32,
    offset_high: u32,
    offset_low: u32,
    misc: u32,
}

/// `struct ieee1394_TrResponsePacketHdr`.
#[repr(C)]
struct TrResponsePacketHdr {
    header: u32,
    header2: u32,
    reserved: u32,
    last_field: u32,
}

/// `struct TransactionContextData`.
#[derive(Clone, Copy)]
#[repr(C)]
struct TransactionContextData {
    generation_number: i32,
    node_id: u16,
    is_connected: u8,
    speed: u8,
}

const EMPTY_CONTEXT: TransactionContextData = TransactionContextData {
    generation_number: 0,
    node_id: 0,
    is_connected: 0,
    speed: 0,
};

/// `MAX_CONCURRENT_TRANSACTIONS`.
const MAX_CONCURRENT_TRANSACTIONS: usize = 10;

// Configuration ROM structures (`iLink_CROM.h`).
#[repr(C)]
struct BusInformationBlockHeader {
    rom_crc_value: u16,
    crc_length: u8,
    bus_info_length: u8,
}

#[repr(C)]
struct BusInformationBlock {
    bus_name: u32,
    misc: u8,
    max_rec: u8,
    cyc_clk_acc: u8,
    capabilities: u8,
    hardware_id: u32,
    chip_id_low: u32,
}

#[repr(C)]
struct DirectoryHeader {
    crc16: u16,
    directory_length: u16,
}

#[repr(C)]
struct RootDirectory {
    vendor_id: u32,
    module_vendor_id_textual_descriptor_offset: u32,
    node_capabilities: u32,
    node_unique_id_offset: u32,
    module_vendor_id_offset: u32,
}

#[repr(C)]
struct ModuleVendorIdTextualDescriptor {
    specifier_id: u32,
    language_id: u32,
    vendor_name: u32,
}

#[repr(C)]
struct ModuleVendorId {
    textual_descriptor: u32,
}

#[repr(C)]
struct ModelIdTextualDescriptor {
    specifier_id: u32,
    language_id: u32,
    model_name: [u8; 12],
}

#[repr(C)]
struct NodeUniqueId {
    hardware_id: u32,
    chip_id_low: u32,
}

// ---- globals ----------------------------------------------------------

/// Transaction callback (`void (*)(int reason, unsigned int offset,
/// unsigned int size)`).
type TrCallback = unsafe extern "C" fn(i32, u32, u32);

static EVENT_FLAG_DATA: IopEvent = IopEvent {
    attr: EA_MULTI,
    option: 0,
    bits: 0,
};

/// S100/S200/S400 code table (`speeds`).
static SPEEDS: [u8; 3] = [0, 2, 4];

/// All mutable module state (the file-scope variables of the upstream
/// driver), kept in one BSS object reached through [`st`]: the `srxfixup`
/// IRX1 conversion requires every `R_MIPS_HI16` to be immediately followed
/// by its `R_MIPS_LO16`, so each static's address must be materialised in
/// exactly one small function instead of being scheduled across callers.
struct State {
    console_guid: u64,
    console_model_name: [u8; 32],
    local_node_id: u16,
    generation_number: i32,
    n_nodes: i32,
    node_capabilities: i32,
    intr_event_flag: i32,
    ubuf_tx_sema: i32,
    ubuf_thread_id: i32,
    callback_function: Option<TrCallback>,
    transaction_contexts: [TransactionContextData; MAX_CONCURRENT_TRANSACTIONS],
    configuration_rom: *mut u32,
    configuration_rom_size: u32,
    target_buffer: *mut u32,
    node_data: [u32; 63],
    local_cached_intr0_register: u32,
    is_bus_root: u8,
    extra_crom_units: [*mut c_void; 16],
    extra_crom_units_size: [u32; 16],
    n_extra_crom_units: u32,
    link_speed: u8,
    cycle_clk_acc: u8,
    max_rec: u8,
}

const STATE_INIT: State = State {
    console_guid: 0,
    console_model_name: [0; 32],
    local_node_id: 0,
    generation_number: 0,
    n_nodes: 0,
    node_capabilities: 0,
    intr_event_flag: 0,
    ubuf_tx_sema: 0,
    ubuf_thread_id: 0,
    callback_function: None,
    transaction_contexts: [EMPTY_CONTEXT; MAX_CONCURRENT_TRANSACTIONS],
    configuration_rom: core::ptr::null_mut(),
    configuration_rom_size: 0,
    target_buffer: core::ptr::null_mut(),
    node_data: [0; 63],
    local_cached_intr0_register: 0,
    is_bus_root: 1,
    extra_crom_units: [core::ptr::null_mut(); 16],
    extra_crom_units_size: [0; 16],
    n_extra_crom_units: 0,
    link_speed: 0,
    cycle_clk_acc: 0,
    max_rec: 0,
};

static mut STATE: State = STATE_INIT;

/// Address of the module state (the only HI16/LO16 pair for the state).
#[inline(never)]
fn st() -> *mut State {
    core::hint::black_box(unsafe { core::ptr::addr_of_mut!(STATE) })
}

/// Transaction context slot (raw pointer so out-of-range IDs behave like
/// upstream instead of panicking).
#[inline(always)]
unsafe fn ctx(index: usize) -> *mut TransactionContextData {
    core::ptr::addr_of_mut!((*st()).transaction_contexts[0]).add(index)
}

/// `NodeData` slot (raw pointer: upstream overflows on too many SELF-IDs).
#[inline(always)]
unsafe fn node_data(index: usize) -> *mut u32 {
    core::ptr::addr_of_mut!((*st()).node_data[0]).add(index)
}

#[inline(always)]
unsafe fn ctx_mut(index: usize) -> &'static mut TransactionContextData {
    &mut *ctx(index)
}

// ---- sysmem-backed malloc/free ---------------------------------------

/// `malloc` (sysmem `AllocSysMemory`, interrupts suspended).
unsafe fn ilink_malloc(n_bytes: u32) -> *mut c_void {
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    let result = AllocSysMemory(ALLOC_FIRST, n_bytes as i32, core::ptr::null_mut());
    CpuResumeIntr(old_state);
    result
}

/// `free` (sysmem `FreeSysMemory`, interrupts suspended).
unsafe fn ilink_free(buffer: *mut c_void) {
    let mut old_state: i32 = 0;
    CpuSuspendIntr(&mut old_state);
    FreeSysMemory(buffer);
    CpuResumeIntr(old_state);
}

// ---- internal helpers -------------------------------------------------

/// `iLinkDisableIntr`: mask everything and acknowledge pending bits.
unsafe fn ilink_disable_intr() {
    wr(REG_INTR0_MASK, 0);
    wr(REG_INTR1_MASK, 0);
    wr(REG_INTR2_MASK, 0);
    wr(REG_INTR0, 0xFFFF_FFFF);
    wr(REG_INTR1, 0xFFFF_FFFF);
    wr(REG_INTR2, 0xFFFF_FFFF);
}

/// `iLinkEnableIntr`.
unsafe fn ilink_enable_intr() {
    wr(
        REG_INTR0_MASK,
        INTR0_CmdRst | INTR0_PhyRst | INTR0_RetEx | INTR0_STO | INTR0_PBCntR | INTR0_UResp
            | INTR0_URx,
    );
    wr(REG_INTR1_MASK, INTR1_UTD);
}

/// `ShutDownDMAChannels`.
unsafe fn shut_down_dma_channels() {
    wr(REG_DMACTRLSR0, 0);
    wr(REG_DMACTRLSR1, 0);

    core::ptr::write_volatile(dmac_reg(0, DMAC_CHCR), 0);
    core::ptr::write_volatile(dmac_reg(1, DMAC_CHCR), 0);
    core::ptr::write_volatile(dmac_reg(2, DMAC_CHCR), 0);

    sceDisableDMAChannel(IOP_DMAC_FDMA0);
    sceDisableDMAChannel(IOP_DMAC_FDMA1);
    sceDisableDMAChannel(IOP_DMAC_FDMA2);
}

/// `iLinkResetHW`.
unsafe fn ilink_reset_hw() -> i32 {
    shut_down_dma_channels();

    // Turn off, then back on, the LINK and PHY.
    wr(REG_UNKNOWN7C, 0x40);
    DelayThread(400_000);
    wr(REG_UNKNOWN7C, 0);

    if (rd(REG_CTRL2) & CTRL2_LPSEn) == 0 {
        wr(REG_CTRL2, CTRL2_LPSEn);
    }

    while (rd(REG_CTRL2) & CTRL2_SOK) == 0 {
        DelayThread(50);
    }

    0
}

/// `iLinkShutdownHW`.
unsafe fn ilink_shutdown_hw() {
    shut_down_dma_channels();
    wr(REG_CTRL2, rd(REG_CTRL2) & !CTRL2_LPSEn);
}

/// `iLinkHWInitialize`.
unsafe fn ilink_hw_initialize() {
    ilink_phy_set_lctrl(0);

    wr(
        REG_CTRL0,
        CTRL0_TxRst | CTRL0_RxRst | CTRL0_RcvSelfID | CTRL0_BusIDRst | CTRL0_CycTmrEn
            | ctrl0_ret_lim(0x0F)
            | ctrl0_del_im(3),
    );
    while (rd(REG_CTRL0) & (CTRL0_RxRst | CTRL0_TxRst)) != 0 {}

    wr(REG_UBUF_TX_CLEAR, 0);
    wr(REG_UBUF_RX_CLEAR, 0);

    wr(REG_DBUFFIFO_LVLR0, DBUF_FIFO_RESET_TX | DBUF_FIFO_RESET_RX);
    wr(REG_DBUFFIFO_LVLR1, DBUF_FIFO_RESET_TX | DBUF_FIFO_RESET_RX);

    ilink_init_pht();
    ilink_enable_intr();

    ilink_phy_write(5, ilink_phy_read(5) | REG05_EN_ACCL | REG05_EN_MULTI);

    sceEnableDMAChannel(IOP_DMAC_FDMA0);
    sceEnableDMAChannel(IOP_DMAC_FDMA2);

    (*st()).generation_number = 0;
    (*st()).node_capabilities = 0;
}

/// `iLinkEnableCMaster`.
unsafe fn ilink_enable_cmaster() {
    wr(REG_CTRL0, rd(REG_CTRL0) | CTRL0_CMstr);
}

/// `iLinkBusEnable`.
unsafe fn ilink_bus_enable() {
    wr(REG_CTRL0, rd(REG_CTRL0) | (CTRL0_RxEn | CTRL0_TxEn));
}

/// `GetConsoleIDs`: read the console/i.Link ID and model name from the
/// CDVD unit.
unsafe fn get_console_ids(guid: *mut u64, model_name: *mut u8) -> i32 {
    let mut ilink_id: u64 = 0;
    let mut stat: u32 = 0;
    let result;

    if sceCdRI(&mut ilink_id as *mut u64 as *mut u8, &mut stat) < 0 || stat != 0 {
        result = -1;
    } else {
        *guid = (ilink_id & 0xFFFF_FFFF_0000_0000)
            | (((ilink_id & 0xFF) as u32 | 0x0800_4600) as u64);
        if sceCdRM(model_name, &mut stat) < 0 || stat != 0 {
            result = -1;
        } else {
            result = 0;
        }
    }

    result
}

/// `GetBIOSVersion`: parse the leading hex digits of `rom0:ROMVER`
/// (upstream `strtoul(str, NULL, 16)`).
unsafe fn get_bios_version() -> u32 {
    let mut romver_str = [0u8; 5];
    let fd = io_open(romver_path(), O_RDONLY);
    io_read(fd, romver_str.as_mut_ptr() as *mut c_void, 4);
    io_close(fd);
    romver_str[4] = 0;
    strtoul_hex(romver_str.as_ptr())
}

/// Minimal `strtoul(s, NULL, 16)`: skip whitespace, optional sign and
/// `0x` prefix, then accumulate hex digits (saturating at `u32::MAX`).
fn strtoul_hex(s: *const u8) -> u32 {
    unsafe {
        let mut p = s;
        while *p == b' ' || *p == b'\t' || *p == b'\n' || *p == b'\r' || *p == 0x0B || *p == 0x0C {
            p = p.add(1);
        }
        let mut negative = false;
        if *p == b'-' {
            negative = true;
            p = p.add(1);
        } else if *p == b'+' {
            p = p.add(1);
        }
        if *p == b'0' && (*p.add(1) == b'x' || *p.add(1) == b'X') {
            p = p.add(2);
        }
        let mut value: u32 = 0;
        loop {
            let c = *p;
            let digit = match c {
                b'0'..=b'9' => (c - b'0') as u32,
                b'a'..=b'f' => (c - b'a') as u32 + 10,
                b'A'..=b'F' => (c - b'A') as u32 + 10,
                _ => break,
            };
            value = value.saturating_mul(16).saturating_add(digit);
            p = p.add(1);
        }
        if negative {
            value.wrapping_neg()
        } else {
            value
        }
    }
}

/// `CreateMutex` inline (thsemap.h): binary semaphore.
unsafe fn create_mutex(state: i32) -> i32 {
    let sema = prussia_iop_kernel::sema::IopSema {
        attr: 0,
        option: 0,
        initial: state,
        max: 1,
    };
    CreateSema(&sema as *const _ as *const c_void)
}

// ---- PHY --------------------------------------------------------------

/// `iLinkPhySync`.
unsafe fn ilink_phy_sync() {
    while (rd(REG_PHY_ACCESS) & (RD_PHY | WR_PHY)) != 0 {}
}

/// `iLinkReadPhy`.
unsafe fn ilink_phy_read(address: u8) -> u8 {
    wr(REG_PHY_ACCESS, ((address as u32) << 24) | RD_PHY);
    ilink_phy_sync();

    while (rd(REG_INTR0) & INTR0_PhyRRx) == 0 {}
    wr(REG_INTR0, INTR0_PhyRRx);

    (rd(REG_PHY_ACCESS) & 0xFF) as u8
}

/// `iLinkWritePhy`.
unsafe fn ilink_phy_write(address: u8, data: u8) {
    wr(
        REG_PHY_ACCESS,
        ((address as u32) << 24) | ((data as u32) << 16) | WR_PHY,
    );
    ilink_phy_sync();
}

/// `iLinkPHY_SetRootBit`.
unsafe fn ilink_phy_set_root_bit(is_root: i32) {
    let mut register01value = ilink_phy_read(1) as u16;
    if is_root != 0 {
        register01value |= REG01_RHB as u16;
    } else {
        register01value &= !(REG01_RHB as u16);
    }
    ilink_phy_write(1, register01value as u8);
}

/// `iLinkPHY_SetGapCount`.
unsafe fn ilink_phy_set_gap_count(gap_count: u8) {
    ilink_phy_write(1, (ilink_phy_read(1) & 0xC0) | gap_count);
}

/// `iLinkPHY_SetLCTRL`.
unsafe fn ilink_phy_set_lctrl(lctrl_status: i32) {
    let mut register04value = ilink_phy_read(4) as u16;
    if lctrl_status != 0 {
        register04value |= REG04_LCTRL as u16;
    } else {
        register04value &= !(REG04_LCTRL as u16);
    }
    ilink_phy_write(4, register04value as u8);
}

/// `iLinkPHYBusReset`.
unsafe fn ilink_phy_bus_reset() {
    ilink_phy_write(5, ilink_phy_read(5) | REG05_ISBR);
}

// ---- PHT / DMA transactions ------------------------------------------

/// `iLinkInitPHT`: reset both PHTs and DMAC #3.
unsafe fn ilink_init_pht() {
    core::ptr::write_volatile(dmac_reg(0, DMAC_CHCR), 0);
    core::ptr::write_volatile(dmac_reg(2, DMAC_CHCR), 0);

    wr(REG_PHT_CTRL_ST_R0, PHT_CTRL_ST_PHTRst);
    wr(REG_PHT_CTRL_ST_R1, PHT_CTRL_ST_PHTRst);

    while (rd(REG_PHT_CTRL_ST_R0) & PHT_CTRL_ST_PHTRst) != 0
        || (rd(REG_PHT_CTRL_ST_R1) & PHT_CTRL_ST_PHTRst) != 0
    {}

    wr(REG_DMAR, 0x0000_0020);
    wr(REG_PHT_CTRL_ST_R1, PHT_CTRL_ST_EnDMAS | PHT_CTRL_ST_IHdr);
    wr(REG_PHT_CTRL_ST_R0, 0);

    wr(REG_STRXNIDSEL0_R1, 0xFFFF_FFFF);
    wr(REG_STRXNIDSEL1_R1, 0xFFFF_FFFF);
    wr(REG_STRXNIDSEL0_R0, 0);
    wr(REG_STRXNIDSEL1_R0, 0);

    core::ptr::write_volatile(dmac_reg(0, DMAC_SLICE), 0x400);
    core::ptr::write_volatile(dmac_reg(2, DMAC_SLICE), 0x400);
    core::ptr::write_volatile(dmac_reg(2, DMAC_CHCR), DMAC_CHCR_AR | DMAC_CHCR_CO);

    core::ptr::write_volatile(dmac_reg(0, DMAC_DMAR_READ_START), 0x0000_0800);
    core::ptr::write_volatile(dmac_reg(2, DMAC_DMAR_READ_START), 0x0000_0800);
    core::ptr::write_volatile(ILINK_DMAR_BASE as *mut u32, 0x0000_0800);
    core::ptr::write_volatile(dmac_reg(0, DMAC_DMAR_READ_END), 0x0020_0000);
    core::ptr::write_volatile(dmac_reg(2, DMAC_DMAR_READ_END), 0x0020_0000);
    core::ptr::write_volatile((ILINK_DMAR_BASE + 4) as *mut u32, 0x0020_0000);

    wr(REG_DMATRANSTRSH0, 0x03FF_0000);
    wr(REG_DMATRANSTRSH1, 0x000F_03FF);
    let dma_ctrl = DMA_CTRL_SR_LFirst | dma_ctrl_sr_dwidth(2) | DMA_CTRL_SR_DEn | DMA_CTRL_SR_RActl;
    wr(REG_DMACTRLSR0, dma_ctrl);
    wr(REG_DMACTRLSR1, dma_ctrl);

    wr(REG_PHT_SPLIT_TO_R1, 0x0000_0800);
    wr(REG_PHT_SPLIT_TO_R0, 0x0000_0800);
}

/// `iLinkPHTSendData`: issue one block transaction through PHT 00.
unsafe fn ilink_pht_send_data(
    tr_context: *mut TransactionContextData,
    t_code: u8,
    offset_high: u16,
    offset_low: u32,
    payload: *mut u32,
    n_bytes: u32,
    _byte_swap: i8,
) -> i32 {
    if (*tr_context).generation_number != (*st()).generation_number {
        return -1021;
    }

    ClearEventFlag(
        (*st()).intr_event_flag,
        !(ILINK_EVENT_DMA_TRANS_END | ILINK_EVENT_ERROR),
    );

    let pht_ctrl_st_r0_flags = if t_code == TCODE_WRITEB {
        PHT_CTRL_ST_EPCNT | PHT_CTRL_ST_EWREQ
    } else {
        PHT_CTRL_ST_EPCNT | PHT_CTRL_ST_ERREQ
    };
    // PHT 00.
    let t_label: u32 = 0x3F;

    wr(
        REG_PHT_REQRESHDR0_R0,
        (((*tr_context).node_id as u32) << 16) | offset_high as u32,
    );
    wr(REG_PHT_REQRESHDR1_R0, offset_low);
    wr(
        REG_PHT_REQRESHDR2_R0,
        (t_label << 19) | (((*tr_context).speed as u32) << 16) | n_bytes,
    );

    // Only 1 packet.
    wr(REG_DTRANSCTRL0, 1);
    wr(REG_PHT_CTRL_ST_R0, rd(REG_PHT_CTRL_ST_R0) | pht_ctrl_st_r0_flags);

    core::ptr::write_volatile(dmac_reg(0, DMAC_MADR), payload as u32);
    core::ptr::write_volatile(dmac_reg(0, DMAC_DLEN), n_bytes);
    core::ptr::write_volatile(dmac_reg(0, DMAC_CHCR), DMAC_CHCR_TR | DMAC_CHCR_CO);

    WaitEventFlag(
        (*st()).intr_event_flag,
        ILINK_EVENT_DMA_TRANS_END | ILINK_EVENT_ERROR,
        WEF_OR,
        core::ptr::null_mut(),
    );

    wr(
        REG_PHT_CTRL_ST_R0,
        rd(REG_PHT_CTRL_ST_R0) & !pht_ctrl_st_r0_flags,
    );

    if (*st()).local_cached_intr0_register & INTR0_InvAck != 0 {
        return -1023;
    }
    if (*st()).local_cached_intr0_register & INTR0_STO != 0 {
        return -1024;
    }
    if (*st()).local_cached_intr0_register & INTR0_AckMiss != 0 {
        return -1025;
    }
    if (*st()).local_cached_intr0_register & INTR0_RetEx != 0 {
        return -1026;
    }

    n_bytes as i32
}

/// `iLinkReadPHTReq` (block reads only).
unsafe fn ilink_read_pht_req(
    tr_context: *mut TransactionContextData,
    offset_high: u16,
    offset_low: u32,
    buffer: *mut c_void,
    n_bytes: u32,
) -> i32 {
    (*st()).target_buffer = buffer as *mut u32;
    ilink_pht_send_data(
        tr_context,
        TCODE_READB,
        offset_high,
        offset_low,
        core::ptr::null_mut(),
        n_bytes,
        0,
    )
}

/// `iLinkWritePHTReq` (block writes only).
unsafe fn ilink_write_pht_req(
    tr_context: *mut TransactionContextData,
    offset_high: u16,
    offset_low: u32,
    buffer: *mut c_void,
    n_bytes: u32,
) -> i32 {
    ilink_pht_send_data(
        tr_context,
        TCODE_WRITEB,
        offset_high,
        offset_low,
        buffer as *mut u32,
        n_bytes,
        1,
    )
}

// ---- UBUF transmit / synchronization ---------------------------------

/// `iLinkSendData`: push a header (+ optional payload) into the UBUF and
/// wait for the transmit interrupt.
unsafe fn ilink_send_data(
    tr_context: *mut TransactionContextData,
    header: *mut u32,
    header_length: u32,
    payload: *mut u32,
    payload_length: u32,
) -> i32 {
    WaitSema((*st()).ubuf_tx_sema);
    ClearEventFlag(
        (*st()).intr_event_flag,
        !(ILINK_EVENT_DATA_SENT | ILINK_EVENT_DATA_RECEIVED | ILINK_EVENT_ERROR),
    );

    wr(REG_UBUF_TX_CLEAR, 0);
    let mut data = header;

    let mut i = 0;
    while i < header_length {
        if !tr_context.is_null() && (*tr_context).generation_number != (*st()).generation_number {
            return -1021;
        }
        wr(REG_UBUF_TX_NEXT, *data);
        data = data.add(1);
        i += 1;
    }

    if payload_length > 0 {
        data = payload;
        i = 0;
        while i < payload_length {
            if !tr_context.is_null() && (*tr_context).generation_number != (*st()).generation_number {
                return -1021;
            }
            wr(REG_UBUF_TX_NEXT, *data);
            data = data.add(1);
            i += 1;
        }
    }

    wr(REG_UBUF_TX_LAST, *data.sub(1));

    let mut flag_bits: u32 = 0;
    WaitEventFlag(
        (*st()).intr_event_flag,
        ILINK_EVENT_DATA_SENT | ILINK_EVENT_ERROR,
        WEF_OR,
        &mut flag_bits,
    );

    SignalSema((*st()).ubuf_tx_sema);

    if flag_bits & ILINK_EVENT_ERROR != 0 {
        -1
    } else {
        payload_length as i32
    }
}

/// `SendResponse`: transmit an IEEE 1394 response packet via the UBUF.
unsafe fn send_response(
    node_id: u16,
    rcvd_bus_id: u16,
    r_code: u8,
    t_label: u8,
    t_code: u8,
    speed: u8,
    buffer: *mut u32,
    n_quads: u32,
) {
    let mut response_header = TrResponsePacketHdr {
        header: 0,
        header2: 0,
        reserved: 0,
        last_field: 0,
    };
    let response_header_length = if t_code == TCODE_READB_RESPONSE { 4 } else { 3 };

    response_header.header = (((rcvd_bus_id as u32) << 22)
        | ((speed as u32) << 16)
        | ((t_label as u32) << 10)
        | (1 << 8)
        | ((t_code as u32) << 4)) as u32;
    response_header.header2 = (((node_id as u32) << 16) | ((r_code as u32) << 12)) as u32;
    response_header.reserved = 0;
    response_header.last_field = n_quads << 18;

    ilink_send_data(
        core::ptr::null_mut(),
        &mut response_header as *mut TrResponsePacketHdr as *mut u32,
        response_header_length,
        buffer,
        n_quads,
    );
}

/// Split timeout clock (`0x800*125us / (1/36.5MHz)`).
static TIMEOUT: SysClock = SysClock {
    lo: 0x8E9400,
    hi: 0,
};

/// `TimeoutCallbackFunction`.
extern "C" fn timeout_callback_function(_argv: *mut c_void) -> u32 {
    unsafe {
        prussia_iop_kernel::imports::iSetEventFlag((*st()).intr_event_flag, ILINK_EVENT_ERROR);
    }
    0
}

/// `iLinkSync`: wait for the response (or the split timeout).
unsafe fn ilink_sync(payload_length: u32) -> i32 {
    let mut flag_bits: u32 = 0;

    SetAlarm(timeout_clock(), timeout_callback_function, core::ptr::null_mut());
    WaitEventFlag(
        (*st()).intr_event_flag,
        ILINK_EVENT_DATA_RECEIVED | ILINK_EVENT_ERROR,
        WEF_OR,
        &mut flag_bits,
    );

    if flag_bits & ILINK_EVENT_ERROR == 0 {
        CancelAlarm(timeout_callback_function, core::ptr::null_mut());
    } else {
        (*st()).local_cached_intr0_register |= INTR0_STO;
    }

    if (*st()).local_cached_intr0_register & INTR0_InvAck != 0 {
        return -1023;
    }
    if (*st()).local_cached_intr0_register & INTR0_STO != 0 {
        return -1024;
    }
    if (*st()).local_cached_intr0_register & INTR0_AckMiss != 0 {
        return -1025;
    }
    if (*st()).local_cached_intr0_register & INTR0_RetEx != 0 {
        return -1026;
    }

    payload_length as i32
}

/// `iLinkReadReq`: issue a quadlet read through the UBUF.
unsafe fn ilink_read_req(
    tr_context: *mut TransactionContextData,
    offset_high: u16,
    offset_low: u32,
    buffer: *mut c_void,
    n_bytes: u32,
) -> i32 {
    (*st()).target_buffer = buffer as *mut u32;

    let t_label: u8 = 1;
    let t_code = TCODE_READQ;
    let mut tx_header = TrPacketHdr {
        header: (((*tr_context).speed as u32) << 16)
            | ((t_label as u32) << 10)
            | (1 << 8)
            | ((t_code as u32) << 4),
        offset_high: 0,
        offset_low: 0,
        misc: 0,
    };
    tx_header.offset_high = (((*tr_context).node_id as u32) << 16) | offset_high as u32;
    tx_header.offset_low = offset_low;
    tx_header.misc = n_bytes << 16;

    // Quadlet reads do not have the data length field.
    let n_bytes_to_transfer = (core::mem::size_of::<TrPacketHdr>() - 4) as u32;

    let mut result = ilink_send_data(
        tr_context,
        &mut tx_header as *mut TrPacketHdr as *mut u32,
        n_bytes_to_transfer >> 2,
        core::ptr::null_mut(),
        0,
    );
    if result >= 0 {
        result = ilink_sync(n_bytes_to_transfer);
    }

    result
}

/// `iLinkWriteReq`: issue a quadlet write through the UBUF.
unsafe fn ilink_write_req(
    tr_context: *mut TransactionContextData,
    offset_high: u16,
    offset_low: u32,
    buffer: *mut c_void,
    n_bytes: u32,
) -> i32 {
    let t_label: u8 = 1;
    let t_code = TCODE_WRITEQ;
    let mut tx_header = TrPacketHdr {
        header: (((*tr_context).speed as u32) << 16)
            | ((t_label as u32) << 10)
            | (1 << 8)
            | ((t_code as u32) << 4),
        offset_high: 0,
        offset_low: 0,
        misc: 0,
    };
    tx_header.offset_high = (((*tr_context).node_id as u32) << 16) | offset_high as u32;
    tx_header.offset_low = offset_low;
    tx_header.misc = n_bytes << 16;

    // Quadlet writes do not have the data length field.
    let n_bytes_to_transfer = (core::mem::size_of::<TrPacketHdr>() - 4) as u32;

    let mut result = ilink_send_data(
        tr_context,
        &mut tx_header as *mut TrPacketHdr as *mut u32,
        n_bytes_to_transfer >> 2,
        buffer as *mut u32,
        n_bytes >> 2,
    );
    if result >= 0 {
        result = ilink_sync(n_bytes_to_transfer);
    }

    result
}

// ---- incoming packet handlers ----------------------------------------

/// `NoResponseHandler` (the buffer flush loop is debug-only upstream).
extern "C" fn no_response_handler(_header: u32, _buffer: *mut u32, _n_quads: u32) {}

/// `PHYPacketHandler`: SELF-ID collection and PHY configuration packets.
extern "C" fn phy_packet_handler(header: u32, buffer: *mut u32, n_quads: u32) {
    unsafe {
        if header == PHY_SELF_ID_PACKET {
            let mut data = header;
            let mut remaining = n_quads + 1;
            while remaining > 0 {
                remaining -= 1;
                if data == PHY_SELF_ID_PACKET {
                    (*st()).n_nodes = 0;
                } else if data != 1 && data != 0xE {
                    if (data >> 30) == 2 {
                        *node_data((*st()).n_nodes as usize) = data;
                        (*st()).n_nodes += 1;
                    }
                } else {
                    // End of SELF-ID phase: the local node ID is valid.
                    (*st()).local_node_id = (rd(REG_NODEID) >> 16) as u16;
                    (*st()).is_bus_root = if (rd(REG_CTRL0) & CTRL0_Root) != 0 {
                        1
                    } else {
                        0
                    };
                    SetEventFlag((*st()).intr_event_flag, ILINK_EVENT_GOT_SELFIDS);
                    if let Some(cb) = (*st()).callback_function {
                        cb(ILINK_CB_BUS_RESET as i32, 0, 0);
                    }
                }
                data = core::ptr::read_volatile(buffer);
            }
        } else if header == PHY_CONFIG_PACKET {
            let data = core::ptr::read_volatile(buffer);
            // The PHY configures itself from the packet; upstream only
            // logs the gap count here.
            let _ = (phy_config_gap_cnt(data), phy_config_t(data), phy_config_r(data));
        } else {
            no_response_handler(header, buffer, n_quads);
        }
    }
}

/// `ResponseHandler`: complete an outgoing read/write transaction.
extern "C" fn response_handler(header: u32, buffer: *mut u32, _n_quads: u32) {
    unsafe {
        let t_code = ((header >> 4) & 0xF) as u8;
        // Write response packets are shorter than other responses by
        // one quadlet.
        let header_length = if t_code != TCODE_WRITE_RESPONSE { 4 } else { 3 };

        let mut response_data = TrResponsePacketHdr {
            header,
            header2: 0,
            reserved: 0,
            last_field: 0,
        };
        let mut i = 1;
        while i < header_length {
            *(&mut response_data as *mut TrResponsePacketHdr as *mut u32).add(i as usize) =
                core::ptr::read_volatile(buffer);
            i += 1;
        }

        match t_code {
            TCODE_WRITE_RESPONSE => {}
            TCODE_READQ_RESPONSE => {
                *(*st()).target_buffer = response_data.last_field.swap_bytes();
            }
            TCODE_READB_RESPONSE => {}
            _ => {}
        }

        if t_code == TCODE_READB_RESPONSE {
            // `LastField >> 16` is the data length of a block read
            // response; copy quad by quad.
            let mut i: u32 = 0;
            while i < (response_data.last_field >> 16) {
                *(*st()).target_buffer = core::ptr::read_volatile(buffer);
                (*st()).target_buffer = (*st()).target_buffer.add(1);
                i += 4;
            }
        }

        // Read the last quadlet of the read response (contains speed).
        let _ = core::ptr::read_volatile(buffer);
        SetEventFlag((*st()).intr_event_flag, ILINK_EVENT_DATA_RECEIVED);
    }
}

/// `WriteRequestHandler`: incoming write request, stored into IOP memory.
extern "C" fn write_request_handler(header: u32, buffer: *mut u32, _n_quads: u32) {
    unsafe {
        let mut r_code: u8 = 0;

        let mut write_req_header = TrPacketHdr {
            header,
            offset_high: 0,
            offset_low: 0,
            misc: 0,
        };
        let mut quads_to_read = (core::mem::size_of::<TrPacketHdr>() >> 2) as u32;
        if ((header >> 4) & 0xF) == TCODE_WRITEQ as u32 {
            // Quadlet write requests do not have the data length field.
            quads_to_read -= 1;
            write_req_header.misc = 4;
        }

        let mut i = 1;
        while i < quads_to_read {
            *(&mut write_req_header as *mut TrPacketHdr as *mut u32).add(i as usize) =
                core::ptr::read_volatile(buffer);
            i += 1;
        }

        write_req_header.misc >>= 16;

        // REQ_CHECK_MEM_BOUNDARIES: only writes inside IOP memory.
        if write_req_header.offset_low < 0x0020_0000 {
            let mut i = 0;
            while i < (write_req_header.misc >> 2) {
                let data = core::ptr::read_volatile(buffer);
                *(write_req_header.offset_low as *mut u32).add(i as usize) = data;
                i += 1;
            }
        } else {
            r_code = 6;
        }

        // Last field contains the speed.
        let data = core::ptr::read_volatile(buffer);

        let t_label = ((header >> 10) & 0x3F) as u8;
        send_response(
            (write_req_header.offset_high >> 16) as u16,
            ((header >> 16) >> 6) as u16,
            r_code,
            t_label,
            TCODE_WRITE_RESPONSE,
            ((data >> 16) & 0x7) as u8,
            core::ptr::null_mut(),
            0,
        );

        if let Some(cb) = (*st()).callback_function {
            cb(
                ILINK_CB_WRITE_REQUEST as i32,
                write_req_header.offset_low,
                write_req_header.misc,
            );
        }
    }
}

/// `ReadRequestHandler`: incoming read request, answered from IOP memory
/// or the configuration ROM.
extern "C" fn read_request_handler(header: u32, buffer: *mut u32, _n_quads: u32) {
    unsafe {
        let mut r_code: u8 = 0;
        let mut read_req_header = [0u32; 5];
        read_req_header[0] = header;

        let t_code_req = ((header >> 4) & 0xF) as u8;
        let quads_to_read = if t_code_req == TCODE_READQ {
            (core::mem::size_of::<[u32; 4]>() >> 2) as u32
        } else {
            (core::mem::size_of::<[u32; 5]>() >> 2) as u32
        };

        let mut i = 1;
        while i < quads_to_read {
            *core::ptr::addr_of_mut!(read_req_header[0]).add(i as usize) =
                core::ptr::read_volatile(buffer);
            i += 1;
        }

        let mut offset_low: u32;
        let mut offset_high: u32;
        let destination_node_id: u16;
        if t_code_req == TCODE_READB {
            offset_low = read_req_header[2].swap_bytes();
            offset_high = read_req_header[1].swap_bytes();
            destination_node_id = (offset_high as u16).swap_bytes();
        } else {
            offset_low = read_req_header[2];
            offset_high = read_req_header[1];
            destination_node_id = (offset_high >> 16) as u16;
        }

        let mut n_bytes: u32;
        let speed: u8;
        if t_code_req == TCODE_READQ {
            n_bytes = 4;
            speed = ((read_req_header[3] >> 16) & 0x7) as u8;
        } else {
            n_bytes = read_req_header[3] >> 16;
            speed = ((read_req_header[4] >> 16) & 0x7) as u8;
        }

        // REQ_CHECK_MEM_BOUNDARIES.
        if (offset_high & 0x0000_FFFF) == 0x0000_FFFF && (offset_low & 0xF000_0000) == 0xF000_0000 {
            offset_low &= 0x0FFF_FFFF;
            if offset_low.wrapping_sub(0x400) < (*st()).configuration_rom_size {
                offset_high = 0;
                offset_low = (*st()).configuration_rom as u32 + (offset_low - 0x400);
            } else {
                r_code = 6;
                n_bytes = 0;
            }
        } else if offset_low >= 0x0020_0000 || offset_low == 0 {
            r_code = 6;
            n_bytes = 0;
        }

        let t_code = if t_code_req == TCODE_READQ {
            TCODE_READQ_RESPONSE
        } else {
            TCODE_READB_RESPONSE
        };
        let t_label = ((header >> 10) & 0x3F) as u8;
        send_response(
            destination_node_id,
            destination_node_id >> 6,
            r_code,
            t_label,
            t_code,
            speed,
            offset_low as *mut u32,
            n_bytes >> 2,
        );

        if let Some(cb) = (*st()).callback_function {
            cb(ILINK_CB_READ_REQUEST as i32, offset_low, n_bytes);
        }
    }
}

/// Dispatch table indexed by the packet type code in the UBUF header.
static REQUEST_HANDLERS: [extern "C" fn(u32, *mut u32, u32); 16] = [
    write_request_handler,  //  0: write quadlet
    write_request_handler,  //  1: write block
    response_handler,       //  2: write response
    no_response_handler,    //  3: reserved
    read_request_handler,   //  4: read quadlet
    read_request_handler,   //  5: read block
    response_handler,       //  6: read quadlet response
    response_handler,       //  7: read block response
    no_response_handler,    //  8: cycle start
    no_response_handler,    //  9: lock request
    no_response_handler,    // 10: ISO/stream data
    no_response_handler,    // 11: lock response
    no_response_handler,    // 12: reserved
    no_response_handler,    // 13: reserved
    phy_packet_handler,     // 14: PHY packet
    no_response_handler,    // 15: reserved
];

const MAX_SPEED_INDEX: usize = 2;

/// `speeds[i]` (S100/S200/S400 code table).
#[inline(never)]
fn speed_code(index: usize) -> u8 {
    unsafe { *core::ptr::addr_of!(SPEEDS[0]).add(index) }
}

/// `RequestHandlers[index]` (UBUF packet dispatch).
#[inline(never)]
fn request_handler(index: usize) -> extern "C" fn(u32, *mut u32, u32) {
    unsafe { *core::ptr::addr_of!(REQUEST_HANDLERS[0]).add(index) }
}

/// `&EventFlagData` (event flag creation parameters).
#[inline(never)]
fn event_flag_params() -> *const IopEvent {
    core::hint::black_box(core::ptr::addr_of!(EVENT_FLAG_DATA))
}

/// `&Timeout` (split-transaction timeout clock).
#[inline(never)]
fn timeout_clock() -> *const SysClock {
    core::hint::black_box(core::ptr::addr_of!(TIMEOUT))
}

/// `"rom0:ROMVER"` (BIOS version string path).
#[inline(never)]
fn romver_path() -> *const u8 {
    core::hint::black_box(b"rom0:ROMVER\0".as_ptr())
}

/// `"Unsupported console detected. Not loading.\n"` (printf format).
#[inline(never)]
fn unsupported_console_msg() -> *const u8 {
    core::hint::black_box(b"Unsupported console detected. Not loading.\n\0".as_ptr())
}

/// `UBUFThread`: service UBUF receive data.
extern "C" fn ubuf_thread(_arg: *mut c_void) {
    loop {
        unsafe {
            let mut ef_bits: u32 = 0;
            WaitEventFlag(
                (*st()).intr_event_flag,
                ILINK_EVENT_BUS_RESET | ILINK_EVENT_URX,
                WEF_OR,
                &mut ef_bits,
            );
            ClearEventFlag((*st()).intr_event_flag, !(ILINK_EVENT_BUS_RESET | ILINK_EVENT_URX));

            loop {
                let data_buffer_level = rd(REG_UBUF_RX_LEVEL);
                if data_buffer_level == 0 {
                    break;
                }
                let data = rd(REG_UBUF_RX);
                let handler = request_handler(((data >> 4) & 0xF) as usize);
                handler(
                    data,
                    (ILINK_BASE + REG_UBUF_RX) as *mut u32,
                    data_buffer_level - 1,
                );
            }
        }
    }
}

/// `iLinkIntrHandler`: acknowledge and dispatch i.Link interrupts.
extern "C" fn ilink_intr_handler(_arg: *mut c_void) -> i32 {
    loop {
        unsafe {
            let cached0 = rd(REG_INTR0) & rd(REG_INTR0_MASK);
            wr(REG_INTR0, cached0);
            (*st()).local_cached_intr0_register = cached0;
            let cached1 = rd(REG_INTR1) & rd(REG_INTR1_MASK);
            wr(REG_INTR1, cached1);

            if cached0 == 0 && cached1 == 0 {
                break;
            }

            let mut event_flag_bits_to_set: u32 = 0;

            if cached1 & INTR1_UTD != 0 {
                event_flag_bits_to_set |= ILINK_EVENT_DATA_SENT;
            }

            if cached0 & INTR0_PhyRst != 0 {
                (*st()).generation_number += 1;
                ilink_init_pht();
                event_flag_bits_to_set |= ILINK_EVENT_BUS_READY | ILINK_EVENT_BUS_RESET;
            }

            if cached0 & INTR0_URx != 0 {
                event_flag_bits_to_set |= ILINK_EVENT_URX;
            }

            if cached0 & (INTR0_InvAck | INTR0_RetEx | INTR0_UResp) != 0 {
                event_flag_bits_to_set |= ILINK_EVENT_ERROR;
            }

            if cached0 & INTR0_PBCntR != 0 {
                event_flag_bits_to_set |= ILINK_EVENT_DMA_TRANS_END;
            }

            if cached0 & INTR0_CmdRst != 0 {
                ilink_phy_bus_reset();
            }

            prussia_iop_kernel::imports::iSetEventFlag(
                (*st()).intr_event_flag,
                event_flag_bits_to_set,
            );
        }
    }

    1
}

// ---- configuration ROM ----------------------------------------------

/// `ieee1394Swab32`.
unsafe fn ieee1394_swab32(dest: *mut c_void, src: *mut c_void, n_quads: u32) {
    let mut i: u32 = 0;
    while i < n_quads {
        *(dest as *mut u32).add(i as usize) = (*(src as *const u32).add(i as usize)).swap_bytes();
        i += 1;
    }
}

/// `iLinkCalculateCRC16`.
fn ilink_calculate_crc16(data: *const c_void, n_quads: u32) -> u16 {
    let mut crc: u16 = 0;

    let mut i: i32 = 0;
    while (i as u32) < n_quads {
        let l_data = unsafe { *(data as *const u32).add(i as usize) };
        let mut l_shift: i32 = 28;
        while l_shift >= 0 {
            let l_sum = (((crc as u32) >> 12) ^ (l_data >> l_shift)) & 15;
            crc = (((crc as u32) << 4) ^ (l_sum << 12) ^ (l_sum << 5) ^ l_sum) as u16;
            l_shift -= 4;
        }
        crc &= 0xFFFF;
        i += 1;
    }

    crc
}

/// `iLinkAddCROMUnit`: append a unit directory entry.
unsafe fn ilink_add_crom_unit(data: *mut u32, n_quads: u32) -> i32 {
    let mut result = -1002;

    let mut i: u32 = 0;
    while i < 16 {
        if (*st()).extra_crom_units[i as usize].is_null() {
            let crom_entry_size_in_bytes = n_quads * 4;
            let entry = ilink_malloc(crom_entry_size_in_bytes);
            (*st()).extra_crom_units[i as usize] = entry;
            if !entry.is_null() {
                (*st()).extra_crom_units_size[i as usize] = crom_entry_size_in_bytes;
                ieee1394_swab32(entry, data as *mut c_void, n_quads);
                (*st()).n_extra_crom_units += 1;
                build_configuration_rom();
                result = i as i32;
            }
            break;
        }
        i += 1;
    }

    result
}

/// `iLinkDeleteCROMUnit`.
unsafe fn ilink_delete_crom_unit(id: u32) {
    ilink_free((*st()).extra_crom_units[id as usize]);
    (*st()).extra_crom_units[id as usize] = core::ptr::null_mut();
    build_configuration_rom();
    (*st()).n_extra_crom_units -= 1;
}

/// `iLinkGetNodeCapabilities`.
unsafe fn ilink_get_node_capabilities(node_id: u16) -> i32 {
    if node_id == (*st()).local_node_id {
        return (*st()).node_capabilities;
    }

    let mut data: u32 = 0;
    let result = ilink_read_crom(node_id, 8, 1, &mut data);
    if result < 0 {
        -1
    } else {
        (data >> 27) as i32
    }
}

/// `iLinkGetNodeMaxSpeed`.
unsafe fn ilink_get_node_max_speed(node_id: u16) -> i32 {
    let mut result = -1;
    let mut i: u32 = 0;
    while i < (*st()).n_nodes as u32 {
        let entry = *node_data(i as usize);
        if self_id_nodeid(entry) == (node_id & 0x3F) as u32 {
            result = self_id_speed(entry) as i32;
            break;
        }
        i += 1;
    }
    result
}

/// `ParseUnitCROM`: locate the unit directory and read UnitSpec and
/// UnitSW_Version.
unsafe fn parse_unit_crom(
    node_id: u16,
    unit_spec: *mut u32,
    unit_sw_version: *mut u32,
) -> i32 {
    let mut data: u32 = 0;
    let mut crom_offset: u32 = 0x14 >> 2;
    let mut unit_directory_offset: u32 = 0;

    let mut result = ilink_read_crom(node_id, crom_offset, 1, &mut data);
    if result < 0 {
        return result;
    }
    let mut directory_length = (data >> 16) as u16;

    crom_offset += 1;

    let mut i: i32 = 0;
    while i < directory_length as i32 {
        result = ilink_read_crom(node_id, crom_offset, 1, &mut data);
        if result < 0 {
            return result;
        }
        if (data >> 24) == IEEE1394_CROM_UNIT_DIRECTORY {
            unit_directory_offset = data & 0x00FF_FFFF;
            break;
        }
        crom_offset += 1;
        i += 1;
    }
    if i == directory_length as i32 {
        return -1;
    }

    crom_offset += unit_directory_offset;

    // Search the unit directory for the unit spec and unit SW keys.
    result = ilink_read_crom(node_id, crom_offset, 1, &mut data);
    if result < 0 {
        return result;
    }
    directory_length = (data >> 16) as u16;
    crom_offset += 1;

    i = 0;
    while i < directory_length as i32 {
        result = ilink_read_crom(node_id, crom_offset, 1, &mut data);
        if result < 0 {
            return result;
        }
        crom_offset += 1;

        if (data >> 24) == IEEE1394_CROM_UNIT_SPEC {
            *unit_spec = data & 0x00FF_FFFF;
        } else if (data >> 24) == IEEE1394_CROM_UNIT_SW_VERSION {
            *unit_sw_version = data & 0x00FF_FFFF;
        }

        if *unit_spec != 0 && *unit_sw_version != 0 {
            return 1;
        }
        i += 1;
    }

    -1
}

/// `iLinkFindUnit`.
unsafe fn ilink_find_unit(unit_in_list: i32, unit_spec: u32, unit_sw_version: u32) -> i32 {
    let mut result = -1;

    if unit_in_list < (*st()).n_nodes {
        let node_id = (self_id_nodeid(*node_data(unit_in_list as usize)) as u16)
            | ((*st()).local_node_id & 0xFFC0);
        let mut current_unit_sw_version: u32 = 0;
        let mut current_unit_spec: u32 = 0;

        result = parse_unit_crom(
            node_id,
            &mut current_unit_spec,
            &mut current_unit_sw_version,
        );
        if result >= 0 {
            result = if current_unit_sw_version == unit_sw_version && current_unit_spec == unit_spec
            {
                node_id as i32
            } else {
                -1
            };
        }
    }

    result
}

/// `iLinkReadCROM`: read `n_quads` quadlets of a remote node's
/// configuration ROM (with retries).
unsafe fn ilink_read_crom(
    node_id: u16,
    offset: u32,
    n_quads: u32,
    buffer: *mut u32,
) -> i32 {
    let mut result = -1;
    let tr_context = iLinkTrAlloc(node_id, S100);
    if tr_context < 0 {
        return tr_context;
    }

    let mut offset = offset;
    let mut buffer = buffer;
    let mut i: u32 = 0;
    while i < n_quads {
        let mut retries = 10;
        loop {
            result = iLinkTrRead(
                tr_context,
                0x0000_FFFF,
                0xF000_0400u32.wrapping_add(offset << 2),
                buffer as *mut c_void,
                4,
            );
            if result >= 0 {
                *buffer = (*buffer).swap_bytes();
                buffer = buffer.add(1);
                offset += 1;
            } else {
                DelayThread(100_000);
                retries -= 1;
            }
            if !(result < 0 && retries > 0) {
                break;
            }
        }
        if retries == 0 {
            break;
        }
        i += 1;
    }

    iLinkTrFree(tr_context);

    result
}

/// `InitializeConfigurationROM`.
unsafe fn initialize_configuration_rom() {
    let mut i: u32 = 0;
    while i < 16 {
        (*st()).extra_crom_units[i as usize] = core::ptr::null_mut();
        i += 1;
    }
    (*st()).n_extra_crom_units = 0;
    (*st()).configuration_rom = core::ptr::null_mut();

    (*st()).link_speed = 4;
    (*st()).cycle_clk_acc = !0u8;
    (*st()).max_rec = 10;

    build_configuration_rom();
}

/// `BuildConfigurationROM`: (re)build the local configuration ROM.
unsafe fn build_configuration_rom() {
    let mut total_extra_crom_unit_size: u32 = 0;
    for i in 0..16 {
        if !(*st()).extra_crom_units[i].is_null() {
            total_extra_crom_unit_size += (*st()).extra_crom_units_size[i];
        }
    }

    let total_root_directory_size_in_quads: u32 =
        (core::mem::size_of::<RootDirectory>() as u32 + total_extra_crom_unit_size) / 4;

    let mut crom_size: u32 = core::mem::size_of::<BusInformationBlockHeader>() as u32
        + core::mem::size_of::<BusInformationBlock>() as u32;
    crom_size += core::mem::size_of::<DirectoryHeader>() as u32
        + core::mem::size_of::<RootDirectory>() as u32
        + total_extra_crom_unit_size;
    crom_size += core::mem::size_of::<DirectoryHeader>() as u32
        + core::mem::size_of::<ModuleVendorIdTextualDescriptor>() as u32;
    crom_size += core::mem::size_of::<DirectoryHeader>() as u32
        + core::mem::size_of::<ModuleVendorId>() as u32;
    crom_size += core::mem::size_of::<DirectoryHeader>() as u32
        + core::mem::size_of::<ModelIdTextualDescriptor>() as u32;
    crom_size += core::mem::size_of::<DirectoryHeader>() as u32
        + core::mem::size_of::<NodeUniqueId>() as u32;

    (*st()).configuration_rom_size = crom_size;

    let crom_buffer = ilink_malloc(crom_size) as *mut u8;
    if crom_buffer.is_null() {
        return;
    }

    core::ptr::write_bytes(crom_buffer, 0, crom_size as usize);

    let mut current_offset: u32 = (core::mem::size_of::<BusInformationBlockHeader>()
        + core::mem::size_of::<BusInformationBlock>()) as u32;

    // Root directory, immediately after the bus information block.
    let mut directory_header = crom_buffer.add(current_offset as usize) as *mut DirectoryHeader;
    let mut root_directory = (directory_header as *mut u8).add(core::mem::size_of::<DirectoryHeader>())
        as *mut RootDirectory;

    (*root_directory).vendor_id = (IEEE1394_CROM_VENDOR << 24) | 0x80046;
    (*root_directory).module_vendor_id_textual_descriptor_offset =
        (IEEE1394_CROM_MODEL_ID << 24)
            | (core::mem::size_of::<DirectoryHeader>() as u32 * 2 / 4
                + total_root_directory_size_in_quads
                - 2
                + core::mem::size_of::<ModuleVendorId>() as u32 / 4);
    (*root_directory).node_capabilities = (IEEE1394_CROM_NODE_CAPS << 24) | 0x0C00_83C0;
    (*root_directory).node_unique_id_offset = (IEEE1394_CROM_NODE_UID << 24)
        | (core::mem::size_of::<DirectoryHeader>() as u32 * 3 / 4
            + total_root_directory_size_in_quads
            - 4
            + core::mem::size_of::<ModuleVendorId>() as u32 / 4
            + core::mem::size_of::<ModuleVendorIdTextualDescriptor>() as u32 / 4);
    (*root_directory).module_vendor_id_offset = (IEEE1394_CROM_MODULE_VENDOR_ID << 24)
        | ((*st()).n_extra_crom_units + 1);

    current_offset += core::mem::size_of::<DirectoryHeader>() as u32
        + core::mem::size_of::<RootDirectory>() as u32;

    // Append the extra records to the end of the root directory.
    for i in 0..16 {
        if !(*st()).extra_crom_units[i].is_null() {
            core::ptr::copy_nonoverlapping(
                (*st()).extra_crom_units[i] as *const u8,
                crom_buffer.add(current_offset as usize),
                (*st()).extra_crom_units_size[i] as usize,
            );
            current_offset += (*st()).extra_crom_units_size[i];
        }
    }

    (*directory_header).directory_length = total_root_directory_size_in_quads as u16;
    (*directory_header).crc16 = ilink_calculate_crc16(
        root_directory as *const c_void,
        (*directory_header).directory_length as u32,
    );

    // Module Vendor ID record.
    let module_vendor_id = crom_buffer
        .add(current_offset as usize + core::mem::size_of::<DirectoryHeader>())
        as *mut ModuleVendorId;
    (*module_vendor_id).textual_descriptor = (IEEE1394_CROM_MODEL_ID << 24)
        | ((core::mem::size_of::<DirectoryHeader>() as u32 * 2 / 4
            + core::mem::size_of::<ModuleVendorIdTextualDescriptor>() as u32
            + core::mem::size_of::<NodeUniqueId>() as u32)
            / 4);

    directory_header = crom_buffer.add(current_offset as usize) as *mut DirectoryHeader;
    (*directory_header).directory_length = 1;
    (*directory_header).crc16 =
        ilink_calculate_crc16(module_vendor_id as *const c_void, 1);

    current_offset +=
        core::mem::size_of::<ModuleVendorId>() as u32 + core::mem::size_of::<DirectoryHeader>() as u32;

    // Textual descriptor.
    directory_header = crom_buffer.add(current_offset as usize) as *mut DirectoryHeader;
    let module_textual_descriptor = (directory_header as *mut u8)
        .add(core::mem::size_of::<DirectoryHeader>())
        as *mut ModuleVendorIdTextualDescriptor;
    (*module_textual_descriptor).specifier_id = 0x0000_0000;
    (*module_textual_descriptor).language_id = 0x0000_0000;
    (*module_textual_descriptor).vendor_name =
        (('S' as u32) << 24) | (('o' as u32) << 16) | (('n' as u32) << 8) | ('y' as u32);

    (*directory_header).directory_length = 3;
    (*directory_header).crc16 =
        ilink_calculate_crc16(module_textual_descriptor as *const c_void, 3);

    current_offset += core::mem::size_of::<ModuleVendorIdTextualDescriptor>() as u32
        + core::mem::size_of::<DirectoryHeader>() as u32;

    // Node Unique ID section.
    directory_header = crom_buffer.add(current_offset as usize) as *mut DirectoryHeader;
    let node_unique_id = (directory_header as *mut u8)
        .add(core::mem::size_of::<DirectoryHeader>())
        as *mut NodeUniqueId;

    (*node_unique_id).hardware_id = ((*st()).console_guid >> 32) as u32;
    (*node_unique_id).chip_id_low = (*st()).console_guid as u32;

    (*directory_header).directory_length =
        (core::mem::size_of::<NodeUniqueId>() / 4) as u16;
    (*directory_header).crc16 = ilink_calculate_crc16(
        node_unique_id as *const c_void,
        (*directory_header).directory_length as u32,
    );

    current_offset +=
        core::mem::size_of::<DirectoryHeader>() as u32 + core::mem::size_of::<NodeUniqueId>() as u32;

    // Model name block.
    directory_header = crom_buffer.add(current_offset as usize) as *mut DirectoryHeader;
    let model_name = (directory_header as *mut u8)
        .add(core::mem::size_of::<DirectoryHeader>())
        as *mut ModelIdTextualDescriptor;

    (*model_name).specifier_id = 0x0000_0000;
    (*model_name).language_id = 0x0000_0000;

    core::ptr::copy_nonoverlapping(
        (*st()).console_model_name.as_ptr(),
        core::ptr::addr_of_mut!((*model_name).model_name) as *mut u8,
        core::mem::size_of::<[u8; 12]>(),
    );

    (*directory_header).directory_length =
        (core::mem::size_of::<ModelIdTextualDescriptor>() / 4) as u16;
    (*directory_header).crc16 = ilink_calculate_crc16(
        model_name as *const c_void,
        (*directory_header).directory_length as u32,
    );

    current_offset = core::mem::size_of::<BusInformationBlockHeader>() as u32;

    // Bus information block.
    let bus_info_blk = crom_buffer.add(current_offset as usize) as *mut BusInformationBlock;
    (*bus_info_blk).bus_name =
        (('1' as u32) << 24) | (('3' as u32) << 16) | (('9' as u32) << 8) | ('4' as u32);
    (*bus_info_blk).misc = (*st()).link_speed;
    (*bus_info_blk).max_rec = (*st()).max_rec << 4;
    (*bus_info_blk).cyc_clk_acc = (*st()).cycle_clk_acc;
    (*bus_info_blk).capabilities = ((*st()).node_capabilities << 3) as u8;
    (*bus_info_blk).hardware_id = (*node_unique_id).hardware_id;
    (*bus_info_blk).chip_id_low = (*node_unique_id).chip_id_low;

    // Bus information block header.
    let bus_info_hdr = crom_buffer as *mut BusInformationBlockHeader;
    (*bus_info_hdr).rom_crc_value = ilink_calculate_crc16(
        bus_info_blk as *const c_void,
        (core::mem::size_of::<BusInformationBlock>() / 4) as u32,
    )
    .swap_bytes();
    (*bus_info_hdr).crc_length = (core::mem::size_of::<BusInformationBlock>() / 4) as u8;
    // According to the standard.
    (*bus_info_hdr).bus_info_length = 4;

    if !(*st()).configuration_rom.is_null() {
        ilink_free((*st()).configuration_rom as *mut c_void);
    }
    (*st()).configuration_rom = crom_buffer as *mut u32;
}

// ---- exported API -----------------------------------------------------

/// `iLinkEnableSBus`.
#[no_mangle]
pub extern "C" fn iLinkEnableSBus() {
    unsafe {
        ilink_phy_set_lctrl(1);
        ilink_bus_enable();
        ilink_reset_sbus();
    }
}

/// `iLinkDisableSBus`.
#[no_mangle]
pub extern "C" fn iLinkDisableSBus() {
    unsafe {
        wr(REG_CTRL0, rd(REG_CTRL0) & !(CTRL0_RxEn | CTRL0_TxEn));
    }
}

/// `iLinkResetSBus`.
#[no_mangle]
pub extern "C" fn iLinkResetSBus() {
    unsafe {
        ilink_reset_sbus();
    }
}

/// `iLinkResetSBus` body.
unsafe fn ilink_reset_sbus() {
    ClearEventFlag(
        (*st()).intr_event_flag,
        !(ILINK_EVENT_BUS_READY | ILINK_EVENT_GOT_SELFIDS),
    );

    ilink_phy_bus_reset();

    // Wait for the bus to be completely reset.
    WaitEventFlag(
        (*st()).intr_event_flag,
        ILINK_EVENT_BUS_READY | ILINK_EVENT_GOT_SELFIDS,
        WEF_AND,
        core::ptr::null_mut(),
    );
}

/// `iLinkSetNodeCapabilities`.
#[no_mangle]
pub extern "C" fn iLinkSetNodeCapabilities(capabilities: u32) -> u32 {
    unsafe {
        (*st()).node_capabilities = capabilities as i32;

        if ((*st()).node_capabilities as u32) & ILINK_NODE_CMC != 0 {
            ilink_enable_cmaster();
        }

        initialize_configuration_rom();
        (*st()).node_capabilities as u32
    }
}

/// `iLinkSetTrCallbackHandler` (`void *function`, returns the previous).
#[no_mangle]
pub extern "C" fn iLinkSetTrCallbackHandler(function: *mut c_void) -> *mut c_void {
    unsafe {
        let old = (*st()).callback_function;
        (*st()).callback_function = if function.is_null() {
            None
        } else {
            Some(core::mem::transmute::<*mut c_void, TrCallback>(function))
        };
        match old {
            None => core::ptr::null_mut(),
            Some(f) => f as *mut c_void,
        }
    }
}

/// `iLinkGetGenerationNumber`.
#[no_mangle]
pub extern "C" fn iLinkGetGenerationNumber() -> i32 {
    unsafe { (*st()).generation_number }
}

/// `iLinkGetLocalNodeID`.
#[no_mangle]
pub extern "C" fn iLinkGetLocalNodeID() -> i32 {
    unsafe { (*st()).local_node_id as i32 }
}

/// `iLinkGetNodeCount`.
#[no_mangle]
pub extern "C" fn iLinkGetNodeCount() -> i32 {
    unsafe { (*st()).n_nodes }
}

/// `iLinkTrAlloc`: reserve a transaction context for a remote node.
#[no_mangle]
pub extern "C" fn iLinkTrAlloc(node_id: u16, speed: u8) -> i32 {
    unsafe {
        if node_id != (*st()).local_node_id {
            let mut i: u32 = 0;
            while i < MAX_CONCURRENT_TRANSACTIONS as u32 {
                let c = ctx_mut(i as usize);
                if c.is_connected == 0 {
                    c.node_id = node_id;
                    c.generation_number = (*st()).generation_number;
                    c.is_connected = 1;
                    iLinkSetNodeTrSpeed(i as i32, speed);
                    break;
                }
                i += 1;
            }
            if i == MAX_CONCURRENT_TRANSACTIONS as u32 {
                -1002
            } else {
                i as i32
            }
        } else {
            -1
        }
    }
}

/// `iLinkTrFree`.
#[no_mangle]
pub extern "C" fn iLinkTrFree(tr_context: i32) {
    unsafe {
        (*ctx(tr_context as usize)).is_connected = 0;
    }
}

/// `iLinkTrWrite`: write 4 bytes (quadlet, UBUF) or more (block, PHT).
#[no_mangle]
pub extern "C" fn iLinkTrWrite(
    tr_context: i32,
    offset_high: u16,
    offset_low: u32,
    buffer: *mut c_void,
    n_bytes: u32,
) -> i32 {
    unsafe {
        if n_bytes == 4 {
            ilink_write_req(ctx(tr_context as usize), offset_high, offset_low, buffer, n_bytes)
        } else {
            ilink_write_pht_req(
                ctx(tr_context as usize),
                offset_high,
                offset_low,
                buffer,
                n_bytes,
            )
        }
    }
}

/// `iLinkTrRead`: read 4 bytes (quadlet, UBUF) or more (block, PHT).
#[no_mangle]
pub extern "C" fn iLinkTrRead(
    tr_context: i32,
    offset_high: u16,
    offset_low: u32,
    buffer: *mut c_void,
    n_bytes: u32,
) -> i32 {
    unsafe {
        if n_bytes == 4 {
            ilink_read_req(ctx(tr_context as usize), offset_high, offset_low, buffer, n_bytes)
        } else {
            ilink_read_pht_req(
                ctx(tr_context as usize),
                offset_high,
                offset_low,
                buffer,
                n_bytes,
            )
        }
    }
}

/// `iLinkCalculateCRC16`.
#[no_mangle]
pub extern "C" fn iLinkCalculateCRC16(data: *mut c_void, n_quads: u32) -> u16 {
    ilink_calculate_crc16(data, n_quads)
}

/// `iLinkAddCROMUnit`.
#[no_mangle]
pub extern "C" fn iLinkAddCROMUnit(data: *mut u32, n_quads: u32) -> i32 {
    unsafe { ilink_add_crom_unit(data, n_quads) }
}

/// `iLinkDeleteCROMUnit`.
#[no_mangle]
pub extern "C" fn iLinkDeleteCROMUnit(id: u32) {
    unsafe {
        ilink_delete_crom_unit(id);
    }
}

/// `iLinkGetNodeCapabilities`.
#[no_mangle]
pub extern "C" fn iLinkGetNodeCapabilities(node_id: u16) -> i32 {
    unsafe { ilink_get_node_capabilities(node_id) }
}

/// `iLinkGetNodeMaxSpeed`.
#[no_mangle]
pub extern "C" fn iLinkGetNodeMaxSpeed(node_id: u16) -> i32 {
    unsafe { ilink_get_node_max_speed(node_id) }
}

/// `iLinkGetNodeTrSpeed`.
#[no_mangle]
pub extern "C" fn iLinkGetNodeTrSpeed(tr_context: i32) -> i32 {
    unsafe {
        let mut current_speed = -1;
        let mut i = 0;
        while i < 3 {
            if speed_code(i) == (*ctx(tr_context as usize)).speed {
                current_speed = i as i32;
                break;
            }
            i += 1;
        }
        current_speed
    }
}

/// `iLinkSetNodeTrSpeed`.
#[no_mangle]
pub extern "C" fn iLinkSetNodeTrSpeed(tr_context: i32, mut speed: u8) -> i32 {
    unsafe {
        let result = iLinkGetNodeTrSpeed(tr_context);

        // Chip bug workaround: the console as root node is limited to
        // S100.
        if (*st()).is_bus_root != 0 {
            speed = S100;
        }

        (*ctx(tr_context as usize)).speed = if speed as usize > MAX_SPEED_INDEX {
            speed_code(MAX_SPEED_INDEX)
        } else {
            speed_code(speed as usize)
        };

        result
    }
}

/// `iLinkFindUnit`.
#[no_mangle]
pub extern "C" fn iLinkFindUnit(
    unit_in_list: i32,
    unit_spec: u32,
    unit_sw_version: u32,
) -> i32 {
    unsafe { ilink_find_unit(unit_in_list, unit_spec, unit_sw_version) }
}

/// `iLinkReadCROM`.
#[no_mangle]
pub extern "C" fn iLinkReadCROM(
    node_id: u16,
    offset: u32,
    n_quads: u32,
    buffer: *mut u32,
) -> i32 {
    unsafe { ilink_read_crom(node_id, offset, n_quads, buffer) }
}

/// `iLinkGetLocalNodeEUI64`.
#[no_mangle]
pub extern "C" fn iLinkGetLocalNodeEUI64() -> u64 {
    unsafe { (*st()).console_guid }
}

// ---- module entry / exit ---------------------------------------------

extern "C" {
    static _exp_iLinkman: IrxExportTable;
}

#[inline(never)]
fn exp_ptr() -> *const IrxExportTable {
    core::hint::black_box(unsafe { core::ptr::addr_of!(_exp_iLinkman) })
}

/// Empty export slot (`_retonly`).
#[no_mangle]
pub extern "C" fn _retonly() {}

/// `_exit`: shut the hardware down and release the library entries.
#[no_mangle]
pub extern "C" fn _exit(_argc: i32, _argv: *mut *mut u8) -> i32 {
    unsafe {
        ReleaseLibraryEntries(exp_ptr());
        let mut result: i32 = 0;
        DisableIntr(IOP_IRQ_ILINK, &mut result);
        ReleaseIntrHandler(IOP_IRQ_ILINK, core::ptr::null(), core::ptr::null_mut());
        TerminateThread((*st()).ubuf_thread_id);
        DeleteThread((*st()).ubuf_thread_id);
        DeleteSema((*st()).ubuf_tx_sema);
        DeleteEventFlag((*st()).intr_event_flag);
        ilink_shutdown_hw();

        // Free the memory allocated for storing the configuration ROM.
        ilink_free((*st()).configuration_rom as *mut c_void);
    }

    MODULE_RESIDENT_END
}

/// Upstream `_start(int argc, char *argv[])`.
fn module_start() -> i32 {
    unsafe {
        if get_bios_version() > 0x160 {
            printf(unsupported_console_msg());
            return MODULE_NO_RESIDENT_END;
        }

        ilink_disable_intr();

        let result = ilink_reset_hw();
        if result < 0 {
            return MODULE_NO_RESIDENT_END;
        }

        ilink_hw_initialize();

        for b in (*st()).console_model_name.iter_mut() {
            *b = 0;
        }
        (*st()).console_guid = 0;
        get_console_ids(
            &mut (*st()).console_guid as *mut u64,
            (*st()).console_model_name.as_mut_ptr(),
        );

        initialize_configuration_rom();

        (*st()).callback_function = None;
        (*st()).intr_event_flag = CreateEventFlag(
            event_flag_params() as *const c_void,
        );
        (*st()).ubuf_tx_sema = create_mutex(IOP_MUTEX_UNLOCKED);

        let mut thread_data = prussia_iop_kernel::thread::IopThread {
            attr: TH_C,
            option: 0,
            func: ubuf_thread as *const c_void,
            stack_size: 0x350,
            priority: 0x60,
        };

        (*st()).ubuf_thread_id =
            CreateThread(&mut thread_data as *mut _ as *mut c_void);
        StartThread((*st()).ubuf_thread_id, core::ptr::null_mut());

        RegisterIntrHandler(
            IOP_IRQ_ILINK,
            1,
            ilink_intr_handler as *const c_void,
            core::ptr::null_mut(),
        );
        EnableIntr(IOP_IRQ_ILINK);

        for i in 0..MAX_CONCURRENT_TRANSACTIONS {
            (*st()).transaction_contexts[i].is_connected = 0;
        }

        if RegisterLibraryEntries(exp_ptr()) != 0 {
            MODULE_NO_RESIDENT_END
        } else {
            MODULE_RESIDENT_END
        }
    }
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(_argc: i32, _argv: *mut *mut u8) -> i32 {
    module_start()
}

core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_iLinkman\n",
    "_exp_iLinkman:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"iLinkman\"\n",
    ".word _start\n",
    ".word _retonly\n",
    ".word _exit\n",
    ".word _retonly\n",
    ".word iLinkEnableSBus\n",
    ".word iLinkDisableSBus\n",
    ".word iLinkResetSBus\n",
    ".word iLinkSetNodeCapabilities\n",
    ".word iLinkSetTrCallbackHandler\n",
    ".word iLinkGetGenerationNumber\n",
    ".word iLinkGetLocalNodeID\n",
    ".word iLinkGetNodeCount\n",
    ".word iLinkTrAlloc\n",
    ".word iLinkTrFree\n",
    ".word iLinkTrWrite\n",
    ".word iLinkTrRead\n",
    ".word iLinkCalculateCRC16\n",
    ".word iLinkAddCROMUnit\n",
    ".word iLinkDeleteCROMUnit\n",
    ".word iLinkGetNodeCapabilities\n",
    ".word iLinkGetNodeMaxSpeed\n",
    ".word iLinkGetNodeTrSpeed\n",
    ".word iLinkSetNodeTrSpeed\n",
    ".word iLinkFindUnit\n",
    ".word iLinkReadCROM\n",
    ".word iLinkGetLocalNodeEUI64\n",
);
