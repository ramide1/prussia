//! SIFCMD transport: packet buffers, DMAC SIF0 receive handler, command
//! dispatch and `sceSifSendCmd`. Port of ps2sdk `sifcmd.c` (client side).

use crate::{uncached, Result, SifError, E_PKT_SEND};
use core::ptr;
use prussia_kernel::handlers::{
    add_dmac_handler, enable_dmac, remove_dmac_handler, DmacHandlerRegistration as DmacReg,
};
use prussia_kernel::sifdma;
use prussia_kernel::InInterrupt;

/// DMAC channel for SIF0 (`DMAC_SIF0` in ps2sdk's kernel.h enum:
/// VIF0=0, VIF1=1, GIF=2, FROM_IPU=3, TO_IPU=4, SIF0=5, SIF1=6, SIF2=7,
/// FROM_SPR=8, TO_SPR=9).
const DMAC_SIF0: i32 = 5;
/// Command packet total size.
const CMD_PACKET_MAX: usize = 128;
/// Maximum packet data payload.
const CMD_PACKET_DATA_MAX: usize = 112;
/// System command ids are ORed with this.
pub(crate) const CMD_ID_SYSTEM: i32 = 0x8000_0000u32 as i32;

const DMAC_COMM_STAT: usize = 0x1000_e010;
const DMAC_SIF0_CHCR: usize = 0x1000_c000;

/// `SIF_CMD_CHANGE_SADDR`
pub const CMD_CHANGE_SADDR: i32 = CMD_ID_SYSTEM;
/// `SIF_CMD_SET_SREG`
pub const CMD_SET_SREG: i32 = CMD_ID_SYSTEM | 1;
/// `SIF_CMD_INIT_CMD`
pub const CMD_INIT_CMD: i32 = CMD_ID_SYSTEM | 2;
/// `SIF_CMD_RESET_CMD`
pub const CMD_RESET_CMD: i32 = CMD_ID_SYSTEM | 3;
/// `SIF_CMD_RPC_END`
pub const CMD_RPC_END: i32 = CMD_ID_SYSTEM | 8;
/// `SIF_CMD_RPC_BIND`
pub const CMD_RPC_BIND: i32 = CMD_ID_SYSTEM | 9;
/// `SIF_CMD_RPC_CALL`
pub const CMD_RPC_CALL: i32 = CMD_ID_SYSTEM | 10;
/// `SIF_CMD_RPC_RDATA`
pub const CMD_RPC_RDATA: i32 = CMD_ID_SYSTEM | 12;

/// SREG index for RPCINIT.
pub const SREG_RPCINIT: usize = 0;

/// `SifCmdHeader_t`: psize/dsize bitfield word, dest, cid, opt.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct SifCmdHeader {
    /// `psize` (bits 0..8) | `dsize` (bits 8..32).
    pub word0: u32,
    /// Destination address for payload, or null.
    pub dest: *mut core::ffi::c_void,
    /// Command id (function number).
    pub cid: i32,
    /// Free-use option word.
    pub opt: u32,
}

const _: () = assert!(core::mem::size_of::<SifCmdHeader>() == 16);

impl SifCmdHeader {
    /// Packet size field.
    pub fn psize(&self) -> u32 {
        self.word0 & 0xff
    }
    /// Payload size field.
    pub fn dsize(&self) -> u32 {
        self.word0 >> 8
    }
    /// Set psize/dsize fields.
    pub fn set_sizes(&mut self, psize: usize, dsize: usize) {
        self.word0 = (psize as u32 & 0xff) | (((dsize as u32) & 0xff_ffff) << 8);
    }
}

/// Command handler invoked from the SIF0 DMAC handler with the packet
/// copied to handler stack storage.
pub type CmdHandler = fn(&mut InInterrupt, *mut core::ffi::c_void, *mut core::ffi::c_void);

#[repr(C)]
#[derive(Clone, Copy)]
struct SysHandlerData {
    handler: Option<CmdHandler>,
    harg: *mut core::ffi::c_void,
    unknown08: *mut core::ffi::c_void,
}

const EMPTY_HANDLER: SysHandlerData = SysHandlerData {
    handler: None,
    harg: ptr::null_mut(),
    unknown08: ptr::null_mut(),
};

#[repr(C, align(64))]
struct CmdData {
    pktbuf: *mut core::ffi::c_void,
    _unused: *mut core::ffi::c_void,
    iopbuf: *mut core::ffi::c_void,
    sys_handlers: *mut SysHandlerData,
    nr_sys_handlers: u32,
    usr_handlers: *mut core::ffi::c_void,
    nr_usr_handlers: u32,
    sregs: *mut i32,
}

#[repr(align(64))]
struct AlignedBuf<const N: usize>([u8; N]);

#[repr(C, align(64))]
struct CaPkt {
    header: SifCmdHeader,
    buf: *mut core::ffi::c_void,
}

static mut PKTBUF: AlignedBuf<CMD_PACKET_MAX> = AlignedBuf([0; CMD_PACKET_MAX]);
static mut SIF_UNUSED: AlignedBuf<64> = AlignedBuf([0; 64]);
static mut SYS_HANDLERS: [SysHandlerData; 32] = [EMPTY_HANDLER; 32];
static mut SREGS: [i32; 32] = [0; 32];
static mut CMD_DATA: CmdData = CmdData {
    pktbuf: ptr::null_mut(),
    _unused: ptr::null_mut(),
    iopbuf: ptr::null_mut(),
    sys_handlers: ptr::null_mut(),
    nr_sys_handlers: 0,
    usr_handlers: ptr::null_mut(),
    nr_usr_handlers: 0,
    sregs: ptr::null_mut(),
};
static mut CA_PKT: CaPkt = CaPkt {
    header: SifCmdHeader {
        word0: 0,
        dest: ptr::null_mut(),
        cid: 0,
        opt: 0,
    },
    buf: ptr::null_mut(),
};
static mut SIF0_REG: Option<DmacReg> = None;
static mut INITED: bool = false;

fn pktbuf_uncached() -> *mut u8 {
    uncached(unsafe { ptr::addr_of_mut!(PKTBUF.0) as *mut u8 })
}

fn cmd_data_mut() -> &'static mut CmdData {
    unsafe { &mut *ptr::addr_of_mut!(CMD_DATA) }
}

fn change_addr(_token: &mut InInterrupt, packet: *mut core::ffi::c_void, harg: *mut core::ffi::c_void) {
    let cd = harg as *mut CmdData;
    let buf = unsafe { *(packet as *const usize).add(2) };
    unsafe {
        (*cd).iopbuf = buf as *mut core::ffi::c_void;
    }
}

fn set_sreg_handler(_token: &mut InInterrupt, packet: *mut core::ffi::c_void, harg: *mut core::ffi::c_void) {
    let cd = harg as *mut CmdData;
    let sreg = unsafe { *(packet as *const u32).add(4) } as usize;
    let val = unsafe { *(packet as *const i32).add(5) };
    if sreg < 32 {
        unsafe {
            *(*cd).sregs.add(sreg) = val;
        }
    }
}

fn sif0_handler(token: &mut InInterrupt, _channel: i32, _user: *mut core::ffi::c_void) -> i32 {
    // EI() at entry, like ps2sdk's _SifCmdIntHandler.
    prussia_rt::interrupts::enable();
    let pktbuf = pktbuf_uncached();
    let word0 = unsafe { ptr::read_volatile(pktbuf as *const u32) };
    let size = (word0 & 0xff) as usize;
    if size == 0 {
        prussia_rt::interrupts::enable();
        return 0;
    }
    // Clear psize in the source buffer, copy quads to stack, re-arm chain.
    unsafe { ptr::write_volatile(pktbuf as *mut u32, word0 & !0xff) };
    let quads = (size + 30) >> 4;
    let copy_len = core::cmp::min(quads * 16, CMD_PACKET_MAX);
    let mut packet = [0u8; CMD_PACKET_MAX];
    unsafe {
        ptr::copy_nonoverlapping(pktbuf, packet.as_mut_ptr(), copy_len);
    }
    sifdma::i_set_dchain(token);
    let cid = unsafe { *(packet.as_ptr().add(8) as *const i32) };
    let id = (cid as u32 & !(CMD_ID_SYSTEM as u32)) as usize;
    if cid & CMD_ID_SYSTEM != 0 {
        if id < 32 {
            let (handler, harg) = unsafe {
                let h = &SYS_HANDLERS[id];
                (h.handler, h.harg)
            };
            if let Some(h) = handler {
                h(token, packet.as_mut_ptr() as *mut core::ffi::c_void, harg);
            }
        }
    }
    // User handlers are unused in V1 (EE is RPC client only).
    prussia_rt::interrupts::enable();
    0
}

/// Register a system command handler by numeric id (0..32).
pub fn add_sys_handler(id: usize, handler: CmdHandler, harg: *mut core::ffi::c_void) {
    prussia_rt::interrupts::free(|| unsafe {
        SYS_HANDLERS[id].handler = Some(handler);
        SYS_HANDLERS[id].harg = harg;
    });
}

/// Read a software register (SREG).
pub fn get_sreg(index: usize) -> i32 {
    unsafe { SREGS[index] }
}

/// Write a software register (SREG).
pub fn set_sreg(index: usize, val: i32) {
    unsafe { SREGS[index] = val };
}

fn read32(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}

fn write32(addr: usize, val: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, val) }
}

/// Initialise SIFCMD (`sceSifInitCmd`).
pub fn init() -> Result<()> {
    if unsafe { INITED } {
        return Ok(());
    }
    let reg = prussia_rt::interrupts::free(|| {
        let cd = cmd_data_mut();
        cd.pktbuf = pktbuf_uncached() as *mut core::ffi::c_void;
        cd._unused = uncached(unsafe { ptr::addr_of_mut!(SIF_UNUSED.0) as *mut u8 }) as *mut core::ffi::c_void;
        cd.sys_handlers = unsafe { ptr::addr_of_mut!(SYS_HANDLERS) as *mut SysHandlerData };
        cd.nr_sys_handlers = 32;
        cd.usr_handlers = ptr::null_mut();
        cd.nr_usr_handlers = 0;
        cd.sregs = unsafe { ptr::addr_of_mut!(SREGS) as *mut i32 };
        for h in unsafe { SYS_HANDLERS.iter_mut() } {
            *h = EMPTY_HANDLER;
        }
        unsafe { SREGS = [0; 32] };
        unsafe {
            SYS_HANDLERS[0].handler = Some(change_addr);
            SYS_HANDLERS[0].harg = ptr::addr_of_mut!(CMD_DATA) as *mut core::ffi::c_void;
            SYS_HANDLERS[1].handler = Some(set_sreg_handler);
            SYS_HANDLERS[1].harg = ptr::addr_of_mut!(CMD_DATA) as *mut core::ffi::c_void;
        }
        // Register DMAC handler after basic state is ready.
        add_dmac_handler(DMAC_SIF0, sif0_handler, 0, ptr::null_mut()).ok()
    });
    let Some(reg) = reg else {
        return Err(SifError(-1));
    };
    unsafe {
        SIF0_REG = Some(reg);
        INITED = true;
    }
    prussia_kernel::flush_cache(0);
    if read32(DMAC_COMM_STAT) & 0x20 != 0 {
        write32(DMAC_COMM_STAT, 0x20);
    }
    if read32(DMAC_SIF0_CHCR) & 0x100 == 0 {
        sifdma::set_dchain();
    }
    let _ = enable_dmac(DMAC_SIF0);

    let mut iopbuf = sifdma::get_reg(sifdma::sysreg::SUBADDR) as usize as *mut core::ffi::c_void;
    let ca = unsafe { ptr::addr_of_mut!(CA_PKT) };
    if !iopbuf.is_null() {
        unsafe {
            (*ca).buf = pktbuf_uncached() as *mut core::ffi::c_void;
            (*ca).header.set_sizes(core::mem::size_of::<CaPkt>(), 0);
            (*ca).header.cid = CMD_CHANGE_SADDR;
            (*ca).header.dest = ptr::null_mut();
        }
        cmd_data_mut().iopbuf = iopbuf;
        send_cmd(CMD_CHANGE_SADDR, ca as *mut u8, core::mem::size_of::<CaPkt>(), None, None)?;
        // Also re-send INIT_CMD with opt=0: the IOP handler then sets
        // eventflag bit 0x100, which late-loaded modules (padman, sdrdrv,
        // our test module) block on in sceSifInitCmd. The BIOS-era bit was
        // already consumed by ROM modules' waits, so without this their
        // RPC threads hang forever (verified on PCSX2). Harmless otherwise.
        unsafe {
            (*ca).header.opt = 0;
            (*ca).header.set_sizes(core::mem::size_of::<CaPkt>(), 0);
            (*ca).header.cid = CMD_INIT_CMD;
            (*ca).header.dest = ptr::null_mut();
            (*ca).buf = pktbuf_uncached() as *mut core::ffi::c_void;
        }
        send_cmd(CMD_INIT_CMD, ca as *mut u8, core::mem::size_of::<CaPkt>(), None, None)?;
    } else {
        while sifdma::get_reg(sifdma::sysreg::REG_SMFLAG) & 0x20000 == 0 {}
        iopbuf = sifdma::get_reg(sifdma::sysreg::REG_SUBADDR) as usize as *mut core::ffi::c_void;
        sifdma::set_reg(sifdma::sysreg::SUBADDR, iopbuf as i32);
        sifdma::set_reg(sifdma::sysreg::MAINADDR, unsafe { ptr::addr_of_mut!(CMD_DATA) as i32 });
        unsafe {
            (*ca).header.opt = 0;
            (*ca).header.set_sizes(core::mem::size_of::<CaPkt>(), 0);
            (*ca).header.cid = CMD_INIT_CMD;
            (*ca).header.dest = ptr::null_mut();
            (*ca).buf = pktbuf_uncached() as *mut core::ffi::c_void;
        }
        cmd_data_mut().iopbuf = iopbuf;
        send_cmd(CMD_INIT_CMD, ca as *mut u8, core::mem::size_of::<CaPkt>(), None, None)?;
    }
    Ok(())
}

/// Tear down SIFCMD (`sceSifExitCmd`).
pub fn exit() {
    let reg = unsafe {
        let r = SIF0_REG.take();
        INITED = false;
        r
    };
    if let Some(r) = reg {
        let _ = prussia_kernel::handlers::disable_dmac(DMAC_SIF0);
        let _ = remove_dmac_handler(r);
    }
}

/// Re-send the INIT_CMD system packets: opt=1 sets IOP system-flag bit
/// 0x800 that `sceSifInitRpc` waits on, opt=0 sets bit 0x100 that
/// `sceSifInitCmd` waits on. Late-loaded IOP modules block on both, and
/// the boot-time bits were consumed long ago on PCSX2. Call right
/// before (and/or after) loading an IOP module via bootstrap.
pub fn reinit_hint() {
    let ca = unsafe { ptr::addr_of_mut!(CA_PKT) };
    for opt in [1u32, 0u32] {
        unsafe {
            (*ca).header.opt = opt;
            (*ca).header.set_sizes(core::mem::size_of::<CaPkt>(), 0);
            (*ca).header.cid = CMD_INIT_CMD;
            (*ca).header.dest = ptr::null_mut();
            (*ca).buf = pktbuf_uncached() as *mut core::ffi::c_void;
        }
        let _ = send_cmd(CMD_INIT_CMD, ca as *mut u8, core::mem::size_of::<CaPkt>(), None, None);
    }
}

/// Send a SIF command packet, optionally with an extra DMA payload
/// (`(src, dest, size)`; dest is an IOP address). `token` selects the
/// interrupt-context DMA variant.
pub fn send_cmd(
    cid: i32,
    packet: *mut u8,
    pktsize: usize,
    extra: Option<(*const u8, usize, usize)>,
    token: Option<&InInterrupt>,
) -> Result<()> {
    if pktsize > CMD_PACKET_DATA_MAX {
        return Err(SifError(E_PKT_SEND));
    }
    let (extra_size, extra_dest) = match extra {
        Some((_, d, s)) if s > 0 => (s, d),
        _ => (0, 0),
    };
    unsafe {
        let header = packet as *mut SifCmdHeader;
        (*header).set_sizes(pktsize, extra_size);
        (*header).cid = cid;
        (*header).dest = extra_dest as *mut core::ffi::c_void;
    }
    let iopbuf = cmd_data_mut().iopbuf as usize;
    let mut dmat = [
        sifdma::SifDmaTransfer {
            src: 0,
            dest: 0,
            size: 0,
            attr: 0,
        },
        sifdma::SifDmaTransfer {
            src: 0,
            dest: 0,
            size: 0,
            attr: 0,
        },
    ];
    let mut count = 0;
    if let Some((src, dest, size)) = extra {
        if size > 0 {
            // Interrupt-context sends (RPC_RDATA replies) must use
            // the `i` cache syscall variant: the plain FlushCache
            // syscall is not interrupt-safe on the real EE kernel
            // (the RDATA payload path is only exercised by IOP
            // servers that pull EE->IOP data, e.g. fileio write).
            match token {
                Some(t) => prussia_kernel::i_sync_dcache(t, src, unsafe { src.add(size) }),
                None => prussia_kernel::sync_dcache(src, unsafe { src.add(size) }),
            }
            dmat[count] = sifdma::SifDmaTransfer {
                src: src as usize,
                dest,
                size: size as i32,
                attr: 0,
            };
            count += 1;
        }
    }
    dmat[count] = sifdma::SifDmaTransfer {
        src: packet as usize,
        dest: iopbuf,
        size: pktsize as i32,
        attr: 0x40 | 0x04, // SIF_DMA_ERT | SIF_DMA_INT_O
    };
    count += 1;
    match token {
        Some(t) => prussia_kernel::i_sync_dcache(t, packet, unsafe { packet.add(pktsize) }),
        None => prussia_kernel::sync_dcache(packet, unsafe { packet.add(pktsize) }),
    }
    let ret = match token {
        Some(t) => sifdma::i_set_dma(t, &dmat[..count]),
        None => sifdma::set_dma(&dmat[..count]),
    };
    match ret {
        Ok(id) if id != 0 => Ok(()),
        _ => Err(SifError(E_PKT_SEND)),
    }
}
