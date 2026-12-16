//! `Netcnf_Interface` IOP module (ps2sdk
//! `iop/network/netcnfif` port, v2.30 / SDK 3.1.0 based):
//! the EE RPC front-end to the netcnf library (SID
//! `0x80001101`).
//!
//! A worker thread registers the RPC server; commands
//! 0..11/15/100..103 mirror the EE-side `sceNetCnf*`
//! operations (count/list/load/add/edit/delete/latest/
//! delete-all/capacity/conv-A2S/check-special-provider and
//! the callback-file layer that re-enters the EE through
//! RPC 12/13/14), translating between the wire structs
//! (`sceNetcnfifData_t`/`sceNetcnfifList_t`) and the libpfs-style
//! `sceNetCnfEnv_t` trees. List/data payloads are pushed to
//! the EE with `sceSifSetDma` from the heap.
//!
//! Transliterated from ps2sdk `netcnfif.c` (Academic Free
//! License 2.0). Deviations (documented): the case-103 dev
//! dereference is null-guarded; `put_ns` with an unsupported
//! count returns `-1` (upstream writes through a null-ish
//! index); display-name concatenation is bounded; the
//! module-info `newflags` tweak is skipped (not passed to
//! `iop_main`). Upstream quirks kept: `sizeof(ptr)` (4) as
//! the ConvS2A length in `get_attach`, and `dup_string`
//! called on the whole data struct for `attach_ifc` (its
//! first field, so the bytes coincide).
//!
//! Build (from this directory): `cargo build --release`, then
//! `srxfixup --irx1 --rb --allow-zero-text -e _start -o
//! netcnfif.irx target/iop/release/prussia_iop_netcnfif`.

#![no_std]
#![no_main]
#![feature(asm_experimental_arch)]

extern crate panic_halt;

use core::ffi::c_void;
use prussia_iop_kernel::imports::{
    AllocHeapMemory, CreateHeap, CreateThread, CpuResumeIntr, CpuSuspendIntr, DeleteHeap,
    DeleteThread, FreeHeapMemory, GetThreadId, RegisterLibraryEntries, ReleaseLibraryEntries,
    StartThread, TerminateThread,
};
use prussia_iop_kernel::thread::{IopThread, Thread};
use prussia_iop_rt::imports::{
    printf, sceNetCnfAddEntry, sceNetCnfAddress2String, sceNetCnfAllocMem,
    sceNetCnfCheckCapacity, sceNetCnfCheckSpecialProvider, sceNetCnfConvA2S, sceNetCnfConvS2A,
    sceNetCnfDeleteAll, sceNetCnfDeleteEntry, sceNetCnfEditEntry, sceNetCnfGetCount,
    sceNetCnfGetList, sceNetCnfInitIFC, sceNetCnfLoadEntry, sceNetCnfName2Address,
    sceNetCnfSetCallback, sceNetCnfSetLatestEntry, sceSifBindRpc, sceSifCallRpc,
    sceSifCheckStatRpc, sceSifDmaStat, sceSifInitRpc, sceSifRegisterRpc, sceSifRemoveRpc,
    sceSifRemoveRpcQueue, sceSifRpcLoop, sceSifSetDma, sceSifSetRpcQueue, SceNetCnfAddress,
    SceNetCnfCallback, SceNetCnfCommand, SceNetCnfEnv, SceNetCnfInterface, SceNetCnfList,
    SceNetCnfPair, SceNetCnfRoot, SceNetCnfRoutingEntry, SifDmaTransfer, SifRpcClientData,
    SifRpcDataQueue, SifRpcServerData,
};
use prussia_iop_rt::{irx_id, MODULE_NO_RESIDENT_END, MODULE_RESIDENT_END};

irx_id!("Netcnf_Interface", 2, 30);

/// EE list wire struct (`sceNetcnfifList_t`, aligned 16).
#[repr(C, align(16))]
struct NetcnfifList {
    typ: i32,
    stat: i32,
    sys_name: [u8; 256],
    usr_name: [u8; 256],
    padding: [i32; 14],
}

const _: () = assert!(core::mem::size_of::<NetcnfifList>() == 576);

/// EE data wire struct (`sceNetcnfifData_t`, aligned 16).
#[repr(C, align(16))]
struct NetcnfifData {
    attach_ifc: [u8; 256],
    attach_dev: [u8; 256],
    dhcp_host_name: [u8; 256],
    address: [u8; 256],
    netmask: [u8; 256],
    gateway: [u8; 256],
    dns1_address: [u8; 256],
    dns2_address: [u8; 256],
    phone_numbers1: [u8; 256],
    phone_numbers2: [u8; 256],
    phone_numbers3: [u8; 256],
    auth_name: [u8; 256],
    auth_key: [u8; 256],
    peer_name: [u8; 256],
    vendor: [u8; 256],
    product: [u8; 256],
    chat_additional: [u8; 256],
    outside_number: [u8; 256],
    outside_delay: [u8; 256],
    ifc_type: i32,
    mtu: i32,
    ifc_idle_timeout: i32,
    dev_type: i32,
    phy_config: i32,
    dialing_type: i32,
    dev_idle_timeout: i32,
    p0: i32,
    dhcp: u8,
    dns1_nego: u8,
    dns2_nego: u8,
    f_auth: u8,
    auth: u8,
    pppoe: u8,
    prc_nego: u8,
    acc_nego: u8,
    accm_nego: u8,
    p1: u8,
    p2: u8,
    p3: u8,
    p4: [i32; 5],
}

/// RPC argument block (`sceNetcnfifArg_t`).
#[repr(C)]
struct NetcnfifArg {
    data: i32,
    f_no_decode: i32,
    typ: i32,
    addr: i32,
    fname: [u8; 256],
    usr_name: [u8; 256],
    new_usr_name: [u8; 256],
}

/// `route_t` mirror.
#[repr(C)]
struct RouteRec {
    cmd: SceNetCnfCommand,
    re: SceNetCnfRoutingEntry,
}

/// `nameserver_t` mirror.
#[repr(C)]
struct NameserverRec {
    cmd: SceNetCnfCommand,
    address: SceNetCnfAddress,
}

struct Globals {
    mem_area: *mut u8,
    mem_area_size: i32,
    heap: *mut c_void,
    tid: i32,
    env: SceNetCnfEnv,
    data: NetcnfifData,
    dp: [u8; 0x100],
    rpc_buf: [i32; 1024],
    sd: SifRpcServerData,
    qd: SifRpcDataQueue,
    ns_count: i32,
    gateway: RouteRec,
    dns1: NameserverRec,
    dns2: NameserverRec,
    oldstat: i32,
    gcd: SifRpcClientData,
    gbuf: [i32; 1024],
}

const fn zero_env() -> SceNetCnfEnv {
    SceNetCnfEnv {
        dir_name: core::ptr::null(),
        arg_fname: core::ptr::null(),
        mem_base: core::ptr::null_mut(),
        mem_ptr: core::ptr::null_mut(),
        mem_last: core::ptr::null_mut(),
        req: 0,
        root: core::ptr::null_mut(),
        ifc: core::ptr::null_mut(),
        f_no_check_magic: 0,
        f_no_decode: 0,
        f_verbose: 0,
        file_err: 0,
        alloc_err: 0,
        syntax_err: 0,
        fname: core::ptr::null(),
        lno: 0,
        lbuf: [0; 1024],
        dbuf: [0; 1024],
        ac: 0,
        av: [core::ptr::null(); 11],
    }
}

const fn zero_data() -> NetcnfifData {
    NetcnfifData {
        attach_ifc: [0; 256],
        attach_dev: [0; 256],
        dhcp_host_name: [0; 256],
        address: [0; 256],
        netmask: [0; 256],
        gateway: [0; 256],
        dns1_address: [0; 256],
        dns2_address: [0; 256],
        phone_numbers1: [0; 256],
        phone_numbers2: [0; 256],
        phone_numbers3: [0; 256],
        auth_name: [0; 256],
        auth_key: [0; 256],
        peer_name: [0; 256],
        vendor: [0; 256],
        product: [0; 256],
        chat_additional: [0; 256],
        outside_number: [0; 256],
        outside_delay: [0; 256],
        ifc_type: 0,
        mtu: 0,
        ifc_idle_timeout: 0,
        dev_type: 0,
        phy_config: 0,
        dialing_type: 0,
        dev_idle_timeout: 0,
        p0: 0,
        dhcp: 0,
        dns1_nego: 0,
        dns2_nego: 0,
        f_auth: 0,
        auth: 0,
        pppoe: 0,
        prc_nego: 0,
        acc_nego: 0,
        accm_nego: 0,
        p1: 0,
        p2: 0,
        p3: 0,
        p4: [0; 5],
    }
}

const fn zero_sif_server() -> SifRpcServerData {
    // SAFETY: plain POD; zeroed is the upstream static init.
    unsafe { core::mem::zeroed() }
}
const fn zero_sif_queue() -> SifRpcDataQueue {
    unsafe { core::mem::zeroed() }
}
const fn zero_sif_client() -> SifRpcClientData {
    unsafe { core::mem::zeroed() }
}

static mut GLOBALS: Globals = Globals {
    mem_area: core::ptr::null_mut(),
    mem_area_size: 0,
    heap: core::ptr::null_mut(),
    tid: 0,
    env: zero_env(),
    data: zero_data(),
    dp: [0; 0x100],
    rpc_buf: [0; 1024],
    sd: zero_sif_server(),
    qd: zero_sif_queue(),
    ns_count: 0,
    gateway: RouteRec {
        cmd: SceNetCnfCommand {
            forw: core::ptr::null_mut(),
            back: core::ptr::null_mut(),
            code: 0,
        },
        re: SceNetCnfRoutingEntry {
            dstaddr: SceNetCnfAddress {
                reserved: 0,
                data: [0; 16],
            },
            gateway: SceNetCnfAddress {
                reserved: 0,
                data: [0; 16],
            },
            genmask: SceNetCnfAddress {
                reserved: 0,
                data: [0; 16],
            },
            flags: 0,
            mss: 0,
            window: 0,
            interface: [0; 9],
        },
    },
    dns1: NameserverRec {
        cmd: SceNetCnfCommand {
            forw: core::ptr::null_mut(),
            back: core::ptr::null_mut(),
            code: 0,
        },
        address: SceNetCnfAddress {
            reserved: 0,
            data: [0; 16],
        },
    },
    dns2: NameserverRec {
        cmd: SceNetCnfCommand {
            forw: core::ptr::null_mut(),
            back: core::ptr::null_mut(),
            code: 0,
        },
        address: SceNetCnfAddress {
            reserved: 0,
            data: [0; 16],
        },
    },
    oldstat: 0,
    gcd: zero_sif_client(),
    gbuf: [0; 1024],
};

#[inline(never)]
fn g() -> *mut Globals {
    core::hint::black_box(core::ptr::addr_of_mut!(GLOBALS))
}

#[inline(never)]
fn cstr_len(s: *const u8) -> usize {
    let mut n = 0usize;
    while unsafe { *s.add(n) } != 0 {
        n += 1;
    }
    n
}

#[inline(never)]
fn cstr_starts(s: *const u8, lit: &[u8]) -> bool {
    let mut i = 0usize;
    while i < lit.len() {
        if unsafe { *s.add(i) } != lit[i] {
            return false;
        }
        i += 1;
    }
    true
}

#[inline(never)]
fn cstr_eq(a: *const u8, b: *const u8) -> bool {
    let mut i = 0usize;
    loop {
        let (ca, cb) = unsafe { (*a.add(i), *b.add(i)) };
        if ca != cb {
            return false;
        }
        if ca == 0 {
            return true;
        }
        i += 1;
    }
}

#[inline(never)]
fn cstr_copy(dst: *mut u8, src: *const u8) {
    let mut i = 0usize;
    loop {
        let c = unsafe { *src.add(i) };
        unsafe { *dst.add(i) = c };
        if c == 0 {
            break;
        }
        i += 1;
    }
}

#[inline(never)]
fn cstr_cat(dst: *mut u8, src: *const u8) {
    let base = cstr_len(dst);
    cstr_copy(unsafe { dst.add(base) }, src);
}

#[inline(never)]
fn cstrtol(s: *const u8) -> i64 {
    let mut i = 0usize;
    let mut neg = false;
    if unsafe { *s } == b'-' {
        neg = true;
        i += 1;
    }
    let mut val: i64 = 0;
    loop {
        let c = unsafe { *s.add(i) };
        if c.is_ascii_digit() {
            val = val * 10 + (c - b'0') as i64;
            i += 1;
        } else {
            break;
        }
    }
    if neg {
        -val
    } else {
        val
    }
}

// --- heap ---

#[inline(never)]
fn my_create_heap() -> i32 {
    if !unsafe { (*g()).heap }.is_null() {
        return -2;
    }
    let h = unsafe { CreateHeap(1024, 1) };
    unsafe { (*g()).heap = h };
    if h.is_null() {
        -1
    } else {
        0
    }
}

#[inline(never)]
fn my_alloc(size: i32) -> *mut u8 {
    if size <= 0 {
        return core::ptr::null_mut();
    }
    unsafe { AllocHeapMemory((*g()).heap, size as usize) as *mut u8 }
}

#[inline(never)]
fn my_free(ptr: *mut u8) {
    if !ptr.is_null() {
        unsafe { FreeHeapMemory((*g()).heap, ptr as *mut c_void) };
    }
}

#[inline(never)]
fn my_delete_heap() {
    unsafe {
        DeleteHeap((*g()).heap);
        (*g()).heap = core::ptr::null_mut();
    }
}

// --- DMA to EE ---

#[inline(never)]
fn send_ee(data: u32, addr: u32, size: u32) -> i32 {
    let mut dmat = SifDmaTransfer {
        src: data as *mut u8,
        dest: addr as *mut u8,
        size: ((size & !0x3F).wrapping_add(if size & 0x3F != 0 { 64 } else { 0 })) as i32,
        attr: 0,
    };
    let mut dmatid: i32 = 0;
    while dmatid == 0 {
        unsafe {
            CpuSuspendIntr(core::ptr::addr_of_mut!((*g()).oldstat));
            dmatid = sceSifSetDma(&dmat, 1);
            CpuResumeIntr((*g()).oldstat);
        }
        let _ = &mut dmat;
    }
    dmatid
}

#[inline(never)]
fn dma_check(id: i32) -> i32 {
    unsafe { sceSifDmaStat(id) }
}

// --- data translation ---

#[inline(never)]
fn data_init(data: *mut NetcnfifData) {
    unsafe {
        core::ptr::write_bytes(data as *mut u8, 0, core::mem::size_of::<NetcnfifData>());
        (*data).ifc_type = -1;
        (*data).mtu = -1;
        (*data).ifc_idle_timeout = -1;
        (*data).dev_type = -1;
        (*data).phy_config = -1;
        (*data).dialing_type = -1;
        (*data).dev_idle_timeout = -1;
        (*data).dhcp = 0xFF;
        (*data).dns1_nego = 0xFF;
        (*data).dns2_nego = 0xFF;
        (*data).f_auth = 0;
        (*data).auth = 4;
        (*data).pppoe = 0xFF;
        (*data).prc_nego = 0xFF;
        (*data).acc_nego = 0xFF;
        (*data).accm_nego = 0xFF;
    }
}

#[inline(never)]
fn env_init(env: *mut SceNetCnfEnv, mem_area: *mut u8, size: i32, f_no_decode: i32) {
    unsafe {
        core::ptr::write_bytes(env as *mut u8, 0, core::mem::size_of::<SceNetCnfEnv>());
        (*env).mem_ptr = mem_area as *mut c_void;
        (*env).mem_base = mem_area as *mut c_void;
        (*env).mem_last = mem_area.add(size as usize) as *mut c_void;
        (*env).f_no_decode = f_no_decode;
    }
}

#[inline(never)]
fn get_cmd(data: *mut NetcnfifData, p: *mut SceNetCnfCommand, ns_count: *mut i32) -> i32 {
    unsafe {
        match (*p).code {
            1 => {
                let retres = match *ns_count {
                    0 => sceNetCnfAddress2String(
                        (*data).dns1_address.as_mut_ptr(),
                        256,
                        &(*(p as *const NameserverRec)).address,
                    ),
                    1 => sceNetCnfAddress2String(
                        (*data).dns2_address.as_mut_ptr(),
                        256,
                        &(*(p as *const NameserverRec)).address,
                    ),
                    _ => return 0,
                };
                *ns_count += 1;
                retres
            }
            3 => sceNetCnfAddress2String(
                (*data).gateway.as_mut_ptr(),
                256,
                &(*(p as *const RouteRec)).re.gateway,
            ),
            _ => 0,
        }
    }
}

#[inline(never)]
fn get_attach(data: *mut NetcnfifData, p: *mut SceNetCnfInterface, typ: i32) -> i32 {
    let mut cmd: i32 = 0;
    match typ {
        1 => unsafe {
            (*data).ifc_type = (*p).typ;
            (*data).dhcp = (*p).dhcp;
            if !(*p).dhcp_host_name.is_null() {
                cstr_copy((*data).dhcp_host_name.as_mut_ptr(), (*p).dhcp_host_name);
            }
            if !(*p).address.is_null() {
                cstr_copy((*data).address.as_mut_ptr(), (*p).address);
            }
            if !(*p).netmask.is_null() {
                cstr_copy((*data).netmask.as_mut_ptr(), (*p).netmask);
            }
            (*g()).ns_count = 0;
            let mut cmd_head = (*p).cmd_head;
            while !cmd_head.is_null() {
                cmd = get_cmd(data, cmd_head, core::ptr::addr_of_mut!((*g()).ns_count));
                if cmd < 0 {
                    return cmd;
                }
                cmd_head = (*cmd_head).forw;
            }
            let mut i = 0usize;
            while i < 10 {
                if !(*p).phone_numbers[i].is_null() {
                    match i {
                        0 => cstr_copy((*data).phone_numbers1.as_mut_ptr(), (*p).phone_numbers[i]),
                        1 => cstr_copy((*data).phone_numbers2.as_mut_ptr(), (*p).phone_numbers[i]),
                        2 => cstr_copy((*data).phone_numbers3.as_mut_ptr(), (*p).phone_numbers[i]),
                        _ => {}
                    }
                }
                i += 1;
            }
            if !(*p).auth_name.is_null() {
                cstr_copy((*data).auth_name.as_mut_ptr(), (*p).auth_name);
            }
            if !(*p).auth_key.is_null() {
                cstr_copy((*data).auth_key.as_mut_ptr(), (*p).auth_key);
            }
            if !(*p).peer_name.is_null() {
                cstr_copy((*data).peer_name.as_mut_ptr(), (*p).peer_name);
            }
            (*data).dns1_nego = (*p).want.dns1_nego;
            (*data).dns2_nego = (*p).want.dns2_nego;
            (*data).f_auth = (*p).allow.f_auth;
            (*data).auth = (*p).allow.auth;
            (*data).pppoe = (*p).pppoe;
            (*data).prc_nego = (*p).want.prc_nego;
            (*data).acc_nego = (*p).want.acc_nego;
            (*data).accm_nego = (*p).want.accm_nego;
            (*data).mtu = (*p).mtu;
            (*data).ifc_idle_timeout = (*p).idle_timeout;
        },
        2 => unsafe {
            (*data).dev_type = (*p).typ;
            if !(*p).vendor.is_null() {
                cstr_copy((*data).vendor.as_mut_ptr(), (*p).vendor);
            }
            if !(*p).product.is_null() {
                cstr_copy((*data).product.as_mut_ptr(), (*p).product);
            }
            (*data).phy_config = (*p).phy_config;
            let conv_ok = if (*p).chat_additional.is_null() {
                true
            } else {
                // Upstream passes sizeof(ptr) = 4 as the length.
                cmd = sceNetCnfConvS2A(
                    (*p).chat_additional,
                    (*data).chat_additional.as_mut_ptr(),
                    4,
                );
                cmd >= 0
            };
            if conv_ok {
                if !(*p).outside_number.is_null() {
                    cstr_copy((*data).outside_number.as_mut_ptr(), (*p).outside_number);
                }
                if !(*p).outside_delay.is_null() {
                    cstr_copy((*data).outside_delay.as_mut_ptr(), (*p).outside_delay);
                }
                (*data).dialing_type = (*p).dialing_type;
                (*data).dev_idle_timeout = (*p).idle_timeout;
            }
        },
        _ => {}
    }
    cmd
}

#[inline(never)]
fn get_net(data: *mut NetcnfifData, p: *mut SceNetCnfRoot) -> i32 {
    let mut i: i32 = 0;
    let mut pair = unsafe { (*p).pair_head };
    while !pair.is_null() {
        data_init(data);
        unsafe {
            if !(*pair).attach_ifc.is_null() {
                cstr_copy((*data).attach_ifc.as_mut_ptr(), (*pair).attach_ifc);
            }
            if !(*pair).attach_dev.is_null() {
                cstr_copy((*data).attach_dev.as_mut_ptr(), (*pair).attach_dev);
            }
            if !(*pair).ifc.is_null() {
                i = get_attach(data, (*pair).ifc, 1);
            }
            if !(*pair).dev.is_null() {
                i = get_attach(data, (*pair).dev, 2);
            }
        }
        pair = unsafe { (*pair).forw };
    }
    i
}

#[inline(never)]
fn read_env(data: *mut NetcnfifData, e: *mut SceNetCnfEnv, typ: i32) -> i32 {
    if typ == 0 {
        return get_net(data, unsafe { (*e).root });
    }
    if typ >= 0 && typ < 3 {
        return get_attach(data, unsafe { (*e).ifc }, typ);
    }
    unsafe {
        printf(
            b"[%s] unknown type (%d)\n\0".as_ptr(),
            b"sceNetcnfifReadEnv\0".as_ptr(),
            typ,
        )
    };
    0
}

#[inline(never)]
fn dup_string(e: *mut SceNetCnfEnv, str_: *const u8) -> *mut u8 {
    let len = cstr_len(str_);
    let retval = unsafe { sceNetCnfAllocMem(e, (len + 1) as i32, 0) } as *mut u8;
    if retval.is_null() {
        return retval;
    }
    cstr_copy(retval, str_);
    retval
}

#[inline(never)]
fn init_usrntcnf(ifc: *mut SceNetCnfInterface) {
    unsafe {
        (*ifc).typ = -1;
        (*ifc).dhcp = 0xFF;
        (*ifc).dhcp_host_name = core::ptr::null_mut();
        (*ifc).address = core::ptr::null_mut();
        (*ifc).netmask = core::ptr::null_mut();
        (*ifc).cmd_head = core::ptr::null_mut();
        (*ifc).cmd_tail = core::ptr::null_mut();
        let mut i = 0;
        while i < 3 {
            (*ifc).phone_numbers[i] = core::ptr::null_mut();
            i += 1;
        }
        (*ifc).want.dns1_nego = 0xFF;
        (*ifc).want.dns2_nego = 0xFF;
        (*ifc).pppoe = 0xFF;
        (*ifc).want.prc_nego = 0xFF;
        (*ifc).want.acc_nego = 0xFF;
        (*ifc).want.accm_nego = 0xFF;
        (*ifc).auth_name = core::ptr::null_mut();
        (*ifc).auth_key = core::ptr::null_mut();
        (*ifc).peer_name = core::ptr::null_mut();
        (*ifc).allow.f_auth = 0;
        (*ifc).allow.auth = 4;
        (*ifc).mtu = -1;
        (*ifc).phy_config = -1;
        (*ifc).vendor = core::ptr::null_mut();
        (*ifc).product = core::ptr::null_mut();
        (*ifc).chat_additional = core::ptr::null_mut();
        (*ifc).outside_number = core::ptr::null_mut();
        (*ifc).outside_delay = core::ptr::null_mut();
        (*ifc).dialing_type = -1;
        (*ifc).idle_timeout = -1;
    }
}

#[inline(never)]
fn check_address(s: *const u8) -> i32 {
    let mut retres = 0i32;
    let mut p = s;
    while unsafe { *p } != 0 {
        let c = unsafe { *p };
        if c != b'.' && c != b'0' {
            retres = 1;
        }
        p = unsafe { p.add(1) };
    }
    retres
}

#[inline(never)]
fn put_gw(e: *mut SceNetCnfEnv, gw: *const u8) -> i32 {
    let gw_rec = unsafe { core::ptr::addr_of_mut!((*g()).gateway) };
    unsafe {
        core::ptr::write_bytes(gw_rec as *mut u8, 0, core::mem::size_of::<RouteRec>());
        (*gw_rec).cmd.code = 3;
        (*gw_rec).cmd.back = (*(*e).ifc).cmd_tail;
        if !(*gw_rec).cmd.back.is_null() {
            (*(*gw_rec).cmd.back).forw = &mut (*gw_rec).cmd;
        } else {
            (*(*e).ifc).cmd_head = &mut (*gw_rec).cmd;
        }
        (*gw_rec).cmd.forw = core::ptr::null_mut();
        (*(*e).ifc).cmd_tail = &mut (*gw_rec).cmd;
    }
    let mut retres: i32;
    if !gw.is_null() {
        retres = unsafe { sceNetCnfName2Address(&mut (*gw_rec).re.dstaddr, core::ptr::null()) };
        if retres < 0 {
            return retres;
        }
        retres = unsafe { sceNetCnfName2Address(&mut (*gw_rec).re.gateway, gw) };
        if retres < 0 {
            return retres;
        }
        retres = unsafe { sceNetCnfName2Address(&mut (*gw_rec).re.genmask, core::ptr::null()) };
        if retres < 0 {
            return retres;
        }
        unsafe {
            (*gw_rec).re.flags |= 4;
        }
    } else {
        retres = unsafe { sceNetCnfName2Address(&mut (*gw_rec).re.dstaddr, core::ptr::null()) };
        if retres < 0 {
            return retres;
        }
        retres = unsafe { sceNetCnfName2Address(&mut (*gw_rec).re.gateway, core::ptr::null()) };
        if retres < 0 {
            return retres;
        }
        retres = unsafe { sceNetCnfName2Address(&mut (*gw_rec).re.genmask, core::ptr::null()) };
        if retres < 0 {
            return retres;
        }
        unsafe {
            (*gw_rec).re.flags = 0;
        }
    }
    retres
}

#[inline(never)]
fn put_ns(e: *mut SceNetCnfEnv, ns: *const u8, ns_count: i32) -> i32 {
    let ns1: *mut NameserverRec = match ns_count {
        1 => unsafe { core::ptr::addr_of_mut!((*g()).dns1) },
        2 => unsafe { core::ptr::addr_of_mut!((*g()).dns2) },
        _ => return -1,
    };
    unsafe {
        core::ptr::write_bytes(ns1 as *mut u8, 0, core::mem::size_of::<NameserverRec>());
        (*ns1).cmd.code = 1;
        (*ns1).cmd.back = (*(*e).ifc).cmd_tail;
        if !(*(*e).ifc).cmd_tail.is_null() {
            (*(*(*e).ifc).cmd_tail).forw = &mut (*ns1).cmd;
        } else {
            (*(*e).ifc).cmd_head = &mut (*ns1).cmd;
        }
        (*ns1).cmd.forw = core::ptr::null_mut();
        (*(*e).ifc).cmd_tail = &mut (*ns1).cmd;
        sceNetCnfName2Address(&mut (*ns1).address, ns)
    }
}

#[inline(never)]
fn put_cmd(e: *mut SceNetCnfEnv, data: *mut NetcnfifData) -> i32 {
    let mut retres: i32 = if unsafe { (*data).dhcp } == 0 {
        let gw_ok = unsafe { (*data).gateway[0] } != 0
            && check_address(unsafe { (*data).gateway.as_ptr() }) != 0;
        put_gw(
            e,
            if gw_ok {
                unsafe { (*data).gateway.as_ptr() }
            } else {
                core::ptr::null()
            },
        )
    } else {
        0
    };
    if unsafe { (*data).dns1_address[0] } != 0
        && check_address(unsafe { (*data).dns1_address.as_ptr() }) != 0
    {
        retres = put_ns(e, unsafe { (*data).dns1_address.as_ptr() }, 1);
        if unsafe { (*data).dns2_address[0] } != 0
            && check_address(unsafe { (*data).dns2_address.as_ptr() }) != 0
        {
            return put_ns(e, unsafe { (*data).dns2_address.as_ptr() }, 2);
        }
    }
    retres
}

#[inline(never)]
fn root_link(e: *mut SceNetCnfEnv, typ: i32) -> i32 {
    if unsafe { (*e).ifc }.is_null() {
        return 0;
    }
    let root_local = unsafe { (*e).root };
    if root_local.is_null() {
        let root = unsafe { sceNetCnfAllocMem(e, core::mem::size_of::<SceNetCnfRoot>() as i32, 2) }
            as *mut SceNetCnfRoot;
        if root.is_null() {
            return -2;
        }
        unsafe {
            (*e).root = root;
            (*root).version = 3;
            (*root).redial_count = -1;
            (*root).redial_interval = -1;
            (*root).dialing_type = -1;
        }
    }
    if root_local.is_null() || unsafe { (*root_local).pair_head }.is_null() {
        let p = unsafe { sceNetCnfAllocMem(e, core::mem::size_of::<SceNetCnfPair>() as i32, 2) }
            as *mut SceNetCnfPair;
        if p.is_null() {
            return -2;
        }
        unsafe {
            match typ {
                1 => (*p).ifc = (*e).ifc,
                2 => (*p).dev = (*e).ifc,
                _ => {}
            }
            let root = (*e).root;
            let pair_tail = (*root).pair_tail;
            (*p).back = pair_tail;
            let link_target = if pair_tail.is_null() {
                root as *mut SceNetCnfPair
            } else {
                pair_tail
            };
            (*link_target).forw = p;
            (*p).forw = core::ptr::null_mut();
            (*root).pair_tail = p;
        }
        return 0;
    }
    unsafe {
        match typ {
            1 => {
                (*root_local).pair_head = (*root_local).pair_head;
                (*(*root_local).pair_head).ifc = (*e).ifc;
            }
            2 => {
                (*(*root_local).pair_head).dev = (*e).ifc;
            }
            _ => {}
        }
    }
    0
}

#[inline(never)]
fn put_attach(e: *mut SceNetCnfEnv, data: *mut NetcnfifData, typ: i32) -> i32 {
    let mut retres: i32 = 0;
    if unsafe { (*e).ifc }.is_null() {
        let ifc = unsafe {
            sceNetCnfAllocMem(e, core::mem::size_of::<SceNetCnfInterface>() as i32, 2)
        } as *mut SceNetCnfInterface;
        if ifc.is_null() {
            return -2;
        }
        unsafe {
            (*e).ifc = ifc;
        }
        unsafe {
            sceNetCnfInitIFC(ifc);
        }
    }
    let mut init_flag = 1i32;
    init_usrntcnf(unsafe { (*e).ifc });
    let ifc = unsafe { (*e).ifc };
    match typ {
        1 => unsafe {
            if (*data).ifc_type != -1 {
                init_flag = 0;
                (*ifc).typ = (*data).ifc_type;
            }
            if (*data).dhcp != 0xFF {
                init_flag = 0;
                (*ifc).dhcp = (*data).dhcp;
            }
            if (*data).dhcp_host_name[0] != 0 {
                init_flag = 0;
                (*ifc).dhcp_host_name = dup_string(e, (*data).dhcp_host_name.as_ptr());
            }
            if (*data).address[0] != 0 {
                init_flag = 0;
                (*ifc).address = dup_string(e, (*data).address.as_ptr());
            }
            if (*data).netmask[0] != 0 {
                init_flag = 0;
                (*ifc).netmask = dup_string(e, (*data).netmask.as_ptr());
            }
            retres = put_cmd(e, data);
            if retres < 0 {
                return retres;
            }
            if retres != 0 {
                init_flag = 0;
            }
            if (*data).phone_numbers1[0] != 0 {
                init_flag = 0;
                (*ifc).phone_numbers[0] = dup_string(e, (*data).phone_numbers1.as_ptr());
            }
            if (*data).phone_numbers2[0] != 0 {
                init_flag = 0;
                (*ifc).phone_numbers[1] = dup_string(e, (*data).phone_numbers2.as_ptr());
            }
            if (*data).phone_numbers3[0] != 0 {
                init_flag = 0;
                (*ifc).phone_numbers[2] = dup_string(e, (*data).phone_numbers3.as_ptr());
            }
            if (*data).auth_name[0] != 0 {
                init_flag = 0;
                (*ifc).auth_name = dup_string(e, (*data).auth_name.as_ptr());
            }
            if (*data).auth_key[0] != 0 {
                init_flag = 0;
                (*ifc).auth_key = dup_string(e, (*data).auth_key.as_ptr());
            }
            if (*data).peer_name[0] != 0 {
                init_flag = 0;
                (*ifc).peer_name = dup_string(e, (*data).peer_name.as_ptr());
            }
            if (*data).dns1_nego != 0xFF {
                init_flag = 0;
                (*ifc).want.dns1_nego = (*data).dns1_nego;
            }
            if (*data).dns2_nego != 0xFF {
                init_flag = 0;
                (*ifc).want.dns2_nego = (*data).dns2_nego;
            }
            if (*data).f_auth != 0 {
                init_flag = 0;
                (*ifc).allow.f_auth = (*data).f_auth;
            }
            (*ifc).allow.auth = (*data).auth;
            if (*data).pppoe != 0xFF {
                init_flag = 0;
                (*ifc).pppoe = (*data).pppoe;
            }
            if (*data).prc_nego != 0xFF {
                init_flag = 0;
                (*ifc).want.prc_nego = (*data).prc_nego;
            }
            if (*data).acc_nego != 0xFF {
                init_flag = 0;
                (*ifc).want.acc_nego = (*data).acc_nego;
            }
            if (*data).accm_nego != 0xFF {
                init_flag = 0;
                (*ifc).want.accm_nego = (*data).accm_nego;
            }
            if (*data).mtu != -1 {
                init_flag = 0;
                (*ifc).mtu = (*data).mtu;
            }
            if (*data).ifc_idle_timeout != -1 {
                init_flag = 0;
                (*ifc).idle_timeout = (*data).ifc_idle_timeout;
            }
        },
        2 => unsafe {
            if (*data).dev_type != -1 {
                init_flag = 0;
                (*ifc).typ = (*data).dev_type;
            }
            if (*data).vendor[0] != 0 {
                init_flag = 0;
                (*ifc).vendor = dup_string(e, (*data).vendor.as_ptr());
            }
            if (*data).product[0] != 0 {
                init_flag = 0;
                (*ifc).product = dup_string(e, (*data).product.as_ptr());
            }
            if (*data).phy_config != -1 {
                init_flag = 0;
                (*ifc).phy_config = (*data).phy_config;
            }
            if (*data).chat_additional[0] != 0 {
                let mut chat_buf = [0u8; 256];
                retres = sceNetCnfConvA2S(
                    (*data).chat_additional.as_mut_ptr(),
                    chat_buf.as_mut_ptr(),
                    256,
                );
                if retres < 0 {
                    return retres;
                }
                init_flag = 0;
                (*ifc).chat_additional = dup_string(e, chat_buf.as_ptr());
            }
            if (*data).outside_number[0] != 0 {
                init_flag = 0;
                (*ifc).outside_number = dup_string(e, (*data).outside_number.as_ptr());
            }
            if (*data).outside_delay[0] != 0 {
                init_flag = 0;
                (*ifc).outside_delay = dup_string(e, (*data).outside_delay.as_ptr());
            }
            if (*data).dialing_type != -1 {
                init_flag = 0;
                (*ifc).dialing_type = (*data).dialing_type;
            }
            if (*data).dev_idle_timeout != -1 {
                init_flag = 0;
                (*ifc).idle_timeout = (*data).dev_idle_timeout;
            }
        },
        _ => {}
    }
    if init_flag != 0 {
        unsafe {
            (*e).ifc = core::ptr::null_mut();
        }
        return -100;
    }
    if unsafe { (*e).alloc_err } != 0 {
        -2
    } else {
        retres
    }
}

#[inline(never)]
fn put_net(e: *mut SceNetCnfEnv, data: *mut NetcnfifData) -> i32 {
    if unsafe { (*data).attach_ifc[0] } == 0 || unsafe { (*data).attach_dev[0] } == 0 {
        return -100;
    }
    if unsafe { (*e).root }.is_null() {
        let root = unsafe {
            sceNetCnfAllocMem(e, core::mem::size_of::<SceNetCnfRoot>() as i32, 2)
        } as *mut SceNetCnfRoot;
        if root.is_null() {
            return -2;
        }
        unsafe { (*e).root = root };
    }
    unsafe {
        let root = (*e).root;
        (*root).version = 3;
        (*root).redial_count = -1;
        (*root).redial_interval = -1;
        (*root).dialing_type = -1;
    }
    let mut p = unsafe { (*(*e).root).pair_head };
    if p.is_null() {
        p = unsafe {
            sceNetCnfAllocMem(e, core::mem::size_of::<SceNetCnfPair>() as i32, 2)
        } as *mut SceNetCnfPair;
        if p.is_null() {
            return -2;
        }
        unsafe {
            let root = (*e).root;
            let pair_tail = (*root).pair_tail;
            (*p).back = pair_tail;
            let link_target = if pair_tail.is_null() {
                root as *mut SceNetCnfPair
            } else {
                pair_tail
            };
            (*link_target).forw = p;
            (*p).forw = core::ptr::null_mut();
            (*root).pair_tail = p;
        }
    }
    let mut display_name = [0u8; 256];
    unsafe {
        cstr_copy(display_name.as_mut_ptr(), (*data).attach_ifc.as_ptr());
        cstr_cat(display_name.as_mut_ptr(), b" + \0".as_ptr());
        // Bounded append (upstream strcat unbounded).
        let base = cstr_len(display_name.as_ptr());
        let src = (*data).attach_dev.as_ptr();
        let mut i = 0usize;
        while base + i < 255 {
            let c = *src.add(i);
            if c == 0 {
                break;
            }
            *display_name.as_mut_ptr().add(base + i) = c;
            i += 1;
        }
        *display_name.as_mut_ptr().add(base + i) = 0;
        (*p).display_name = dup_string(e, display_name.as_ptr());
        // Upstream passes data itself; attach_ifc is its first field.
        (*p).attach_ifc = dup_string(e, (*data).attach_ifc.as_ptr());
        (*p).attach_dev = dup_string(e, (*data).attach_dev.as_ptr());
    }
    let mut attachres1: i32 = 0;
    let mut i = 0i32;
    while i < 2 {
        unsafe {
            (*e).ifc = core::ptr::null_mut();
        }
        attachres1 = put_attach(e, data, i + 1);
        if attachres1 < 0 && attachres1 != -100 {
            break;
        }
        attachres1 = root_link(e, i + 1);
        if attachres1 < 0 {
            break;
        }
        i += 1;
    }
    if unsafe { (*e).alloc_err } != 0 {
        -2
    } else {
        attachres1
    }
}

#[inline(never)]
fn write_env(e: *mut SceNetCnfEnv, data: *mut NetcnfifData, typ: i32) -> i32 {
    let mut retres1: i32 = 0;
    match typ {
        0 => retres1 = put_net(e, data),
        1 | 2 | 3 => {
            retres1 = put_attach(e, data, typ);
            if retres1 < 0 {
                return retres1;
            }
            retres1 = root_link(e, typ);
        }
        _ => {
            unsafe {
                printf(
                    b"[%s] unknown type (%d)\n\0".as_ptr(),
                    b"sceNetcnfifWriteEnv\0".as_ptr(),
                    typ,
                );
            }
        }
    }
    if retres1 >= 0 {
        unsafe {
            let aligned = (((*e).mem_ptr as usize).wrapping_add(3)) & !3usize;
            (*e).mem_ptr = aligned as *mut c_void;
            (*e).mem_base = (*e).mem_ptr;
        }
    }
    retres1
}

// --- EE callback client (RPC 12/13/14 back to the EE) ---

#[inline(never)]
fn sce_callback_initialize() {
    let gcd = unsafe { core::ptr::addr_of_mut!((*g()).gcd) };
    loop {
        if unsafe { sceSifBindRpc(gcd, 0x8000_1101u32 as i32, 0) } < 0 {
            continue;
        }
        while unsafe { sceSifCheckStatRpc(gcd) } != 0 {}
        if !unsafe { (*gcd).server }.is_null() {
            break;
        }
        let mut i = 0xFFFFi32;
        while i != 0 {
            i -= 1;
            core::hint::spin_loop();
        }
    }
}

#[inline(never)]
extern "C" fn sce_callback_open(
    device: *const u8,
    pathname: *const u8,
    flags: i32,
    mode: i32,
    filesize: *mut i32,
) -> i32 {
    let gbuf = unsafe { (*g()).gbuf.as_mut_ptr() };
    let dev_len = cstr_len(device);
    let path_len = cstr_len(pathname);
    unsafe {
        *gbuf = flags;
        *gbuf.add(1) = mode;
        *gbuf.add(2) = (dev_len + 1) as i32;
        *gbuf.add(3) = (path_len + 1) as i32;
        core::ptr::copy_nonoverlapping(device, gbuf.add(4) as *mut u8, dev_len + 1);
        core::ptr::copy_nonoverlapping(
            pathname,
            (gbuf.add(4) as *mut u8).add(dev_len + 1),
            path_len + 1,
        );
    }
    let send_len = ((path_len + dev_len + 1 + 80) & !0x3F) as i32;
    let gcd = unsafe { core::ptr::addr_of_mut!((*g()).gcd) };
    if unsafe { sceSifCallRpc(gcd, 12, 0, gbuf as *const c_void, send_len, gbuf as *mut c_void, 64, None, core::ptr::null_mut()) } >= 0 {
        unsafe {
            *filesize = *gbuf.add(1);
            *gbuf
        }
    } else {
        -1
    }
}

#[inline(never)]
extern "C" fn sce_callback_read(
    fd: i32,
    device: *const u8,
    pathname: *const u8,
    buf: *mut c_void,
    offset: i32,
    size: i32,
) -> i32 {
    let gbuf = unsafe { (*g()).gbuf.as_mut_ptr() };
    let dev_len = cstr_len(device);
    let path_len = cstr_len(pathname);
    unsafe {
        *gbuf = fd;
        *gbuf.add(1) = (dev_len + 1) as i32;
        *gbuf.add(2) = (path_len + 1) as i32;
        *gbuf.add(3) = offset;
        *gbuf.add(4) = size;
        core::ptr::copy_nonoverlapping(device, gbuf.add(5) as *mut u8, dev_len + 1);
        core::ptr::copy_nonoverlapping(
            pathname,
            (gbuf.add(5) as *mut u8).add(dev_len + 1),
            path_len + 1,
        );
    }
    let send_len = ((path_len + dev_len + 1 + 84) & !0x3F) as i32;
    let recv_len = ((size as usize + 67) & !0x3F) as i32;
    let gcd = unsafe { core::ptr::addr_of_mut!((*g()).gcd) };
    if unsafe {
        sceSifCallRpc(
            gcd,
            13,
            0,
            gbuf as *const c_void,
            send_len,
            gbuf as *mut c_void,
            recv_len,
            None,
            core::ptr::null_mut(),
        )
    } < 0
    {
        return -1;
    }
    unsafe {
        core::ptr::copy_nonoverlapping(
            gbuf.add(1) as *const u8,
            buf as *mut u8,
            size as usize,
        );
        *gbuf
    }
}

#[inline(never)]
extern "C" fn sce_callback_close(fd: i32) -> i32 {
    let gbuf = unsafe { (*g()).gbuf.as_mut_ptr() };
    unsafe {
        *gbuf = fd;
    }
    let gcd = unsafe { core::ptr::addr_of_mut!((*g()).gcd) };
    if unsafe { sceSifCallRpc(gcd, 14, 0, gbuf as *const c_void, 64, gbuf as *mut c_void, 64, None, core::ptr::null_mut()) } >= 0 {
        unsafe { *gbuf }
    } else {
        -1
    }
}

// --- RPC server ---

#[inline(never)]
extern "C" fn interface_server(fno: i32, buf_in: *mut c_void, _size: i32) -> *mut c_void {
    let buf = buf_in as *mut NetcnfifArg;
    let env_ptr = unsafe { core::ptr::addr_of_mut!((*g()).env) };
    let data_ptr = unsafe { core::ptr::addr_of_mut!((*g()).data) };
    let mem_area = unsafe { (*g()).mem_area };
    let mem_area_size = unsafe { (*g()).mem_area_size };
    let mut retres1: i32 = 0;
    match fno {
        0 => retres1 = unsafe { sceNetCnfGetCount((*buf).fname.as_ptr(), (*buf).typ) },
        1 => {
            retres1 = unsafe { sceNetCnfGetCount((*buf).fname.as_ptr(), (*buf).typ) };
            if retres1 >= 0 {
                let count = retres1;
                let list_iop = my_alloc(
                    (core::mem::size_of::<SceNetCnfList>() as i32).wrapping_mul(count),
                ) as *mut SceNetCnfList;
                retres1 = -2;
                if !list_iop.is_null() {
                    let want = unsafe { (*buf).data };
                    let list_ee = my_alloc(
                        (core::mem::size_of::<NetcnfifList>() as i32).wrapping_mul(want),
                    ) as *mut NetcnfifList;
                    if !list_ee.is_null() {
                        retres1 = unsafe {
                            sceNetCnfGetList((*buf).fname.as_ptr(), (*buf).typ, list_iop)
                        };
                        if retres1 >= 0 {
                            let mut i = 0i32;
                            while i < want && i < retres1 {
                                unsafe {
                                    core::ptr::copy_nonoverlapping(
                                        list_iop.add(i as usize) as *const u8,
                                        list_ee.add(i as usize) as *mut u8,
                                        core::mem::size_of::<SceNetCnfList>(),
                                    );
                                }
                                i += 1;
                            }
                            let dmatid1 = send_ee(
                                list_ee as usize as u32,
                                unsafe { (*buf).addr } as u32,
                                (core::mem::size_of::<NetcnfifList>() as u32)
                                    .wrapping_mul(want as u32),
                            );
                            while dma_check(dmatid1) >= 0 {}
                        }
                        my_free(list_iop as *mut u8);
                        my_free(list_ee as *mut u8);
                    } else {
                        my_free(list_iop as *mut u8);
                        retres1 = -2;
                    }
                }
            }
        }
        2 => {
            env_init(env_ptr, mem_area, mem_area_size, unsafe { (*buf).f_no_decode });
            retres1 = unsafe {
                sceNetCnfLoadEntry(
                    (*buf).fname.as_ptr(),
                    (*buf).typ,
                    (*buf).usr_name.as_ptr(),
                    env_ptr,
                )
            };
            if retres1 >= 0 {
                data_init(data_ptr);
                retres1 = read_env(data_ptr, env_ptr, unsafe { (*buf).typ });
                if retres1 >= 0 {
                    let dmatid2 = send_ee(
                        data_ptr as usize as u32,
                        unsafe { (*buf).addr } as u32,
                        core::mem::size_of::<NetcnfifData>() as u32,
                    );
                    while dma_check(dmatid2) >= 0 {}
                }
            }
        }
        3 => {
            env_init(env_ptr, mem_area, mem_area_size, unsafe { (*buf).f_no_decode });
            retres1 = write_env(env_ptr, data_ptr, unsafe { (*buf).typ });
            if retres1 >= 0 {
                retres1 = unsafe {
                    sceNetCnfAddEntry(
                        (*buf).fname.as_ptr(),
                        (*buf).typ,
                        (*buf).usr_name.as_ptr(),
                        env_ptr,
                    )
                };
            }
        }
        4 => {
            env_init(env_ptr, mem_area, mem_area_size, unsafe { (*buf).f_no_decode });
            retres1 = unsafe {
                sceNetCnfLoadEntry(
                    (*buf).fname.as_ptr(),
                    (*buf).typ,
                    (*buf).usr_name.as_ptr(),
                    env_ptr,
                )
            };
            if retres1 >= 0 {
                unsafe {
                    let aligned = (((*env_ptr).mem_ptr as usize).wrapping_add(3)) & !3usize;
                    (*env_ptr).mem_ptr = aligned as *mut c_void;
                    (*env_ptr).mem_base = (*env_ptr).mem_ptr;
                }
                retres1 = write_env(env_ptr, data_ptr, unsafe { (*buf).typ });
                if retres1 >= 0 {
                    retres1 = unsafe {
                        sceNetCnfEditEntry(
                            (*buf).fname.as_ptr(),
                            (*buf).typ,
                            (*buf).usr_name.as_ptr(),
                            (*buf).new_usr_name.as_ptr(),
                            env_ptr,
                        )
                    };
                }
            }
        }
        5 => {
            retres1 = unsafe {
                sceNetCnfDeleteEntry(
                    (*buf).fname.as_ptr(),
                    (*buf).typ,
                    (*buf).usr_name.as_ptr(),
                )
            }
        }
        6 => {
            retres1 = unsafe {
                sceNetCnfSetLatestEntry(
                    (*buf).fname.as_ptr(),
                    (*buf).typ,
                    (*buf).usr_name.as_ptr(),
                )
            }
        }
        7 => retres1 = unsafe { sceNetCnfDeleteAll((*buf).fname.as_ptr()) },
        8 => retres1 = unsafe { sceNetCnfCheckCapacity((*buf).fname.as_ptr()) },
        9 => {
            let dp = unsafe { (*g()).dp.as_mut_ptr() };
            retres1 = unsafe {
                sceNetCnfConvA2S((*buf).fname.as_mut_ptr(), dp, 256)
            };
        }
        10 => {
            env_init(env_ptr, mem_area, mem_area_size, unsafe { (*buf).f_no_decode });
            retres1 = unsafe {
                sceNetCnfCheckSpecialProvider(
                    (*buf).fname.as_ptr(),
                    (*buf).typ,
                    (*buf).usr_name.as_ptr(),
                    env_ptr,
                )
            };
        }
        11 => {
            let mut callback = SceNetCnfCallback {
                typ: unsafe { (*buf).typ },
                open: Some(sce_callback_open),
                read: Some(sce_callback_read),
                close: Some(sce_callback_close),
            };
            sce_callback_initialize();
            unsafe {
                sceNetCnfSetCallback(&mut callback);
            }
        }
        15 => unsafe {
            sceNetCnfSetCallback(core::ptr::null());
        },
        100 => unsafe {
            (*buf).addr = data_ptr as usize as i32;
        },
        101 => {
            if mem_area.is_null() {
                unsafe {
                    (*g()).mem_area_size = (*buf).data;
                }
                let area = my_alloc(unsafe { (*buf).data });
                unsafe {
                    (*g()).mem_area = area;
                }
                if area.is_null() {
                    retres1 = -2;
                }
            }
        }
        102 => {
            unsafe {
                if !(*g()).mem_area.is_null() {
                    my_free((*g()).mem_area);
                }
                (*g()).mem_area_size = 0;
                (*g()).mem_area = core::ptr::null_mut();
            }
        }
        103 => {
            env_init(env_ptr, mem_area, mem_area_size, unsafe { (*buf).f_no_decode });
            retres1 = write_env(env_ptr, data_ptr, unsafe { (*buf).typ });
            if retres1 >= 0 {
                let root = unsafe { (*env_ptr).root };
                if !root.is_null() {
                    let pair_head = unsafe { (*root).pair_head };
                    if !pair_head.is_null() && !unsafe { (*pair_head).ifc }.is_null() {
                        let ifc = unsafe { (*pair_head).ifc };
                        let mut redial_count = 0i32;
                        let mut i = 0i32;
                        while i < 10 {
                            if i < 3
                                && !unsafe { (*ifc).phone_numbers[i as usize] }.is_null()
                            {
                                redial_count += 1;
                            }
                            i += 1;
                        }
                        unsafe {
                            (*ifc).redial_count = redial_count - 1;
                            if (*ifc).pppoe != 1 && (*ifc).typ != 2 {
                                // Upstream dereferences dev unguarded here.
                                if !(*pair_head).dev.is_null() {
                                    (*ifc).typ = (*(*pair_head).dev).typ;
                                }
                            }
                        }
                    }
                }
                unsafe {
                    (*buf).addr = env_ptr as usize as i32;
                }
            }
        }
        _ => {}
    }
    unsafe {
        (*buf).data = retres1;
    }
    buf_in
}

#[inline(never)]
extern "C" fn interface_start(_userdata: *mut c_void) {
    unsafe {
        sceSifInitRpc(0);
        sceSifSetRpcQueue(
            core::ptr::addr_of_mut!((*g()).qd),
            GetThreadId(),
        );
        sceSifRegisterRpc(
            core::ptr::addr_of_mut!((*g()).sd),
            0x8000_1101u32 as i32,
            interface_server,
            (*g()).rpc_buf.as_mut_ptr() as *mut c_void,
            None,
            core::ptr::null_mut(),
            core::ptr::addr_of_mut!((*g()).qd),
        );
        sceSifRpcLoop(core::ptr::addr_of_mut!((*g()).qd));
    }
}

#[inline(never)]
fn interface_stop() {
    unsafe {
        if !(*g()).mem_area.is_null() {
            my_free((*g()).mem_area);
            (*g()).mem_area_size = 0;
            (*g()).mem_area = core::ptr::null_mut();
        }
        sceSifRemoveRpc(
            core::ptr::addr_of_mut!((*g()).sd),
            core::ptr::addr_of_mut!((*g()).qd),
        );
        sceSifRemoveRpcQueue(core::ptr::addr_of_mut!((*g()).qd));
    }
}

// --- module entry ---

#[inline(never)]
fn print_usage() {
    unsafe {
        printf(b"Usage: netcnfif <option>\n\0".as_ptr());
        printf(b"    <option>:\n\0".as_ptr());
        printf(b"    thpri=<digit>     - set thread priority\n\0".as_ptr());
        printf(
            b"    thstack=<digit>KB - set thread stack size(Kbyte)\n\0".as_ptr(),
        );
        printf(
            b"    thstack=<digit>   - set thread stack size(byte)\n\0".as_ptr(),
        );
        printf(b"    -help             - print usage\n\0".as_ptr());
    }
}

extern "C" {
    /// `netcnfif` v1.1 export table (defined in asm below).
    static _exp_netcnfif: prussia_iop_rt::imports::IrxExportTable;
}

#[inline(never)]
fn exp_netcnfif_ptr() -> *const prussia_iop_rt::imports::IrxExportTable {
    core::hint::black_box(core::ptr::addr_of!(_exp_netcnfif))
}

#[no_mangle]
pub extern "C" fn _retonly() {}

#[inline(never)]
fn module_start(ac: i32, av: *mut *mut u8) -> i32 {
    let mut thpri: i32 = 123;
    let mut thstack: i32 = 4096;
    let mut i = 1i32;
    while i < ac {
        let arg = unsafe { *av.add(i as usize) };
        let mut xflg = 1i32;
        if cstr_starts(arg, b"thpri=") {
            let mut bp = 6usize;
            if !unsafe { *arg.add(bp) }.is_ascii_digit() {
                print_usage();
                return MODULE_NO_RESIDENT_END;
            }
            thpri = cstrtol(unsafe { arg.add(bp) }) as i32;
            if (thpri.wrapping_sub(9) as u32) >= 0x73 {
                print_usage();
                return MODULE_NO_RESIDENT_END;
            }
            while unsafe { *arg.add(bp) } != 0 && unsafe { *arg.add(bp) }.is_ascii_digit() {
                bp += 1;
            }
            if unsafe { *arg.add(bp) } == 0 {
                xflg = 0;
            }
        } else if cstr_starts(arg, b"thstack=") {
            let mut bp = 8usize;
            if !unsafe { *arg.add(bp) }.is_ascii_digit() {
                print_usage();
                return MODULE_NO_RESIDENT_END;
            }
            thstack = cstrtol(unsafe { arg.add(bp) }) as i32;
            while unsafe { *arg.add(bp) } != 0 && unsafe { *arg.add(bp) }.is_ascii_digit() {
                bp += 1;
            }
            if cstr_eq(unsafe { arg.add(bp) }, b"KB\0".as_ptr()) {
                thstack <<= 10;
                xflg = 0;
            }
        } else {
            print_usage();
            return MODULE_NO_RESIDENT_END;
        }
        if xflg != 0 && unsafe { *arg.add(6) } != 0 && unsafe { *arg.add(8) } != 0 {
            // mirror upstream trailing-junk check below (bp recount)
            let mut bp = if cstr_starts(arg, b"thpri=") { 6usize } else { 8usize };
            while unsafe { *arg.add(bp) } != 0 && unsafe { *arg.add(bp) }.is_ascii_digit() {
                bp += 1;
            }
            if unsafe { *arg.add(bp) } != 0 {
                print_usage();
                return MODULE_NO_RESIDENT_END;
            }
        }
        i += 1;
    }
    let retres1 = unsafe { RegisterLibraryEntries(exp_netcnfif_ptr()) };
    if retres1 != 0 {
        unsafe {
            printf(
                b"netcnfif: RegisterLibraryEntries(%d)\n\0".as_ptr(),
                retres1,
            )
        };
        return MODULE_NO_RESIDENT_END;
    }
    let retres2 = my_create_heap();
    if retres2 >= 0 {
        match Thread::create(&IopThread::new(interface_start, thpri, thstack as u32)) {
            Ok(th) => {
                unsafe {
                    (*g()).tid = th.id();
                }
                core::mem::forget(th);
                let retres3 = unsafe { StartThread(unsafe { (*g()).tid }, core::ptr::null_mut()) };
                if retres3 >= 0 {
                    return MODULE_RESIDENT_END;
                }
                unsafe {
                    printf(b"netcnfif: s_thread(%d)\n\0".as_ptr(), retres3);
                    TerminateThread((*g()).tid);
                    DeleteThread((*g()).tid);
                }
            }
            Err(_) => {
                unsafe {
                    printf(
                        b"netcnfif: c_thread(%d)\n\0".as_ptr(),
                        (*g()).tid,
                    )
                };
            }
        }
        my_delete_heap();
    } else {
        unsafe { printf(b"netcnfif: c_heap(%d)\n\0".as_ptr(), retres2) };
    }
    unsafe {
        ReleaseLibraryEntries(exp_netcnfif_ptr());
    }
    MODULE_NO_RESIDENT_END
}

#[inline(never)]
fn module_stop() -> i32 {
    interface_stop();
    unsafe {
        TerminateThread((*g()).tid);
        DeleteThread((*g()).tid);
    }
    my_delete_heap();
    unsafe {
        ReleaseLibraryEntries(exp_netcnfif_ptr());
    }
    MODULE_NO_RESIDENT_END
}

/// Module entry (upstream `_start`).
#[no_mangle]
pub extern "C" fn iop_main(argc: i32, argv: *mut u8) -> i32 {
    if argc >= 0 {
        module_start(argc, argv as *mut *mut u8)
    } else {
        module_stop()
    }
}

// netcnfif v1.1 export table (upstream exports.tab: dummy shell).
core::arch::global_asm!(
    ".section .text\n",
    ".balign 4\n",
    ".globl _exp_netcnfif\n",
    "_exp_netcnfif:\n",
    ".word 0x41c00000\n",
    ".word 0\n",
    ".short 0x0101\n",
    ".short 0\n",
    ".ascii \"netcnfif\\0\"\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word _retonly\n",
    ".word 0\n",
);
