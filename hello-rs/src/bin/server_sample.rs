//! EE-hosted SIF RPC server sample: registers an EE server and loads
//! the IOP test module, whose client thread calls the EE server and
//! whose server thread reports the outcome back.
//!
//! NOTE: on PCSX2 `-elf` boot, modules loaded via `exec_module_buffer`
//! do not get their entry point executed (same limitation observed for
//! padman/sdrdrv/mcman), so this sample times out there; it passes on
//! setups where late-loaded IOP module entry points run.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_sif::rpc::Client;
use prussia_sif::server::{self, DataQueue, RpcRequest, ServerData};

const EE_SID: i32 = 0x5053_5256;
const TESTMOD_SID: i32 = 0x5053_5554;

static mut SERVER: ServerData = ServerData::new();
static mut QUEUE: DataQueue = DataQueue {
    thread_id: 0,
    active: 0,
    link: core::ptr::null_mut(),
    start: core::ptr::null_mut(),
    end: core::ptr::null_mut(),
    next: core::ptr::null_mut(),
};
#[repr(align(16))]
struct ServerBuf([u8; 512]);
static mut SERVER_BUF: ServerBuf = ServerBuf([0; 512]);
static mut RESPONSE: [u8; 64] = [0; 64];
static mut RECEIVED: [u8; 64] = [0; 64];
static mut RECEIVED_FLAG: u32 = 0;

#[repr(align(16))]
struct LoopStack([u8; 8192]);
static mut LOOP_STACK: LoopStack = LoopStack([0; 8192]);

fn ee_handler(req: &mut RpcRequest) -> *const u8 {
    let data = req.data_slice();
    let n = core::cmp::min(data.len(), 63);
    unsafe {
        core::ptr::copy_nonoverlapping(data.as_ptr(), RECEIVED.as_mut_ptr(), n);
        RECEIVED[n] = 0;
        RECEIVED_FLAG = 1;
        let resp = b"pong from ee server\0";
        core::ptr::copy_nonoverlapping(resp.as_ptr(), RESPONSE.as_mut_ptr(), resp.len());
        RESPONSE.as_ptr()
    }
}

extern "C" fn loop_entry(_arg: *mut core::ffi::c_void) -> ! {
    let queue = unsafe { &mut *core::ptr::addr_of_mut!(QUEUE) };
    server::rpc_loop(queue)
}

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[server] start");

    if let Err(e) = prussia_sif::rpc::init() {
        let _ = writeln!(out, "[server] rpc init failed: {:?}", e);
        prussia_kernel::exit(1);
    }
    if let Err(e) = prussia_kernel::timers::init_system_time() {
        let _ = writeln!(out, "[server] timer init failed: {:?}", e);
    }

    // Create the RPC loop thread (dormant), attach queue, register, start.
    let stack = unsafe { &mut (*core::ptr::addr_of_mut!(LOOP_STACK)).0 };
    let thread = match prussia_kernel::thread::Thread::create(loop_entry, stack, 64) {
        Ok(t) => t,
        Err(e) => {
            let _ = writeln!(out, "[server] loop thread create failed: {:?}", e);
            prussia_kernel::exit(2);
        }
    };
    let server_buf_ptr = unsafe { core::ptr::addr_of_mut!(SERVER_BUF.0) as *mut u8 };
    server::set_rpc_queue(unsafe { &mut *core::ptr::addr_of_mut!(QUEUE) }, thread.id());
    let server = unsafe { &mut *core::ptr::addr_of_mut!(SERVER) };
    server::register_rpc(
        server,
        EE_SID,
        ee_handler,
        server_buf_ptr,
        512,
        unsafe { &mut *core::ptr::addr_of_mut!(QUEUE) },
    );
    let _ = writeln!(out, "[server] registered sid=0x{:x}", EE_SID);
    if let Err(e) = thread.start(core::ptr::null_mut()) {
        let _ = writeln!(out, "[server] loop thread start failed: {:?}", e);
        prussia_kernel::exit(3);
    }

    // Load the IOP test module (server + client threads).
    match prussia_sif::bootstrap::exec_module_buffer(include_bytes!("../../assets/prussietest.irx"), b"") {
        Ok((r, m)) => {
            let _ = writeln!(out, "[server] testmod loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[server] testmod load failed: {:?}", e);
            prussia_kernel::exit(4);
        }
    }
    core::mem::forget(thread);
    // Wait for the IOP client to call our EE server.
    let mut received = false;
    for _ in 0..300 {
        if unsafe { RECEIVED_FLAG } != 0 {
            received = true;
            break;
        }
        let _ = prussia_kernel::timers::delay_thread(10_000);
    }
    if received {
        let s = unsafe {
            core::str::from_utf8(&RECEIVED).unwrap_or("<bad utf8>")
        };
        let _ = writeln!(out, "[server] received from IOP: {}", s.trim_end_matches('\0'));
    } else {
        let _ = writeln!(out, "[server] TIMEOUT waiting for IOP client call");
    }


    // Ask the test module how its client call went.
    match Client::bind(TESTMOD_SID) {
        Ok(mut client) => {
            if client.server_bound() {
                let mut recv = [0u8; 128];
                match client.call(1, b"", &mut recv) {
                    Ok(()) => {
                        let s = core::str::from_utf8(&recv).unwrap_or("<bad utf8>");
                        let _ = writeln!(out, "[server] testmod status: {}", s.trim_end_matches('\0'));
                    }
                    Err(e) => {
                        let _ = writeln!(out, "[server] testmod call err: {:?}", e);
                    }
                }
            } else {
                let _ = writeln!(out, "[server] testmod server not bound");
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[server] testmod bind err: {:?}", e);
        }
    }

    if received {
        let _ = writeln!(out, "[server] OK");
        prussia_kernel::exit(0);
    }
    let _ = writeln!(out, "[server] FAIL (no IOP client call)");
    prussia_kernel::exit(5);
}
