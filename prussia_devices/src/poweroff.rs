//! Poweroff client (ps2sdk `libpwroff` port): bind + enable call,
//! plus the EE-side power-button callback thread
//! (`POFF_RPC_BUTTON` on the `PWROFF_IRX` service) that dispatches
//! the user callback from its own RPC loop thread. [`Poweroff::shutdown`]
//! exists for completeness but must never be called unless actually
//! shutting down.

use prussia_kernel::thread::Thread;
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `PWROFF_IRX` service id.
pub const PWROFF_IRX: i32 = 0x9090900;
/// `PWROFF_SHUTDOWN`
pub const CMD_SHUTDOWN: i32 = 0x01;
/// `PWROFF_ENABLE_AUTO_SHUTOFF`
pub const CMD_ENABLE_AUTO_SHUTOFF: i32 = 0x02;
/// Callback function code (`POFF_RPC_BUTTON`).
pub const POFF_RPC_BUTTON: i32 = 1;
/// Default callback thread priority (`POWEROFF_THREAD_PRIORITY`).
pub const DEFAULT_THREAD_PRIORITY: i32 = 0x70;

/// Power-button callback: invoked with the user argument on the
/// callback thread when the power button is pressed.
pub type PoweroffCallback = fn(*mut core::ffi::c_void);

#[repr(C, align(16))]
struct CbStack([u8; 8192]);
#[repr(C, align(64))]
struct CbBuf([u8; 64]);

static mut CB_SERVER: prussia_sif::server::ServerData = prussia_sif::server::ServerData::new();
static mut CB_QUEUE: prussia_sif::server::DataQueue = prussia_sif::server::DataQueue {
    thread_id: -1,
    active: 0,
    link: core::ptr::null_mut(),
    start: core::ptr::null_mut(),
    end: core::ptr::null_mut(),
    next: core::ptr::null_mut(),
};
static mut CB_RPC_BUF: CbBuf = CbBuf([0; 64]);
static mut CB_STACK: CbStack = CbStack([0; 8192]);
static mut CALLBACK: Option<PoweroffCallback> = None;
static mut CALLBACK_ARG: *mut core::ffi::c_void = core::ptr::null_mut();
static mut THREAD_ID: i32 = 0;

fn cb_rpc_proc(req: &mut prussia_sif::server::RpcRequest) -> *const u8 {
    if req.number == POFF_RPC_BUTTON {
        let (cb, arg) = unsafe {
            (
                *core::ptr::addr_of!(CALLBACK),
                core::ptr::read_volatile(core::ptr::addr_of!(CALLBACK_ARG)),
            )
        };
        if let Some(cb) = cb {
            cb(arg);
        }
    }
    req.data
}

extern "C" fn cb_thread_main(_arg: *mut core::ffi::c_void) -> ! {
    let _ = prussia_sif::rpc::init();
    let queue = || -> &'static mut prussia_sif::server::DataQueue {
        unsafe { &mut *core::ptr::addr_of_mut!(CB_QUEUE) }
    };
    prussia_sif::server::set_rpc_queue(queue(), prussia_kernel::thread::current_id());
    let server = unsafe { &mut *core::ptr::addr_of_mut!(CB_SERVER) };
    let buf = unsafe { core::ptr::addr_of_mut!(CB_RPC_BUF) as *mut u8 };
    prussia_sif::server::register_rpc(server, PWROFF_IRX, cb_rpc_proc, buf, 64, queue());
    prussia_sif::server::rpc_loop(queue())
}

fn spawn_callback_thread() -> Result<i32> {
    unsafe {
        let existing = core::ptr::read_volatile(core::ptr::addr_of!(THREAD_ID));
        if existing != 0 {
            return Ok(existing);
        }
    }
    let stack = unsafe { &mut *core::ptr::addr_of_mut!(CB_STACK) };
    let thread = Thread::create(cb_thread_main, &mut stack.0, DEFAULT_THREAD_PRIORITY)
        .map_err(|e| SifError(e.0))?;
    let tid = thread.id();
    thread
        .start(core::ptr::null_mut())
        .map_err(|e| SifError(e.0))?;
    core::mem::forget(thread);
    unsafe {
        core::ptr::write_volatile(core::ptr::addr_of_mut!(THREAD_ID), tid);
    }
    Ok(tid)
}

/// Poweroff client.
pub struct Poweroff {
    client: Option<Client>,
}

impl Poweroff {
    /// Bind, start the power-button callback thread, and enable
    /// auto-shutdown handling with all-zero state (mirrors
    /// `poweroffInit`).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(PWROFF_IRX)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut client = match client {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        spawn_callback_thread()?;
        let mut state = [0u8; 16];
        client.call(CMD_ENABLE_AUTO_SHUTOFF, &[], &mut state)?;
        Ok(Self {
            client: Some(client),
        })
    }

    /// Whether the poweroff server was found.
    pub fn bound(&self) -> bool {
        self.client.as_ref().map(|c| c.server_bound()).unwrap_or(false)
    }

    /// Callback thread id (0 if not started).
    pub fn thread_id(&self) -> i32 {
        unsafe { core::ptr::read_volatile(core::ptr::addr_of!(THREAD_ID)) }
    }

    /// Register the power-button callback (`poweroffSetCallback`);
    /// returns the previous handler. Ensures the callback thread is
    /// running, as upstream.
    pub fn set_callback(
        &mut self,
        cb: Option<PoweroffCallback>,
        arg: *mut core::ffi::c_void,
    ) -> Option<PoweroffCallback> {
        let _ = spawn_callback_thread();
        let old = unsafe {
            let old = *core::ptr::addr_of!(CALLBACK);
            *core::ptr::addr_of_mut!(CALLBACK) = cb;
            *core::ptr::addr_of_mut!(CALLBACK_ARG) = arg;
            old
        };
        old
    }

    /// Change the callback thread priority
    /// (`poweroffChangeThreadPriority`).
    pub fn change_thread_priority(&self, priority: i32) -> Result<()> {
        let tid = self.thread_id();
        if tid == 0 {
            return Err(SifError(-1));
        }
        let thread = unsafe { Thread::from_id(tid) };
        let r = thread.change_priority(priority);
        core::mem::forget(thread);
        r.map_err(|e| SifError(e.0))
    }

    /// Request shutdown (`PWROFF_SHUTDOWN`). Destructive: powers the
    /// console/emulator off. Never call in samples.
    pub fn shutdown(&mut self) -> Result<()> {
        let client = self.client.as_mut().expect("Poweroff not initialised");
        client.call(CMD_SHUTDOWN, &[], &mut [])?;
        Ok(())
    }
}
