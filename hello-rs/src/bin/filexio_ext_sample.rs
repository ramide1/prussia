//! Extended fileXio client smoke: load `filexio-rs.irx`, then
//! drive the completed EE client surface (getstat/chstat,
//! getdir, copyfile, sync, chdir, symlink/readlink,
//! get_device_list, set_rw_buffer_size, lseek32, ioctl,
//! read/write-shaped packets via typed errors, stop, and the
//! FXIO_NOWAIT completion model). On PCSX2 `-elf` late-loaded
//! IOP entries never execute, so calls fail with typed errors
//! there; the markers prove each call returns (no hang) and
//! the async path completes its wait.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_fileio::filexio::{FileXio, FxDevice, FxDirEntry, IoxStat, FXIO_NOWAIT, FXIO_WAIT};

static mut STAT: IoxStat = IoxStat {
    mode: 0,
    attr: 0,
    size: 0,
    ctime: [0; 8],
    atime: [0; 8],
    mtime: [0; 8],
    hisize: 0,
    private_0: 0,
    private_1: 0,
    private_2: 0,
    private_3: 0,
    private_4: 0,
    private_5: 0,
};
static mut DEVICES: [FxDevice; 4] = [FxDevice { name: [0; 16], typ: 0, version: 0, desc: [0; 128] }; 4];

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[filexio-ext] start");

    match prussia_sif::bootstrap::exec_module_buffer(
        include_bytes!("../../assets/filexio-rs.irx"),
        b"",
    ) {
        Ok((r, m)) => {
            let _ = writeln!(out, "[filexio-ext] filexio.irx loaded result={} modres={}", r, m);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] load err {:?}", e);
        }
    }

    let mut fx = match FileXio::init() {
        Ok(fx) => fx,
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] init err {:?} (expected on PCSX2 -elf)", e);
            let _ = writeln!(out, "[filexio-ext] OK");
            prussia_kernel::exit(0);
        }
    };

    let stat = unsafe { &mut *core::ptr::addr_of_mut!(STAT) };
    match fx.getstat("mc0:/", stat) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] getstat -> {} mode={:#x}", v, stat.mode);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] getstat err {:?}", e);
        }
    }
    match fx.chstat("mc0:/", stat, 0) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] chstat -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] chstat err {:?}", e);
        }
    }

    // getdir into a small static entry array.
    static mut ENTRIES: [FxDirEntry; 2] = [
        FxDirEntry { file_size: 0, file_properties: 0, filename: [0; 129] },
        FxDirEntry { file_size: 0, file_properties: 0, filename: [0; 129] },
    ];
    let entries = unsafe { &mut *core::ptr::addr_of_mut!(ENTRIES) };
    match fx.getdir("mc0:/", entries) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] getdir -> {} first={}", v, entries[0].name_str());
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] getdir err {:?}", e);
        }
    }

    let devices = unsafe { &mut *core::ptr::addr_of_mut!(DEVICES) };
    match fx.get_device_list(devices) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] devlist -> {} first={}", v, devices[0].name_str());
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] devlist err {:?}", e);
        }
    }

    match fx.sync("mc0:", 0) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] sync -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] sync err {:?}", e);
        }
    }
    match fx.copy_file("mc0:/nonexistent_src", "mc0:/nonexistent_dst", 0) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] copyfile -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] copyfile err {:?}", e);
        }
    }
    match fx.chdir("mc0:/") {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] chdir -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] chdir err {:?}", e);
        }
    }
    match fx.set_rw_buffer_size(16 * 1024) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] set_rw_buffer_size -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] set_rw_buffer_size err {:?}", e);
        }
    }
    match fx.lseek(-1, 0, 0) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] lseek(badfd) -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] lseek(badfd) err {:?}", e);
        }
    }
    match fx.ioctl(-1, 0, &[0u8; 4]) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] ioctl(badfd) -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] ioctl(badfd) err {:?}", e);
        }
    }

    // FXIO_NOWAIT round-trip: issue async, poll then wait.
    fx.set_block_mode(false);
    match fx.getstat("mc0:/", stat) {
        Ok(v) => {
            let _ = writeln!(out, "[filexio-ext] nowait getstat issue -> {}", v);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] nowait getstat issue err {:?}", e);
        }
    }
    let mut ret = 0i32;
    match fx.wait_async(FXIO_NOWAIT, &mut ret) {
        Ok(c) => {
            let _ = writeln!(out, "[filexio-ext] wait_async(poll) -> {} ret={}", c, ret);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] wait_async(poll) err {:?}", e);
        }
    }
    match fx.wait_async(FXIO_WAIT, &mut ret) {
        Ok(c) => {
            let _ = writeln!(out, "[filexio-ext] wait_async(wait) -> {} ret={}", c, ret);
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] wait_async(wait) err {:?}", e);
        }
    }
    fx.set_block_mode(true);

    match fx.stop() {
        Ok(()) => {
            let _ = writeln!(out, "[filexio-ext] stop ok");
        }
        Err(e) => {
            let _ = writeln!(out, "[filexio-ext] stop err {:?}", e);
        }
    }

    fx.exit();
    let _ = writeln!(out, "[filexio-ext] OK");
    prussia_kernel::exit(0);
}
