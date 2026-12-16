//! Port of ps2sdk `ee/rpc/camera/samples/camera-test`: load
//! SIO2MAN/USBD/ps2cam, bind, wait for a camera, open it,
//! set bandwidth + 640x480 configuration, read the device
//! info, extract one JPEG frame and save it to host:.
//!
//! Deviations: bounded waits instead of the upstream
//! `while(1)` spins (count/status/frame loops are capped and
//! report typed failures), final idle loop is finite. On
//! PCSX2 `-elf` no RPC server registers, so init fails with
//! a typed error; runtime needs a real USB camera.

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_devices::camera::{DeviceConfig, Ps2Cam};
use prussia_fileio::{FileIo, O_CREAT, O_RDONLY, O_TRUNC, O_WRONLY};

/// `CAM_CONFIG_MASK_*` (ps2cam_rpc.h): dimension|offset|divider|framerate.
const CAM_CONFIG_MASK_ALL: u32 = 0x0000_0001 | 0x0000_0002 | 0x0000_0004 | 0x0000_0008;

/// Upstream capture buffer (`jpg_buffer[500512]`, 64-aligned).
#[repr(C, align(64))]
struct JpgBuf([u8; 500_512]);
static mut JPG_BUFFER: JpgBuf = JpgBuf([0; 500_512]);

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[camera] start");

    let _ = prussia_sif::rpc::init();
    let _ = FileIo::init();
    for (tag, bytes) in [
        ("sio2man", include_bytes!("../../assets/sio2man-rs.irx").as_slice()),
        ("usbd", include_bytes!("../../assets/usbd-rs.irx").as_slice()),
        ("camera", include_bytes!("../../assets/camera-rs.irx").as_slice()),
    ] {
        match prussia_sif::bootstrap::exec_module_buffer(bytes, b"") {
            Ok((r, m)) => {
                let _ = writeln!(out, "[camera] {}.irx loaded result={} modres={}", tag, r, m);
            }
            Err(e) => {
                let _ = writeln!(out, "[camera] {}.irx load err {:?}", tag, e);
            }
        }
    }

    let _ = writeln!(out, "binding...");
    let mut cam = match Ps2Cam::init(0) {
        Ok(c) => c,
        Err(e) => {
            let _ = writeln!(out, "[camera] init failed: {:?}", e);
            prussia_kernel::exit(1);
        }
    };

    // Upstream spins until a camera appears; bounded here.
    let mut count = 0;
    for _ in 0..100 {
        match cam.get_device_count() {
            Ok(n) => {
                count = n;
                let _ = writeln!(out, "there is {} camera connected", count);
                if count > 0 {
                    break;
                }
            }
            Err(e) => {
                let _ = writeln!(out, "[camera] count err {:?}", e);
                break;
            }
        }
    }
    if count <= 0 {
        let _ = writeln!(out, "[camera] no camera found");
        prussia_kernel::exit(2);
    }

    let devid = match cam.open_device(0) {
        Ok(id) => id,
        Err(e) => {
            let _ = writeln!(out, "[camera] open failed: {:?}", e);
            prussia_kernel::exit(3);
        }
    };
    let _ = writeln!(out, "device 0 ID == {}", devid);

    // Wait for device status 2 (bounded, upstream spins).
    let mut status = 0;
    for _ in 0..1000 {
        match cam.get_device_status(devid) {
            Ok(s) => {
                status = s;
                if s == 2 {
                    break;
                }
            }
            Err(e) => {
                let _ = writeln!(out, "[camera] status err {:?}", e);
                break;
            }
        }
    }
    let _ = writeln!(out, "status ={}", status);

    match cam.set_device_bandwidth(devid, 4) {
        Ok(r) => {
            let _ = writeln!(out, "set Bandwidth = {}", r);
        }
        Err(e) => {
            let _ = writeln!(out, "[camera] set bandwidth err {:?}", e);
        }
    }

    let cfg = DeviceConfig {
        ssize: core::mem::size_of::<DeviceConfig>() as u32,
        mask: CAM_CONFIG_MASK_ALL,
        width: 640,
        height: 480,
        x_offset: 0,
        y_offset: 0,
        h_divider: 0,
        v_divider: 0,
        framerate: 30,
    };
    if let Err(e) = cam.set_device_config(devid, &cfg) {
        let _ = writeln!(out, "[camera] set config err {:?}", e);
    }

    let mut info = prussia_devices::camera::DeviceInfo::default();
    if cam.get_device_info(devid, &mut info).is_ok() {
        let _ = writeln!(
            out,
            "info = {} ({})",
            info.product_name_str(),
            info.ssize
        );
    }

    // Capture and save jpg to host (bounded frame skipping).
    let jpg = unsafe { &mut (*core::ptr::addr_of_mut!(JPG_BUFFER)).0 };
    let mut frame_ret = 0i32;
    for _ in 0..1000 {
        match cam.extract_frame(devid, jpg) {
            Ok(n) if n > 0 => {
                frame_ret = n as i32;
                break;
            }
            Ok(_) => {
                let _ = writeln!(out, "frame skiped");
            }
            Err(e) => {
                let _ = writeln!(out, "error capturing image ({:?})", e);
                frame_ret = -1;
                break;
            }
        }
    }
    if frame_ret > 0 {
        let _ = writeln!(out, "frame captured");
        match FileIo::init() {
            Ok(io) => match io.open("host:image.jpg", O_WRONLY | O_CREAT | O_TRUNC) {
                Ok(mut f) => {
                    let _ = f.write(&jpg[..frame_ret as usize]);
                    let _ = f.close();
                }
                Err(e) => {
                    let _ = writeln!(out, "[camera] host image open err {:?}", e);
                }
            },
            Err(e) => {
                let _ = writeln!(out, "[camera] fileio init err {:?}", e);
            }
        }
        let _ = O_RDONLY;
    }

    let _ = writeln!(out, "[camera] OK");
    prussia_kernel::exit(0);
}
