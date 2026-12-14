//! USB camera client (ps2sdk `libps2cam` port): bind to the
//! PS2CAM IOP server, enumerate/open EyeToy-class devices, read
//! USB packets and reassemble frames to JPEG bytes.
//! `read_packet` pulls the packet payload from IOP memory with
//! `sceSifGetOtherData`, as upstream.

use core::convert::TryInto;

use prussia_kernel::sema::{Sema, SemaConfig};
use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// Camera RPC service id (`PS2_CAM_RPC_ID`).
pub const CAM_SID: i32 = 0x00FD_002;

/// `PS2CAM_RPC_GETIRXVERSION`.
pub const CMD_GET_VERSION: i32 = 40;
/// `PS2CAM_RPC_INITIALIZE`.
pub const CMD_INITIALIZE: i32 = 41;
/// `PS2CAM_RPC_GETDEVCOUNT`.
pub const CMD_GET_COUNT: i32 = 42;
/// `PS2CAM_RPC_OPENDEVICE`.
pub const CMD_OPEN: i32 = 43;
/// `PS2CAM_RPC_CLOSEDEVICE`.
pub const CMD_CLOSE: i32 = 44;
/// `PS2CAM_RPC_GETDEVSTATUS`.
pub const CMD_GET_STATUS: i32 = 45;
/// `PS2CAM_RPC_GETDEVINFO`.
pub const CMD_GET_INFO: i32 = 46;
/// `PS2CAM_RPC_SETDEVBANDWIDTH`.
pub const CMD_SET_BANDWIDTH: i32 = 47;
/// `PS2CAM_RPC_READPACKET`.
pub const CMD_READ_PACKET: i32 = 48;
/// `PS2CAM_RPC_SETLEDMODE`.
pub const CMD_SET_LED: i32 = 49;
/// `PS2CAM_RPC_SETDEVCONFIG`.
pub const CMD_SET_CONFIG: i32 = 50;

/// LED mode off.
pub const LED_OFF: i32 = 0;
/// LED mode on.
pub const LED_ON: i32 = 1;

/// Device status: not connected.
pub const STATUS_NOT_CONNECTED: i32 = 0;
/// Device status: connected, initializing.
pub const STATUS_CONNECTED: i32 = 1;
/// Device status: connected and ready.
pub const STATUS_CONNECTED_READY: i32 = 2;

/// Config mask: dimension.
pub const CONFIG_DIMENSION: u32 = 0x0000_0001;
/// Config mask: offset.
pub const CONFIG_OFFSET: u32 = 0x0000_0002;
/// Config mask: divider.
pub const CONFIG_DIVIDER: u32 = 0x0000_0004;
/// Config mask: frame rate.
pub const CONFIG_FRAMERATE: u32 = 0x0000_0008;

/// `PS2CAM_DEVICE_INFO` (88 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct DeviceInfo {
    /// Struct size.
    pub ssize: u32,
    /// Vendor id.
    pub vendor_id: u16,
    /// Product id.
    pub product_id: u16,
    /// Vendor string.
    pub vendor_name: [u8; 32],
    /// Product string.
    pub product_name: [u8; 32],
    /// Device model.
    pub model: [u8; 16],
}

const _: () = assert!(core::mem::size_of::<DeviceInfo>() == 88);

impl DeviceInfo {
    /// Vendor name as a string slice.
    pub fn vendor_name_str(&self) -> &str {
        let end = self.vendor_name.iter().position(|&b| b == 0).unwrap_or(32);
        core::str::from_utf8(&self.vendor_name[..end]).unwrap_or("")
    }

    /// Product name as a string slice.
    pub fn product_name_str(&self) -> &str {
        let end = self.product_name.iter().position(|&b| b == 0).unwrap_or(32);
        core::str::from_utf8(&self.product_name[..end]).unwrap_or("")
    }
}

/// `PS2CAM_DEVICE_CONFIG` (20 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct DeviceConfig {
    /// Struct size (20).
    pub ssize: u32,
    /// Mask of present fields (`CONFIG_*`).
    pub mask: u32,
    /// Horizontal resolution.
    pub width: u16,
    /// Vertical resolution.
    pub height: u16,
    /// X offset.
    pub x_offset: u16,
    /// Y offset.
    pub y_offset: u16,
    /// Horizontal divider.
    pub h_divider: u8,
    /// Vertical divider.
    pub v_divider: u8,
    /// Frame rate.
    pub framerate: u16,
}

const _: () = assert!(core::mem::size_of::<DeviceConfig>() == 20);

/// `EYETOY_FRAME_HEAD` (16 bytes): USB packet frame markers.
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FrameHead {
    magic1: u8,
    magic2: u8,
    magic3: u8,
    frame_type: u8,
    uk1: u8,
    uk2: u8,
    uk3: u8,
    uk4: u8,
    uk5: u8,
    frame: u8,
    uk6: u8,
    uk7: u8,
    uk8: u8,
    uk9: u8,
    lo: u8,
    hi: u8,
}

const PACKET_BUF_SIZE: usize = 896;

#[repr(C, align(16))]
struct PacketBuf([u8; PACKET_BUF_SIZE]);
#[repr(C, align(16))]
struct DataBuf([u8; 1024]);

static mut DATA: DataBuf = DataBuf([0; 1024]);
static mut CAMPACKET: PacketBuf = PacketBuf([0; PACKET_BUF_SIZE]);

/// USB camera client.
pub struct Ps2Cam {
    client: Option<Client>,
    sema: Option<Sema>,
    packet_len: usize,
}

impl Ps2Cam {
    /// Bind and initialise (`PS2CamInit(mode)`): `mode` is
    /// passed through to the IOP INITIALIZE command.
    pub fn init(mode: i32) -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(CAM_SID)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut client = match client {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        unsafe {
            let data = &mut *core::ptr::addr_of_mut!(DATA);
            data.0[0..4].copy_from_slice(&mode.to_ne_bytes());
            prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
            let send = core::slice::from_raw_parts(data.0.as_ptr(), 4);
            let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), 4);
            client.call(CMD_INITIALIZE, send, recv)?;
            prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
        }
        let sema = Sema::create(SemaConfig::binary()).map_err(|e| SifError(e.0))?;
        Ok(Self {
            client: Some(client),
            sema: Some(sema),
            packet_len: 0,
        })
    }

    fn call1(&mut self, cmd: i32, arg: i32) -> Result<i32> {
        unsafe {
            let data = &mut *core::ptr::addr_of_mut!(DATA);
            data.0[0..4].copy_from_slice(&arg.to_ne_bytes());
            prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
            let send = core::slice::from_raw_parts(data.0.as_ptr(), 4);
            let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), 4);
            let client = self.client.as_mut().expect("Ps2Cam not initialised");
            client.call(cmd, send, recv)?;
            prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
            Ok(i32::from_ne_bytes(data.0[0..4].try_into().unwrap()))
        }
    }

    /// IOP driver version (`PS2CamGetIRXVersion`).
    pub fn get_irx_version(&mut self) -> Result<i32> {
        self.call1(CMD_GET_VERSION, 0)
    }

    /// Connected device count (`PS2CamGetDeviceCount`).
    pub fn get_device_count(&mut self) -> Result<i32> {
        self.call1(CMD_GET_COUNT, 0)
    }

    /// Open device `index`; returns its handle (raw result).
    pub fn open_device(&mut self, index: i32) -> Result<i32> {
        self.call1(CMD_OPEN, index)
    }

    /// Close a device handle (`PS2CamCloseDevice`).
    pub fn close_device(&mut self, handle: i32) -> Result<i32> {
        self.call1(CMD_CLOSE, handle)
    }

    /// Device status (`PS2CamGetDeviceStatus`).
    pub fn get_device_status(&mut self, handle: i32) -> Result<i32> {
        self.call1(CMD_GET_STATUS, handle)
    }

    /// Device info (`PS2CamGetDeviceInfo`): the struct is sent
    /// (with its `ssize`) and returned in the same buffer.
    pub fn get_device_info(&mut self, handle: i32, info: &mut DeviceInfo) -> Result<i32> {
        info.ssize = core::mem::size_of::<DeviceInfo>() as u32;
        let send_len = 4 + info.ssize as usize;
        unsafe {
            let data = &mut *core::ptr::addr_of_mut!(DATA);
            data.0[0..4].copy_from_slice(&handle.to_ne_bytes());
            core::ptr::copy_nonoverlapping(
                info as *const DeviceInfo as *const u8,
                data.0.as_mut_ptr().add(4),
                info.ssize as usize,
            );
            prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(send_len));
            let send = core::slice::from_raw_parts(data.0.as_ptr(), send_len);
            let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), send_len);
            let client = self.client.as_mut().expect("Ps2Cam not initialised");
            client.call(CMD_GET_INFO, send, recv)?;
            prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(send_len));
            core::ptr::copy_nonoverlapping(
                data.0.as_ptr().add(4),
                info as *mut DeviceInfo as *mut u8,
                info.ssize as usize,
            );
            Ok(i32::from_ne_bytes(data.0[0..4].try_into().unwrap()))
        }
    }

    /// Set USB bandwidth reservation (`PS2CamSetDeviceBandwidth`).
    pub fn set_device_bandwidth(&mut self, handle: i32, bandwidth: u8) -> Result<i32> {
        unsafe {
            let data = &mut *core::ptr::addr_of_mut!(DATA);
            data.0[0..4].copy_from_slice(&handle.to_ne_bytes());
            data.0[4..8].copy_from_slice(&(bandwidth as i32).to_ne_bytes());
            prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(8));
            let send = core::slice::from_raw_parts(data.0.as_ptr(), 8);
            let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), 4);
            let client = self.client.as_mut().expect("Ps2Cam not initialised");
            client.call(CMD_SET_BANDWIDTH, send, recv)?;
            prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
            Ok(i32::from_ne_bytes(data.0[0..4].try_into().unwrap()))
        }
    }

    /// Set LED mode (`PS2CamSetLEDMode`).
    pub fn set_led_mode(&mut self, handle: i32, mode: i32) -> Result<i32> {
        unsafe {
            let data = &mut *core::ptr::addr_of_mut!(DATA);
            data.0[0..4].copy_from_slice(&handle.to_ne_bytes());
            data.0[4..8].copy_from_slice(&mode.to_ne_bytes());
            prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(8));
            let send = core::slice::from_raw_parts(data.0.as_ptr(), 8);
            let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), 4);
            let client = self.client.as_mut().expect("Ps2Cam not initialised");
            client.call(CMD_SET_LED, send, recv)?;
            prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
            Ok(i32::from_ne_bytes(data.0[0..4].try_into().unwrap()))
        }
    }

    /// Set device configuration (`PS2CamSetDeviceConfig`).
    pub fn set_device_config(&mut self, handle: i32, cfg: &DeviceConfig) -> Result<i32> {
        let send_len = 4 + cfg.ssize as usize;
        unsafe {
            let data = &mut *core::ptr::addr_of_mut!(DATA);
            data.0[0..4].copy_from_slice(&handle.to_ne_bytes());
            core::ptr::copy_nonoverlapping(
                cfg as *const DeviceConfig as *const u8,
                data.0.as_mut_ptr().add(4),
                cfg.ssize as usize,
            );
            prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(send_len));
            let send = core::slice::from_raw_parts(data.0.as_ptr(), send_len);
            let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), send_len);
            let client = self.client.as_mut().expect("Ps2Cam not initialised");
            client.call(CMD_SET_CONFIG, send, recv)?;
            prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(send_len));
            Ok(i32::from_ne_bytes(data.0[0..4].try_into().unwrap()))
        }
    }

    /// Read one USB packet into the internal capture buffer
    /// (`PS2CamReadPacket`); returns the packet byte count.
    /// The payload is pulled from IOP memory with
    /// `sceSifGetOtherData` and retrieved via [`Ps2Cam::packet`].
    pub fn read_packet(&mut self, handle: i32) -> Result<i32> {
        if let Some(sema) = &self.sema {
            let _ = sema.wait();
        }
        let result = (|| -> Result<i32> {
            let (ret, iop_addr) = unsafe {
                let data = &mut *core::ptr::addr_of_mut!(DATA);
                data.0[0..4].copy_from_slice(&handle.to_ne_bytes());
                prussia_kernel::sync_dcache(data.0.as_ptr(), data.0.as_ptr().add(4));
                let send = core::slice::from_raw_parts(data.0.as_ptr(), 4);
                let recv = core::slice::from_raw_parts_mut(data.0.as_mut_ptr(), 8);
                let client = self.client.as_mut().expect("Ps2Cam not initialised");
                client.call(CMD_READ_PACKET, send, recv)?;
                prussia_kernel::invalid_dcache(data.0.as_ptr(), data.0.as_ptr().add(8));
                (
                    i32::from_ne_bytes(data.0[0..4].try_into().unwrap()),
                    u32::from_ne_bytes(data.0[4..8].try_into().unwrap()),
                )
            };
            if ret < 0 {
                return Ok(ret);
            }
            let dest = unsafe { (*core::ptr::addr_of_mut!(CAMPACKET)).0.as_mut_ptr() };
            prussia_sif::server::get_other_data_simple(
                iop_addr as *const u8,
                dest,
                PACKET_BUF_SIZE,
            )?;
            prussia_kernel::invalid_dcache(dest, unsafe { dest.add(PACKET_BUF_SIZE) });
            self.packet_len = ret as usize;
            Ok(ret)
        })();
        if let Some(sema) = &self.sema {
            let _ = sema.signal();
        }
        result
    }

    /// The most recently read packet bytes.
    pub fn packet(&self) -> &[u8] {
        unsafe {
            let p = core::ptr::addr_of!(CAMPACKET) as *const u8;
            core::slice::from_raw_parts(p, self.packet_len)
        }
    }

    /// Reassemble one JPEG frame (`PS2CamExtractFrame` port):
    /// reads packets until the end-of-frame marker; returns
    /// the frame size written to `buffer`.
    pub fn extract_frame(&mut self, handle: i32, buffer: &mut [u8]) -> Result<usize> {
        let mut pos = 0usize;
        let mut capturing = false;
        loop {
            let ret = self.read_packet(handle)?;
            if ret < 0 {
                return Err(SifError(ret));
            }
            let ret = ret as usize;
            let head = unsafe {
                let p = (*core::ptr::addr_of!(CAMPACKET)).0.as_ptr() as *const FrameHead;
                core::ptr::read(p)
            };
            if head.magic2 == 0xff && head.magic3 == 0xff && ret != 0 {
                if head.frame_type == 0x50 && head.frame == 0x00 {
                    if capturing {
                        return Ok(pos);
                    }
                    if ret >= 16 {
                        let n = core::cmp::min(ret - 16, buffer.len() - pos);
                        buffer[pos..pos + n].copy_from_slice(&self.packet()[16..16 + n]);
                        pos += n;
                    }
                    capturing = true;
                } else if head.frame_type == 0x50 && head.frame == 0x01 {
                    // Frame head with no data.
                } else if head.frame_type == 0x51 && capturing {
                    let pic_size =
                        (((head.lo as usize) + ((head.hi as usize) << 8)) << 3);
                    return Ok(if pos == pic_size { pic_size } else { 0 });
                } else if capturing {
                    let n = core::cmp::min(ret, buffer.len() - pos);
                    buffer[pos..pos + n].copy_from_slice(&self.packet()[..n]);
                    pos += n;
                }
            } else if capturing && ret != 0 {
                let n = core::cmp::min(ret, buffer.len() - pos);
                buffer[pos..pos + n].copy_from_slice(&self.packet()[..n]);
                pos += n;
            }
        }
    }
}
