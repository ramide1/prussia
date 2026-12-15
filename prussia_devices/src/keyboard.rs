//! USB keyboard client (ps2sdk `ee/rpc/keyboard` libkbd
//! port): opens the IOP `usbkbd:dev` file device and drives
//! it through fileio reads + ioctls — normal (keymapped ASCII)
//! and raw (state+usage) read modes, LED state, repeat rate,
//! keymap upload (base/shift/caps + ctrl/alt/special maps),
//! block mode, buffer flush and keymap reset.
//!
//! Deviations from the C client (documented):
//! - [`Keyboard::init`] returns `Err` when the device cannot
//!   be opened, where upstream returns 0.
//! - Reads return `Ok(None)` for "no key/wrong mode" where
//!   upstream returns a 0 byte count. Raw reads return a
//!   single [`RawKey`] pair per call (plus a buffer variant
//!   returning the pair count, mirroring `read(...)/2`).
//! - The device file is opened per operation (the IOP
//!   driver's open is stateless; readmode/blocking are driver
//!   globals), avoiding a self-referential `File` handle.
//! - Upstream's `PS2KbdSetBlockingMode` never updates its
//!   cached mode (every call re-ioctls); preserved verbatim.

use prussia_fileio::{File, FileIo, O_RDONLY};
use prussia_sif::Result;

/// Device file (`PS2KBD_DEVFILE`).
pub const DEVFILE: &str = "usbkbd:dev";

/// LED: NumLock.
pub const LED_NUMLOCK: u8 = 1;
/// LED: CapsLock.
pub const LED_CAPSLOCK: u8 = 2;
/// LED: ScrollLock.
pub const LED_SCRLOCK: u8 = 4;
/// LED: Compose.
pub const LED_COMPOSE: u8 = 8;
/// LED: Kana.
pub const LED_KANA: u8 = 16;
/// LED mask (`PS2KBD_LED_MASK`).
pub const LED_MASK: u8 = 0x1F;

/// Modifier: left Ctrl.
pub const LEFT_CTRL: u8 = 1 << 0;
/// Modifier: left Shift.
pub const LEFT_SHIFT: u8 = 1 << 1;
/// Modifier: left Alt.
pub const LEFT_ALT: u8 = 1 << 2;
/// Modifier: left Gui.
pub const LEFT_GUI: u8 = 1 << 3;
/// Modifier: right Ctrl.
pub const RIGHT_CTRL: u8 = 1 << 4;
/// Modifier: right Shift.
pub const RIGHT_SHIFT: u8 = 1 << 5;
/// Modifier: right Alt.
pub const RIGHT_ALT: u8 = 1 << 6;
/// Modifier: right Gui.
pub const RIGHT_GUI: u8 = 1 << 7;
/// Any Ctrl (`PS2KBD_CTRL`).
pub const CTRL: u8 = LEFT_CTRL | RIGHT_CTRL;
/// Any Shift (`PS2KBD_SHIFT`).
pub const SHIFT: u8 = LEFT_SHIFT | RIGHT_SHIFT;
/// Any Alt (`PS2KBD_ALT`).
pub const ALT: u8 = LEFT_ALT | RIGHT_ALT;
/// Any Gui (`PS2KBD_GUI`).
pub const GUI: u8 = LEFT_GUI | RIGHT_GUI;

/// Raw state byte: key down (`PS2KBD_RAWKEY_DOWN`).
pub const RAWKEY_DOWN: u8 = 0xF0;
/// Raw state byte: key up (`PS2KBD_RAWKEY_UP`).
pub const RAWKEY_UP: u8 = 0xF1;

/// Normal (keymapped) read mode.
pub const READMODE_NORMAL: u32 = 1;
/// Raw read mode.
pub const READMODE_RAW: u32 = 2;

/// Blocking reads.
pub const BLOCKING: u32 = 1;
/// Non-blocking reads.
pub const NONBLOCKING: u32 = 0;

/// One raw key event (`kbd_rawkey`): state byte + HID usage.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RawKey {
    /// `RAWKEY_DOWN` or `RAWKEY_UP`.
    pub state: u8,
    /// USB HID usage code.
    pub key: u8,
}

/// Keymap set (`kbd_keymap`): base/shift/caps tables.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct KbdKeymap {
    /// Unshifted map (usage -> char).
    pub keymap: [u8; 256],
    /// Shifted map.
    pub shiftkeymap: [u8; 256],
    /// Caps-sensitive flags (1 = caps shifts this key).
    pub keycap: [u8; 256],
}

// IOCTL numbers (ps2kbd.h).
const IOCTL_SETREADMODE: i32 = 1;
const IOCTL_SETLEDS: i32 = 2;
const IOCTL_SETREPEATRATE: i32 = 3;
const IOCTL_SETKEYMAP: i32 = 4;
const IOCTL_SETCTRLMAP: i32 = 5;
const IOCTL_SETALTMAP: i32 = 6;
const IOCTL_SETSPECIALMAP: i32 = 7;
const IOCTL_SETBLOCKMODE: i32 = 8;
const IOCTL_FLUSHBUFFER: i32 = 9;
const IOCTL_RESETKEYMAP: i32 = 10;

/// USB keyboard client over the `usbkbd:` file device.
pub struct Keyboard {
    io: FileIo,
    readmode: u32,
    blockmode: u32,
}

impl Keyboard {
    /// Open the keyboard device (probes `usbkbd:dev` once;
    /// per-operation opens afterwards — see module docs).
    pub fn init() -> Result<Self> {
        let io = FileIo::init()?;
        {
            let _probe = io.open(DEVFILE, O_RDONLY)?;
        }
        Ok(Self {
            io,
            readmode: READMODE_NORMAL,
            blockmode: NONBLOCKING,
        })
    }

    fn open_file(&self) -> Result<File<'_>> {
        self.io.open(DEVFILE, O_RDONLY)
    }

    fn ioctl_word(&self, cmd: i32, word: u32) -> Result<()> {
        let file = self.open_file()?;
        let mut data = word.to_le_bytes();
        self.io.ioctl(file.fd(), cmd, &mut data)?;
        Ok(())
    }

    fn ioctl_bytes(&self, cmd: i32, data: &mut [u8]) -> Result<()> {
        let file = self.open_file()?;
        self.io.ioctl(file.fd(), cmd, data)?;
        Ok(())
    }

    /// Read one keymapped byte (`PS2KbdRead`); `None` when no
    /// key is buffered or the mode is not normal.
    pub fn read_key(&mut self) -> Result<Option<u8>> {
        if self.readmode != READMODE_NORMAL {
            return Ok(None);
        }
        let mut file = self.open_file()?;
        let mut buf = [0u8; 1];
        let n = file.read(&mut buf)?;
        Ok(if n == 1 { Some(buf[0]) } else { None })
    }

    /// Read one raw pair (`PS2KbdReadRaw`); `None` when no
    /// complete pair is buffered or the mode is not raw.
    pub fn read_raw(&mut self) -> Result<Option<RawKey>> {
        let mut buf = [0u8; 2];
        let n = self.read_raw_buf(&mut buf)?;
        Ok(if n == 1 {
            Some(RawKey {
                state: buf[0],
                key: buf[1],
            })
        } else {
            None
        })
    }

    /// Read raw pairs into `buf` (even length); returns the
    /// number of pairs read (upstream `read(...)/2`).
    pub fn read_raw_buf(&mut self, buf: &mut [u8]) -> Result<usize> {
        if self.readmode != READMODE_RAW {
            return Ok(0);
        }
        let mut file = self.open_file()?;
        let n = file.read(buf)?;
        Ok(n / 2)
    }

    /// Set read mode (`PS2KbdSetReadmode`); no-op when unchanged.
    pub fn set_read_mode(&mut self, mode: u32) -> Result<()> {
        if self.readmode != mode {
            self.readmode = mode;
            self.ioctl_word(IOCTL_SETREADMODE, mode)?;
        }
        Ok(())
    }

    /// Current cached read mode.
    pub fn read_mode(&self) -> u32 {
        self.readmode
    }

    /// Set blocking mode (`PS2KbdSetBlockingMode`). Upstream
    /// never updates its cached mode, so repeated calls
    /// re-issue the ioctl — preserved.
    pub fn set_blocking_mode(&mut self, mode: u32) -> Result<()> {
        if self.blockmode != mode {
            self.ioctl_word(IOCTL_SETBLOCKMODE, mode)?;
        }
        Ok(())
    }

    /// Set key repeat rate in ms (`PS2KbdSetRepeatRate`).
    pub fn set_repeat_rate(&mut self, repeat_ms: u32) -> Result<()> {
        self.ioctl_word(IOCTL_SETREPEATRATE, repeat_ms)
    }

    /// Set LED state on all keyboards (`PS2KbdSetLeds`).
    pub fn set_leds(&mut self, leds: u8) -> Result<()> {
        let file = self.open_file()?;
        let mut data = [leds];
        self.io.ioctl(file.fd(), IOCTL_SETLEDS, &mut data)?;
        Ok(())
    }

    /// Install base/shift/caps keymaps (`PS2KbdSetKeymap`).
    pub fn set_keymap(&mut self, keymaps: &KbdKeymap) -> Result<()> {
        let mut data = [0u8; 768];
        data[0..256].copy_from_slice(&keymaps.keymap);
        data[256..512].copy_from_slice(&keymaps.shiftkeymap);
        data[512..768].copy_from_slice(&keymaps.keycap);
        self.ioctl_bytes(IOCTL_SETKEYMAP, &mut data)
    }

    /// Install the Ctrl map (`PS2KbdSetCtrlmap`).
    pub fn set_ctrlmap(&mut self, map: &[u8; 256]) -> Result<()> {
        self.ioctl_bytes(IOCTL_SETCTRLMAP, &mut map.clone())
    }

    /// Install the Alt map (`PS2KbdSetAltmap`).
    pub fn set_altmap(&mut self, map: &[u8; 256]) -> Result<()> {
        self.ioctl_bytes(IOCTL_SETALTMAP, &mut map.clone())
    }

    /// Install the special-keys map (`PS2KbdSetSpecialmap`).
    pub fn set_specialmap(&mut self, map: &[u8; 256]) -> Result<()> {
        self.ioctl_bytes(IOCTL_SETSPECIALMAP, &mut map.clone())
    }

    /// Flush the internal line buffer (`PS2KbdFlushBuffer`).
    pub fn flush_buffer(&mut self) -> Result<()> {
        self.ioctl_word(IOCTL_FLUSHBUFFER, 0)
    }

    /// Restore the default US keymaps (`PS2KbdResetKeymap`).
    pub fn reset_keymap(&mut self) -> Result<()> {
        self.ioctl_word(IOCTL_RESETKEYMAP, 0)
    }
}
