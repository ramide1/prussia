//! Legacy `input`/`inputx` API (`pad_open` family) over the
//! modern pad client.
//!
//! Transliteration of ps2sdk `ee/input/src/input.c` (the
//! non-`_XINPUT` build; `inputx` is the same source with
//! multitap slot checks — here slots go through the
//! multitap-capable [`PadPort`] either way, so one code path
//! serves both). Upstream behaviours preserved verbatim:
//! - `set_mode` sends the *stored* mode (`pad->mode`, set by
//!   `open`) to `padSetMainMode`, not the `mode` argument —
//!   the argument only selects the dualshock/digital branch
//!   and the value stored on success.
//! - `pad_wait` spins through `ExecCmd`-family states until
//!   Stable/Error/Disconnected/FindCtp1 (recursive upstream,
//!   loop here; same observable behaviour).
//! - `init_actuators` sets status[0..4] and leaves [4..6]
//!   untouched; upstream leaves them uninitialised (`malloc`)
//!   — zeroed here (documented deviation, avoids leaking
//!   stack garbage into the align packet).
//!
//! Deviations: storage is owned Rust values instead of raw
//! `malloc` (the `Pad` lives in a static slot — one live
//! `LegacyPad` at a time, like the `Packet` singleton — so
//! this module never forces a global allocator on binaries
//! that link `prussia_pad`);
//! `pad_print_*` exist upstream only under `#ifdef DEBUG`
//! and are provided as [`LegacyPad::print_state`] /
//! [`LegacyPad::print_supported_modes`] writing to `EEOut`
//! only when the `debug-out` consumer enables them — they are
//! compiled out here: this crate has no debug-port dependency,
//! so state reporting is left to the caller via
//! [`LegacyPad::get_state`] + `state_int_to_string`.
//! `set_actuators` with no actuator initialised is a no-op
//! (upstream dereferences NULL).

use crate::{ButtonStatus, Pad, PadPort};

/// Single `Pad` storage slot. `PadPort` borrows it for
/// `'static`; the slot is occupied for the whole lifetime of
/// a `LegacyPad` and cleared on close/drop. Statically stored
/// (never stack) because the pad area it references is a DMA
/// target managed by the IOP.
static mut PAD_SLOT: Option<Pad> = None;

/// `MODE_DIGITAL` (`input.h`).
pub const MODE_DIGITAL: i32 = 0;
/// `MODE_ANALOG` (`input.h`).
pub const MODE_ANALOG: i32 = 1;
/// `MODE_UNLOCKED` (`input.h`, value of `PAD_MMODE_UNLOCK` is 2 in libpad).
pub const MODE_UNLOCKED: i32 = 0;
/// `MODE_LOCKED` (`input.h`).
pub const MODE_LOCKED: i32 = 1;

/// `PAD_TYPE_DIGITAL` (`libpad.h`).
pub const PAD_TYPE_DIGITAL: i32 = 0x4;
/// `PAD_TYPE_DUALSHOCK` (`libpad.h`).
pub const PAD_TYPE_DUALSHOCK: i32 = 0x7;
/// `PAD_MMODE_DIGITAL` (`libpad.h`).
pub const PAD_MMODE_DIGITAL: i32 = 0;
/// `PAD_MMODE_DUALSHOCK` (`libpad.h`).
pub const PAD_MMODE_DUALSHOCK: i32 = 1;
/// `PAD_MMODE_UNLOCK` (`libpad.h`).
pub const PAD_MMODE_UNLOCK: i32 = 2;
/// `PAD_MMODE_LOCK` (`libpad.h`).
pub const PAD_MMODE_LOCK: i32 = 3;

/// `actuator_t` (`input.h`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Actuator {
    /// Small motor on/off (0/1).
    pub small: i8,
    /// Large motor power.
    pub large: u8,
    /// 6-byte actuator status sent to the pad.
    pub status: [i8; 6],
}

/// `pad_t` (`input.h`): an opened pad with upstream's cached
/// state fields. `buttons` is refreshed by
/// [`LegacyPad::get_buttons`] (upstream `pad_get_buttons`).
pub struct LegacyPad {
    port: Option<PadPort<'static>>,
    port_no: u32,
    slot_no: u32,
    mode: i32,
    lock: i32,
    typ: i32,
    state: i8,
    last_state: i8,
    num_modes: i8,
    sensitivity: i8,
    buttons: ButtonStatus,
    actuator: Option<Actuator>,
}

impl LegacyPad {
    /// `pad_open(port, slot, mode, lock)`: `None` for `port > 1`,
    /// for `slot != 0` (non-XINPUT upstream check; multitap
    /// slots are reachable through the modern `PadPort` API),
    /// or when pad init/open fails. Runs `pad_wait` then
    /// `pad_set_mode(mode, lock)`, as upstream.
    pub fn open(port: u32, slot: u32, mode: i32, lock: i32) -> Option<Self> {
        if port > 1 {
            return None;
        }
        if slot != 0 {
            return None;
        }
        // SAFETY: the slot is checked empty, filled once, and
        // cleared only after the port borrowing it is dropped
        // (`Drop`/`close`). One live `LegacyPad` at a time.
        let slot_ref: &mut Option<Pad> = unsafe { &mut *core::ptr::addr_of_mut!(PAD_SLOT) };
        if slot_ref.is_some() {
            return None;
        }
        *slot_ref = Some(Pad::init().ok()?);
        let pad_ref: &'static mut Pad = slot_ref.as_mut().expect("slot just filled");
        let pp = match pad_ref.open(port, slot) {
            Ok(p) => p,
            Err(_) => {
                clear_slot();
                return None;
            }
        };
        // SAFETY: `pad_ref` points into the static slot, which
        // never moves and outlives this `LegacyPad`.
        let pp_static: PadPort<'static> = unsafe { core::mem::transmute(pp) };
        let mut legacy = Self {
            port: Some(pp_static),
            port_no: port,
            slot_no: slot,
            mode,
            lock,
            typ: PAD_TYPE_DIGITAL,
            state: 0,
            last_state: 0,
            num_modes: -1,
            sensitivity: 0,
            buttons: ButtonStatus::default(),
            actuator: None,
        };
        legacy.wait();
        legacy.set_mode(mode, lock);
        Some(legacy)
    }

    /// `pad_close`: closes the port (upstream `padPortClose`
    /// via `PadPort` drop), clears the static slot, and
    /// releases the subsystem.
    pub fn close(mut self) {
        if let Some(p) = self.port.take() {
            drop(p);
        }
        clear_slot();
    }

    /// Port number (`pad_t.port`).
    pub fn port_no(&self) -> u32 {
        self.port_no
    }

    /// Slot number (`pad_t.slot`).
    pub fn slot_no(&self) -> u32 {
        self.slot_no
    }

    /// Latest button status cached by [`LegacyPad::get_buttons`].
    pub fn buttons(&self) -> &ButtonStatus {
        &self.buttons
    }

    /// Actuator state, if [`LegacyPad::init_actuators`] allocated it.
    pub fn actuator(&self) -> Option<&Actuator> {
        self.actuator.as_ref()
    }

    /// `pad_get_buttons` (inline upstream): read the latest
    /// frame into the cached button status.
    pub fn get_buttons(&mut self) {
        if let Some(p) = self.port.as_ref() {
            p.read(&mut self.buttons);
        }
    }

    /// `pad_get_state`: refresh and return the cached raw state.
    pub fn get_state(&mut self) -> i32 {
        self.state = match self.port.as_ref() {
            Some(p) => p.state().raw() as i8,
            None => 0,
        };
        self.state as i32
    }

    /// `pad_wait`: spin until Stable/Error/Disconnected/FindCtp1,
    /// tracking `last_state` as upstream (loop instead of the
    /// upstream recursion).
    pub fn wait(&mut self) {
        loop {
            self.get_state();
            if self.state != self.last_state {
                self.last_state = self.state;
            }
            match self.state {
                6 | 7 | 0 | 2 => return, // STABLE, ERROR, DISCONN, FINDCTP1
                _ => continue,
            }
        }
    }

    /// `pad_get_num_modes`: `padInfoMode(PAD_MODETABLE, -1)`,
    /// cached in the upstream `char` field (truncating cast).
    pub fn get_num_modes(&mut self) -> i32 {
        self.num_modes = match self.port.as_mut() {
            Some(p) => p.info_mode(PadPort::MODE_TABLE, -1) as i8,
            None => -1,
        };
        self.num_modes as i32
    }

    /// `pad_has_type`: 1 when `typ` is among the supported modes
    /// (or the device reports 0 modes and `typ` is digital).
    pub fn has_type(&mut self, typ: i32) -> i32 {
        if self.num_modes < 0 {
            self.get_num_modes();
        }
        if self.num_modes == 0 && typ == PAD_TYPE_DIGITAL {
            return 1;
        }
        let mut i = 0;
        while i < self.num_modes as i32 {
            let m = match self.port.as_mut() {
                Some(p) => p.info_mode(PadPort::MODE_TABLE, i),
                None => 0,
            };
            if m == typ {
                return 1;
            }
            i += 1;
        }
        0
    }

    /// `pad_get_type`: `padInfoMode(PAD_MODECURID, 0)`, cached.
    pub fn get_type(&mut self) -> i32 {
        self.typ = match self.port.as_mut() {
            Some(p) => p.info_mode(PadPort::MODE_CUR_ID, 0),
            None => PAD_TYPE_DIGITAL,
        };
        self.typ
    }

    /// `pad_get_mode`: the stored mode (`PAD_MMODE_*`).
    pub fn get_mode(&self) -> i32 {
        self.mode
    }

    /// `pad_set_mode(mode, lock)`, upstream bug preserved: the
    /// value sent to the pad is the *stored* mode, not `mode`.
    pub fn set_mode(&mut self, mode: i32, lock: i32) {
        self.lock = if lock == PAD_MMODE_LOCK { PAD_MMODE_LOCK } else { PAD_MMODE_UNLOCK };
        let mut status = 0;
        if mode == PAD_MMODE_DUALSHOCK || mode == PAD_TYPE_DUALSHOCK {
            if self.has_type(PAD_TYPE_DUALSHOCK) != 0 {
                if let Some(p) = self.port.as_mut() {
                    status = p.set_main_mode(self.mode, self.lock).unwrap_or(0);
                }
            }
            if status != 0 {
                self.mode = PAD_MMODE_DUALSHOCK;
            }
        } else {
            if self.has_type(PAD_TYPE_DIGITAL) != 0 {
                if let Some(p) = self.port.as_mut() {
                    status = p.set_main_mode(self.mode, self.lock).unwrap_or(0);
                }
            }
            if status != 0 {
                self.mode = PAD_MMODE_DIGITAL;
            }
        }
        if status != 0 {
            self.wait();
        }
    }

    /// `pad_set_sensitivity(enable)`: enters/exits pressure mode
    /// when the pad reports press-mode support (cached in the
    /// upstream `sensitivity` field).
    pub fn set_sensitivity(&mut self, enable: bool) {
        let supported = match self.port.as_mut() {
            Some(p) => p.info_press_mode().unwrap_or(false),
            None => false,
        };
        if supported {
            self.wait();
            self.sensitivity = 1;
        } else {
            self.wait();
            self.sensitivity = 0;
            return;
        }
        if let Some(p) = self.port.as_mut() {
            if enable {
                let _ = p.enter_press_mode();
            } else {
                let _ = p.exit_press_mode();
            }
        }
    }

    /// Cached sensitivity flag (`pad_t.sensitivity`, 0/1).
    pub fn sensitivity(&self) -> i8 {
        self.sensitivity
    }

    /// `pad_init_actuators` (non-XINPUT upstream path: requires
    /// a nonzero `PAD_MODECUREXID`): allocates the actuator on
    /// first call, resets it, waits, aligns, waits.
    pub fn init_actuators(&mut self) {
        if self.actuator.is_none() {
            let exid_ok = match self.port.as_mut() {
                Some(p) => p.info_mode(PadPort::MODE_CUR_EXID, 0) != 0,
                None => false,
            };
            if exid_ok {
                self.wait();
                self.actuator = Some(Actuator::default());
            } else {
                self.wait();
                return;
            }
        }
        let act = self.actuator.as_mut().expect("actuator just allocated");
        act.small = 0;
        act.large = 0x00;
        act.status[0] = 0;
        act.status[1] = 1;
        act.status[2] = -1; // 0xFF upstream
        act.status[3] = -1; // 0xFF upstream
        // status[4..6]: uninitialised upstream, zeroed here.
        act.status[4] = 0;
        act.status[5] = 0;
        let status = act.status;
        self.wait();
        if let Some(p) = self.port.as_mut() {
            let _ = p.set_act_align(&status);
        }
        self.wait();
    }

    /// `pad_set_actuators(small, large)`: drives the actuators
    /// directly. No-op when actuators were never initialised
    /// (upstream dereferences the NULL pointer).
    pub fn set_actuators(&mut self, small: i32, large: u8) {
        let Some(act) = self.actuator.as_mut() else {
            return;
        };
        act.small = if small == 0 { 0 } else { 1 };
        act.large = large;
        act.status[0] = act.small;
        act.status[1] = large as i8;
        let status = act.status;
        if let Some(p) = self.port.as_mut() {
            let _ = p.set_act_direct(&status);
        }
    }
}

fn clear_slot() {
    // SAFETY: called only after the borrowing port is dropped.
    let slot_ref: &mut Option<Pad> = unsafe { &mut *core::ptr::addr_of_mut!(PAD_SLOT) };
    *slot_ref = None;
}

impl Drop for LegacyPad {
    fn drop(&mut self) {
        // Close the port through its borrow before clearing
        // the static slot it points into.
        if let Some(p) = self.port.take() {
            drop(p);
        }
        clear_slot();
    }
}
