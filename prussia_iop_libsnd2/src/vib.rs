//! Vibrato entry points (`vm_vib.c`). Upstream implements all of them as
//! empty stubs, so these are no-ops.

/// `SeVibOn` (`vm_vib.c`).
pub fn SeVibOn() {}

/// `SeVibOff` (`vm_vib.c`, static).
fn SeVibOff() {}

/// `SetVib` (`vm_vib.c`).
pub fn SetVib() {}

/// `SsUtVibrateOn` (`vm_vib.c`).
pub fn SsUtVibrateOn() {}

/// `SsUtVibrateOff` (`vm_vib.c`).
pub fn SsUtVibrateOff() {
    SeVibOff();
}
