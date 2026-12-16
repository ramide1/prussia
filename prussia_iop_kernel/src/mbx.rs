//! IOP message boxes (`thmsgbx`: `CreateMbx`/`SendMbx`/`ReceiveMbx`/
//! `PollMbx` + `i*` variants). Messages are pointer-sized words passed
//! by reference through the mailbox queue.

use crate::imports as imp;
use crate::{check, InInterrupt, Result};
use core::ffi::c_void;

/// Mailbox attribute (`MA_THFIFO`): FIFO wakeup order.
pub const MA_THFIFO: u32 = 0;
/// Mailbox attribute (`MA_THPRI`): priority wakeup order.
pub const MA_THPRI: u32 = 1;

/// `iop_mbx_t` — creation parameters handed to `CreateMbx`
/// (layout from ps2sdk `thmsgbx.h`: attr/option only).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct IopMbx {
    /// Attributes.
    pub attr: u32,
    /// Option field (keep 0).
    pub option: u32,
}

const _: () = assert!(core::mem::size_of::<IopMbx>() == 8);

/// `iop_mbx_status_t` — `ReferMbxStatus` result (thmsgbx.h).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct IopMbxStatus {
    /// Attributes.
    pub attr: u32,
    /// Option field.
    pub option: u32,
    /// Threads currently waiting.
    pub num_wait_threads: i32,
    /// Queued messages.
    pub num_message: i32,
    /// Oldest queued message packet (`iop_message_t *`).
    pub top_packet: *mut c_void,
    /// Reserved.
    pub reserved: [i32; 2],
}

const _: () = assert!(core::mem::size_of::<IopMbxStatus>() == 28);

/// An IOP message box. Dropping deletes it (`DeleteMbx`).
pub struct Mbx {
    id: i32,
}

impl Mbx {
    /// Create a mailbox (`CreateMbx`, thmsgbx ordinal 4).
    pub fn create(attr: u32) -> Result<Self> {
        let param = IopMbx { attr, option: 0 };
        let id = unsafe { imp::CreateMbx(&param as *const IopMbx as *const c_void) };
        check(id).map(|id| Self { id })
    }

    /// Raw kernel mailbox id.
    pub fn id(&self) -> i32 {
        self.id
    }

    /// Send a message (`SendMbx`, ordinal 6).
    pub fn send(&self, msg: *mut c_void) -> Result<()> {
        check(unsafe { imp::SendMbx(self.id, msg) }).map(|_| ())
    }

    /// `iSendMbx` (ordinal 7), from interrupt context.
    pub fn i_send(&self, _token: &InInterrupt, msg: *mut c_void) -> Result<()> {
        check(unsafe { imp::iSendMbx(self.id, msg) }).map(|_| ())
    }

    /// Receive a message, blocking while empty (`ReceiveMbx`, 8).
    /// `flag` in C is a wait flag word (0 = block); 0 is passed here.
    pub fn receive(&self) -> Result<*mut c_void> {
        let mut msg: *mut c_void = core::ptr::null_mut();
        check(unsafe { imp::ReceiveMbx(self.id, &mut msg, 0) })?;
        Ok(msg)
    }

    /// Non-blocking receive (`PollMbx`, ordinal 9).
    pub fn poll_receive(&self) -> Result<Option<*mut c_void>> {
        let mut msg: *mut c_void = core::ptr::null_mut();
        let r = unsafe { imp::PollMbx(self.id, &mut msg) };
        if r >= 0 {
            Ok(Some(msg))
        } else {
            Err(crate::IopError(r))
        }
    }

    /// Mailbox status (`ReferMbxStatus`, ordinal 11).
    pub fn refer_status(&self) -> Result<IopMbxStatus> {
        let mut info = IopMbxStatus::default();
        check(unsafe { imp::ReferMbxStatus(self.id, &mut info as *mut IopMbxStatus as *mut c_void) })?;
        Ok(info)
    }

    /// `iReferMbxStatus` (ordinal 12), from interrupt context.
    pub fn i_refer_status(&self, _token: &InInterrupt) -> Result<IopMbxStatus> {
        let mut info = IopMbxStatus::default();
        check(unsafe { imp::iReferMbxStatus(self.id, &mut info as *mut IopMbxStatus as *mut c_void) })?;
        Ok(info)
    }

    /// Delete the mailbox now (`DeleteMbx`, ordinal 5).
    pub fn delete(self) -> Result<()> {
        let id = self.id;
        core::mem::forget(self);
        check(unsafe { imp::DeleteMbx(id) }).map(|_| ())
    }
}

impl Drop for Mbx {
    fn drop(&mut self) {
        unsafe {
            let _ = imp::DeleteMbx(self.id);
        }
    }
}
