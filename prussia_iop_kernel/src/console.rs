//! IOP console output: `fmt::Write` over the kernel `Kprintf`
//! (sysmem ordinal 14), buffered so each flush passes one
//! NUL-terminated string.

use core::fmt;

/// `fmt::Write` console backed by the IOP `Kprintf` import.
pub struct IopConsole {
    buf: [u8; 128],
    len: usize,
}

impl IopConsole {
    /// New empty console writer.
    pub const fn new() -> Self {
        Self {
            buf: [0; 128],
            len: 0,
        }
    }

    /// Flush any buffered output to the IOP console.
    pub fn flush(&mut self) {
        self.flush_buf();
    }

    fn flush_buf(&mut self) {
        if self.len == 0 {
            return;
        }
        self.buf[self.len] = 0;
        unsafe {
            crate::imports::Kprintf(self.buf.as_ptr());
        }
        self.len = 0;
    }
}

impl fmt::Write for IopConsole {
    /// Bypass the `SpecWriteFmt` specialization of the default method:
    /// its instantiation for `IopConsole` makes LLVM share one `%hi`
    /// relocation between two `%lo` loads, which srxfixup IRX1 rejects.
    fn write_fmt(&mut self, args: fmt::Arguments<'_>) -> fmt::Result {
        fmt::write(self, args)
    }

    fn write_str(&mut self, s: &str) -> fmt::Result {
        for &byte in s.as_bytes() {
            if self.len >= self.buf.len() - 1 {
                self.flush_buf();
            }
            self.buf[self.len] = byte;
            self.len += 1;
            if byte == b'\n' {
                self.flush_buf();
            }
        }
        Ok(())
    }
}

impl Default for IopConsole {
    fn default() -> Self {
        Self::new()
    }
}
