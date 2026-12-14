use crate::devices::traits;

/// SBUS Interface 0, for reading data from the Input/Output Processor.
pub struct Sif0;
/// SBUS Interface 1, for writing data to the Input/Output Processor.
pub struct Sif1;
/// SBUS Interface 2, for reading/writing debugging data to the Input/Output Processor.
pub struct Sif2;

impl traits::Address for Sif0 {
    const CONTROL: *mut usize = 0x1000_c000 as *mut usize;
    const ADDRESS: *mut usize = 0x1000_c010 as *mut usize;
    const TAG_ADDRESS: *mut usize = 0x1000c030 as *mut usize;
    const CHANNEL: u32 = 5;
    const COUNT: *mut usize = 0x1000_c020 as *mut usize;
}

impl traits::ReadChannel for Sif0 {}

impl traits::Address for Sif1 {
    const CONTROL: *mut usize = 0x1000_c400 as *mut usize;
    const ADDRESS: *mut usize = 0x1000_c410 as *mut usize;
    const TAG_ADDRESS: *mut usize = 0x1000c430 as *mut usize;
    const CHANNEL: u32 = 6;
    const COUNT: *mut usize = 0x1000_c420 as *mut usize;
}

impl traits::WriteChannel for Sif1 {}

impl traits::Address for Sif2 {
    const CONTROL: *mut usize = 0x1000_c800 as *mut usize;
    const ADDRESS: *mut usize = 0x1000_c810 as *mut usize;
    const TAG_ADDRESS: *mut usize = 0x1000c830 as *mut usize;
    const CHANNEL: u32 = 7;
    const COUNT: *mut usize = 0x1000_c820 as *mut usize;
}

impl traits::ReadChannel for Sif2 {}
impl traits::WriteChannel for Sif2 {}
