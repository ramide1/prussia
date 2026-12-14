//! SECR security client (ps2sdk `libsecr`, AFL 2.0): KELF
//! download/boot decryption handshake against the seven
//! secrman IOP servers (one bind per operation group). All
//! operations share one 4 KiB RPC buffer, as upstream.

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

const SID_DOWNLOAD_HEADER: i32 = 0x8000_0A01u32 as i32;
const SID_DOWNLOAD_BLOCK: i32 = 0x8000_0A02u32 as i32;
const SID_DOWNLOAD_GET_KBIT: i32 = 0x8000_0A03u32 as i32;
const SID_DOWNLOAD_GET_KC: i32 = 0x8000_0A04u32 as i32;
const SID_DOWNLOAD_GET_ICVPS2: i32 = 0x8000_0A05u32 as i32;
const SID_DISK_BOOT_HEADER: i32 = 0x8000_0A06u32 as i32;
const SID_DISK_BOOT_BLOCK: i32 = 0x8000_0A07u32 as i32;

/// `SecrBitBlockData_t` (16 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct BitBlockData {
    /// Size of data block.
    pub size: u32,
    /// Flags: 0x01 signed, 0x02 encrypted.
    pub flags: u32,
    /// Checksum.
    pub checksum: [u8; 8],
}

/// `SecrBitTableHeader_t` (8 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct BitTableHeader {
    /// KELF header size.
    pub headersize: u32,
    /// Number of blocks in the KELF file.
    pub block_count: u8,
    /// Padding.
    pub pad1: u8,
    /// Padding.
    pub pad2: u8,
    /// Padding.
    pub pad3: u8,
}

/// `SecrBitTable_t`: header plus up to 63 block entries.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct BitTable {
    /// Table header.
    pub header: BitTableHeader,
    /// Block entries.
    pub blocks: [BitBlockData; 63],
}

impl Default for BitTable {
    fn default() -> Self {
        Self {
            header: BitTableHeader::default(),
            blocks: [BitBlockData::default(); 63],
        }
    }
}

/// `SecrKELFHeader_t` (32 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct KelfHeader {
    /// User header bytes.
    pub user_header: [u8; 16],
    /// Size of data blocks (decrypted ELF size).
    pub elf_size: u32,
    /// KELF header size.
    pub kelf_header_size: u16,
    /// Unknown.
    pub unknown5: u16,
    /// Controls the layout of the KELF header.
    pub flags: u16,
    /// Number of entries in the bit table.
    pub bit_count: u16,
    /// MG zones.
    pub mg_zones: u32,
}

const _: () = assert!(core::mem::size_of::<KelfHeader>() == 32);
const _: () = assert!(core::mem::size_of::<BitTableHeader>() == 8);
const _: () = assert!(core::mem::size_of::<BitBlockData>() == 16);

#[repr(C)]
struct DownloadHeaderParams {
    port: i32,
    slot: i32,
    buffer: [u8; 0x400],
    bit_table: BitTable,
    size: i32,
    result: i32,
}

#[repr(C)]
struct DownloadBlockParams {
    buffer: [u8; 0x400],
    size: i32,
    result: i32,
}

#[repr(C)]
struct GetKeyParams {
    port: i32,
    slot: i32,
    key: [u8; 16],
    result: i32,
}

#[repr(C)]
struct GetIcvps2Params {
    icvps2: [u8; 8],
    result: i32,
}

#[repr(C)]
struct DiskBootHeaderParams {
    buffer: [u8; 0x400],
    bit_table: BitTable,
    size: i32,
    result: i32,
}

#[repr(C)]
struct DiskBootBlockParams {
    source: [u8; 0x400],
    destination: [u8; 0x400],
    size: i32,
    result: i32,
}

#[repr(C, align(16))]
struct RpcBuf([u8; 0x1000]);
static mut RPC_BUF: RpcBuf = RpcBuf([0; 0x1000]);

/// SECR client (seven secrman server binds).
pub struct Secr {
    clients: [Option<Client>; 7],
}

impl Secr {
    /// Bind all seven secrman servers (`SecrInit` equivalent,
    /// bounded retries instead of upstream's endless loops).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        const SIDS: [i32; 7] = [
            SID_DOWNLOAD_HEADER,
            SID_DOWNLOAD_BLOCK,
            SID_DOWNLOAD_GET_KBIT,
            SID_DOWNLOAD_GET_KC,
            SID_DOWNLOAD_GET_ICVPS2,
            SID_DISK_BOOT_HEADER,
            SID_DISK_BOOT_BLOCK,
        ];
        let mut clients: [Option<Client>; 7] = [None, None, None, None, None, None, None];
        for (i, sid) in SIDS.iter().enumerate() {
            let mut bound = None;
            for _ in 0..2000 {
                let c = Client::bind(*sid)?;
                if c.server_bound() {
                    bound = Some(c);
                    break;
                }
            }
            clients[i] = Some(match bound {
                Some(c) => c,
                None => return Err(SifError(E_RPC_BIND)),
            });
        }
        Ok(Self { clients })
    }

    fn call(&mut self, slot: usize) -> Result<()> {
        let buf = unsafe { &mut *core::ptr::addr_of_mut!(RPC_BUF) };
        prussia_kernel::sync_dcache(buf.0.as_ptr(), unsafe { buf.0.as_ptr().add(0x1000) });
        let send = unsafe { core::slice::from_raw_parts((*core::ptr::addr_of!(RPC_BUF)).0.as_ptr(), 0x1000) };
        let recv = unsafe { core::slice::from_raw_parts_mut(buf.0.as_mut_ptr(), 0x1000) };
        let client = self.clients[slot].as_mut().expect("Secr not initialised");
        client.call(1, send, recv)?;
        prussia_kernel::invalid_dcache(buf.0.as_ptr(), unsafe { buf.0.as_ptr().add(0x1000) });
        Ok(())
    }

    /// Download/decrypt a KELF header from a memory card
    /// (`SecrDownloadHeader`); `buffer` is the 0x400-byte header
    /// block in/out.
    pub fn download_header(
        &mut self,
        port: i32,
        slot: i32,
        buffer: &mut [u8; 0x400],
        bit_table: &mut BitTable,
        psize: Option<&mut i32>,
    ) -> Result<i32> {
        unsafe {
            let buf = &mut *core::ptr::addr_of_mut!(RPC_BUF);
            buf.0.fill(0);
            let p = buf.0.as_mut_ptr() as *mut DownloadHeaderParams;
            (*p).port = port;
            (*p).slot = slot;
            (*p).buffer.copy_from_slice(buffer);
        }
        self.call(0)?;
        let p = unsafe { core::ptr::addr_of!(RPC_BUF) as *const DownloadHeaderParams };
        let size = unsafe { (*p).size };
        let result = unsafe { (*p).result };
        unsafe {
            core::ptr::copy_nonoverlapping(
                &(*p).bit_table as *const BitTable as *const u8,
                bit_table as *mut BitTable as *mut u8,
                size.max(0) as usize,
            );
            // The (possibly decrypted) header comes back in the
            // buffer field.
            buffer.copy_from_slice(&(*p).buffer);
        }
        if let Some(out) = psize {
            *out = size;
        }
        Ok(result)
    }

    /// Download/decrypt one data block (`SecrDownloadBlock`):
    /// `src` (with `size` valid bytes) is encrypted in place on
    /// the IOP side; the caller applies the result to its buffer.
    pub fn download_block(&mut self, src: &[u8], size: u32) -> Result<i32> {
        unsafe {
            let buf = &mut *core::ptr::addr_of_mut!(RPC_BUF);
            buf.0.fill(0);
            let p = buf.0.as_mut_ptr() as *mut DownloadBlockParams;
            let n = core::cmp::min(src.len(), 0x400);
            core::ptr::copy_nonoverlapping(src.as_ptr(), p as *mut u8, n);
            (*p).size = size as i32;
        }
        self.call(1)?;
        Ok(unsafe { (*(core::ptr::addr_of!(RPC_BUF) as *const DownloadBlockParams)).result })
    }

    fn get_key(&mut self, slot: usize, port: i32, card_slot: i32, out: &mut [u8; 16]) -> Result<i32> {
        unsafe {
            let buf = &mut *core::ptr::addr_of_mut!(RPC_BUF);
            buf.0.fill(0);
            let p = buf.0.as_mut_ptr() as *mut GetKeyParams;
            (*p).port = port;
            (*p).slot = card_slot;
        }
        self.call(slot)?;
        let p = unsafe { core::ptr::addr_of!(RPC_BUF) as *const GetKeyParams };
        out.copy_from_slice(&unsafe { (*p).key });
        Ok(unsafe { (*p).result })
    }

    /// Get the card Kbit (`SecrDownloadGetKbit`).
    pub fn download_get_kbit(&mut self, port: i32, slot: i32, kbit: &mut [u8; 16]) -> Result<i32> {
        self.get_key(2, port, slot, kbit)
    }

    /// Get the card Kc (`SecrDownloadGetKc`).
    pub fn download_get_kc(&mut self, port: i32, slot: i32, kc: &mut [u8; 16]) -> Result<i32> {
        self.get_key(3, port, slot, kc)
    }

    /// Get the ICVPS2 (`SecrDownloadGetICVPS2`).
    pub fn download_get_icvps2(&mut self, icvps2: &mut [u8; 8]) -> Result<i32> {
        unsafe {
            (*core::ptr::addr_of_mut!(RPC_BUF)).0.fill(0);
        }
        self.call(4)?;
        let p = unsafe { core::ptr::addr_of!(RPC_BUF) as *const GetIcvps2Params };
        icvps2.copy_from_slice(&unsafe { (*p).icvps2 });
        Ok(unsafe { (*p).result })
    }

    /// Decrypt a disk-boot KELF header (`SecrDiskBootHeader`).
    pub fn disk_boot_header(
        &mut self,
        buffer: &mut [u8; 0x400],
        bit_table: &mut BitTable,
        psize: Option<&mut i32>,
    ) -> Result<i32> {
        unsafe {
            let buf = &mut *core::ptr::addr_of_mut!(RPC_BUF);
            buf.0.fill(0);
            let p = buf.0.as_mut_ptr() as *mut DiskBootHeaderParams;
            (*p).buffer.copy_from_slice(buffer);
        }
        self.call(5)?;
        let p = unsafe { core::ptr::addr_of!(RPC_BUF) as *const DiskBootHeaderParams };
        let size = unsafe { (*p).size };
        let result = unsafe { (*p).result };
        unsafe {
            core::ptr::copy_nonoverlapping(
                &(*p).bit_table as *const BitTable as *const u8,
                bit_table as *mut BitTable as *mut u8,
                size.max(0) as usize,
            );
            // The decrypted header comes back in the buffer field.
            buffer.copy_from_slice(&(*p).buffer);
        }
        if let Some(out) = psize {
            *out = size;
        }
        Ok(result)
    }

    /// Decrypt one disk-boot block into `dst` (`SecrDiskBootBlock`).
    pub fn disk_boot_block(&mut self, src: &[u8], dst: &mut [u8], size: u32) -> Result<i32> {
        unsafe {
            let buf = &mut *core::ptr::addr_of_mut!(RPC_BUF);
            buf.0.fill(0);
            let p = buf.0.as_mut_ptr() as *mut DiskBootBlockParams;
            let n = core::cmp::min(src.len(), 0x400);
            core::ptr::copy_nonoverlapping(src.as_ptr(), p as *mut u8, n);
            (*p).size = size as i32;
        }
        self.call(6)?;
        let p = unsafe { core::ptr::addr_of!(RPC_BUF) as *const DiskBootBlockParams };
        let result = unsafe { (*p).result };
        let n = core::cmp::min(size as usize, dst.len());
        dst[..n].copy_from_slice(&unsafe { (*p).destination }[..n]);
        Ok(result)
    }

    /// Full encrypted-file download (`SecrDownloadFile` port):
    /// header + encrypted blocks + kbit/kc/icvps2 store-back,
    /// in place over `buffer`.
    pub fn download_file(&mut self, port: i32, slot: i32, buffer: &mut [u8]) -> Result<()> {
        if buffer.len() < 0x400 {
            return Err(SifError(-1));
        }
        let mut header_block = [0u8; 0x400];
        header_block.copy_from_slice(&buffer[..0x400]);
        let mut table = BitTable::default();
        if self.download_header(port, slot, &mut header_block, &mut table, None)? == 0 {
            return Err(SifError(-1));
        }
        buffer[..0x400].copy_from_slice(&header_block);
        if table.header.block_count > 0 {
            let mut offset = table.header.headersize as usize;
            for i in 0..table.header.block_count as usize {
                let block = &table.blocks[i];
                if block.flags & 2 != 0 {
                    let end = offset + block.size as usize;
                    if end > buffer.len() {
                        return Err(SifError(-1));
                    }
                    // The IOP decrypts the staged copy; upstream
                    // relies on the server writing back through
                    // the shared buffer -- our download_block
                    // stages a copy, so write the result back by
                    // re-reading the RPC buffer destination:
                    // (server leaves decrypted bytes in its
                    // buffer field; copy them back.)
                    let mut staging = [0u8; 0x400];
                    let n = core::cmp::min(block.size as usize, 0x400);
                    staging[..n].copy_from_slice(&buffer[offset..offset + n]);
                    if self.download_block(&staging, block.size)? == 0 {
                        // Block decrypted server-side into the RPC
                        // buffer's block field; copy back.
                        let p = unsafe {
                            core::ptr::addr_of!(RPC_BUF) as *const DownloadBlockParams
                        };
                        buffer[offset..offset + n]
                            .copy_from_slice(&unsafe { (*p).buffer }[..n]);
                    } else {
                        return Err(SifError(-1));
                    }
                }
                offset += block.size as usize;
            }
        }
        let mut kbit = [0u8; 16];
        if self.download_get_kbit(port, slot, &mut kbit)? != 0 {
            // Upstream treats nonzero as success here (they check
            // == 0 for failure in the C code paths below fixups);
            // keep their store flow only on their convention:
            // SecrDownloadGetKbit returns the IOP result, and
            // SecrDownloadFile bails when it returns 0.
            return Err(SifError(-1));
        }
        let mut kc = [0u8; 16];
        if self.download_get_kc(port, slot, &mut kc)? != 0 {
            return Err(SifError(-1));
        }
        store_kbit(buffer, &kbit);
        store_kc(buffer, &kc);
        if uses_icvps2(buffer) {
            let mut icvps2 = [0u8; 8];
            if self.download_get_icvps2(&mut icvps2)? != 0 {
                return Err(SifError(-1));
            }
            store_icvps2(buffer, &icvps2);
        }
        Ok(())
    }

    /// Full disk-boot decryption (`SecrDiskBootFile` port):
    /// decrypts header (into the bit table inside `buffer`) and
    /// flagged blocks in place; returns the payload offset
    /// (KELF header length) where the decrypted ELF starts.
    pub fn disk_boot_file(&mut self, buffer: &mut [u8]) -> Result<usize> {
        if buffer.len() < 0x400 {
            return Err(SifError(-1));
        }
        let table_off = bit_table_offset(buffer);
        let mut header_block = [0u8; 0x400];
        header_block.copy_from_slice(&buffer[..0x400]);
        let mut table = BitTable::default();
        if self.disk_boot_header(&mut header_block, &mut table, None)? == 0 {
            return Err(SifError(-1));
        }
        buffer[..0x400].copy_from_slice(&header_block);
        // Splice the bit table back into the buffer (upstream
        // points BitTableData into the buffer itself).
        let table_bytes = unsafe {
            core::slice::from_raw_parts(
                &table as *const BitTable as *const u8,
                core::mem::size_of::<BitTable>(),
            )
        };
        if table_off + table_bytes.len() <= buffer.len() {
            buffer[table_off..table_off + table_bytes.len()].copy_from_slice(table_bytes);
        }
        if table.header.block_count > 0 {
            let mut offset = table.header.headersize as usize;
            for i in 0..table.header.block_count as usize {
                let block = table.blocks[i];
                if block.flags & 3 != 0 {
                    let end = offset + block.size as usize;
                    if end > buffer.len() {
                        return Err(SifError(-1));
                    }
                    let mut dst = [0u8; 0x400];
                    let n = core::cmp::min(block.size as usize, 0x400);
                    let mut src = [0u8; 0x400];
                    src[..n].copy_from_slice(&buffer[offset..offset + n]);
                    if self.disk_boot_block(&src, &mut dst, block.size)? == 0 {
                        return Err(SifError(-1));
                    }
                    buffer[offset..offset + n].copy_from_slice(&dst[..n]);
                }
                offset += block.size as usize;
            }
        }
        Ok(header_length(buffer))
    }
}

fn kelf_header(buffer: &[u8]) -> KelfHeader {
    unsafe { core::ptr::read(buffer.as_ptr() as *const KelfHeader) }
}

fn header_length(buffer: &[u8]) -> usize {
    kelf_header(buffer).kelf_header_size as usize
}

fn payload_offset(buffer: &[u8]) -> usize {
    let header = kelf_header(buffer);
    let mut offset = 0x20usize;
    if header.bit_count > 0 {
        offset += header.bit_count as usize * core::mem::size_of::<BitBlockData>();
    }
    if header.flags & 1 != 0 {
        offset += buffer[offset] as usize + 1;
    }
    if header.flags & 0xF000 == 0 {
        offset += 8;
    }
    offset
}

fn bit_table_offset(buffer: &[u8]) -> usize {
    payload_offset(buffer) + 0x20
}

fn uses_icvps2(buffer: &[u8]) -> bool {
    (kelf_header(buffer).flags >> 1) & 1 != 0
}

fn store_kbit(buffer: &mut [u8], kbit: &[u8; 16]) {
    let off = payload_offset(buffer);
    if off + 16 <= buffer.len() {
        buffer[off..off + 16].copy_from_slice(kbit);
    }
}

fn store_kc(buffer: &mut [u8], kc: &[u8; 16]) {
    let off = payload_offset(buffer) + 0x10;
    if off + 16 <= buffer.len() {
        buffer[off..off + 16].copy_from_slice(kc);
    }
}

fn store_icvps2(buffer: &mut [u8], icvps2: &[u8; 8]) {
    let off = header_length(buffer).saturating_sub(8);
    if off + 8 <= buffer.len() {
        buffer[off..off + 8].copy_from_slice(icvps2);
    }
}
