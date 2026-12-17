//! VAB handling: `_SsVabOpenHeadWithMode` and the open-head frontends
//! (`vs_vh.c`, `vs_vh2.c`) and `SsVabTransBodyPartly` (`vs_vtbp.c`).

use prussia_iop_libspu2::consts::SPU_TRANSFER_BY_DMA;
use prussia_iop_libspu2::memory::SpuMalloc;
use prussia_iop_libspu2::misc::{_spu_getInTransfer, _spu_setInTransfer, SpuWritePartly};
use prussia_iop_libspu2::voice_set::{SpuSetTransferMode, SpuSetTransferStartAddr};

use crate::state::{st, VabAllocateCallback};
use crate::types::{ProgAtr, VabHdr, VagAtr};

/// `SsVabOpenHeadSticky` (`vs_vh.c`).
pub unsafe fn SsVabOpenHeadSticky(addr: *mut u8, vab_id: i16, sbaddr: u32) -> i16 {
    _SsVabOpenHeadWithMode(addr, vab_id as i32, VsGetAddr, sbaddr as i32)
}

/// `SsVabFakeHead` (`vs_vh.c`).
pub unsafe fn SsVabFakeHead(addr: *mut u8, vab_id: i16, sbaddr: u32) -> i16 {
    _SsVabOpenHeadWithMode(addr, vab_id as i32, VsGetAddr, sbaddr as i32)
}

/// `VsGetAddr` (`vs_vh.c`): fixed-address allocator.
extern "C" fn VsGetAddr(size_in_bytes: u32, mode: i32, vab_id: i16) -> i32 {
    let _ = size_in_bytes;
    let _ = vab_id;
    mode
}

/// `_SsVabOpenHeadWithMode` (`vs_vh.c`): parse a VAB header and
/// allocate its body.
pub unsafe fn _SsVabOpenHeadWithMode(
    addr: *mut u8,
    vab_id: i32,
    alloc_fn: VabAllocateCallback,
    mode: i32,
) -> i16 {
    let mut vab_id_tmp: i32 = 16;

    if _spu_getInTransfer() == 1 {
        return -1;
    }
    _spu_setInTransfer(1);
    if (vab_id as i16) < 16 {
        if vab_id as i16 == -1 {
            let mut v11 = 0;
            while v11 < 16 {
                if *st()._svm_vab_used.as_ptr().add(v11 as usize) == 0 {
                    *st()._svm_vab_used.as_mut_ptr().add(v11 as usize) = 1;
                    vab_id_tmp = v11;
                    st()._svm_vab_count += 1;
                    break;
                }
                v11 += 1;
            }
        } else {
            let idx = vab_id as i16 as u16 as usize;
            if *st()._svm_vab_used.as_ptr().add(idx) == 0 {
                *st()._svm_vab_used.as_mut_ptr().add(idx) = 1;
                vab_id_tmp = vab_id;
                st()._svm_vab_count += 1;
            }
        }
    }
    if vab_id_tmp >= 16 {
        _spu_setInTransfer(0);
        return -1;
    }
    st()._svm_vab_count += 1;
    let vab_hdr_ptr = addr as *mut VabHdr;
    *st()._svm_vab_vh.as_mut_ptr().add(vab_id_tmp as usize) = vab_hdr_ptr;
    let form_chk = *(addr as *const u32);
    st()._svm_vab_not_send_size = 0;
    let prog_atr_ptr = addr.add(32) as *mut ProgAtr;
    let mut maxPrograms: i16 = 64;
    let mut vag_lens = [0i32; 256];
    loop {
        if form_chk >> 8 != 0x564142 {
            break;
        }
        if (form_chk & 0xFF) as u8 == 112 {
            if *(addr as *const i32).add(1) >= 5 {
                maxPrograms = 128;
            }
        }
        st().kMaxPrograms = maxPrograms;
        if (maxPrograms as i32) < (*(addr as *const u16).add(9) as i32) {
            break;
        }
        *st()._svm_vab_pg.as_mut_ptr().add(vab_id_tmp as usize) = prog_atr_ptr;
        let vag_attr_ptr1 = prog_atr_ptr.add(maxPrograms as usize) as *mut VagAtr;
        let mut fake_prog_idx: u32 = 0;
        let mut v21 = 0;
        while v21 < maxPrograms as i32 {
            let v24 = prog_atr_ptr.add(v21 as usize);
            (*v24).m_fake_prog_idx = fake_prog_idx;
            if (*v24).tones != 0 {
                fake_prog_idx += 1;
            }
            v21 += 1;
        }
        let mut total_vags_size: i32 = 0;
        *st()._svm_vab_tn.as_mut_ptr().add(vab_id_tmp as usize) = vag_attr_ptr1;
        let mut vag_attr_ptr2 =
            vag_attr_ptr1.add(16 * (*vab_hdr_ptr).ps as usize) as *mut u8;
        let mut v27 = 0;
        while v27 < 256 {
            if (*vab_hdr_ptr).vs as i32 >= v27 {
                let v31 = *(vag_attr_ptr2 as *const u16) as i32;
                let mut v32 = 4i32.wrapping_mul(v31);
                if (*vab_hdr_ptr).ver >= 5 {
                    v32 = 8i32.wrapping_mul(v31);
                }
                vag_lens[v27 as usize] = v32;
                total_vags_size = total_vags_size.wrapping_add(vag_lens[v27 as usize]);
            }
            vag_attr_ptr2 = vag_attr_ptr2.add(2);
            v27 += 1;
        }
        let rounded_size: u32 = (total_vags_size as u32).wrapping_add(63) & !63;
        let spu_alloc_mem = alloc_fn(rounded_size, mode, vab_id_tmp as i16);
        if spu_alloc_mem == -1 {
            return -1;
        }
        *st().gVabOffet.as_mut_ptr().add(vab_id_tmp as usize) = (spu_alloc_mem > 0xFFFFF) as i16;
        if (spu_alloc_mem as u32).wrapping_add(rounded_size) > 0x1FAFF0 {
            break;
        }
        *st()._svm_vab_start.as_mut_ptr().add(vab_id_tmp as usize) = spu_alloc_mem;
        let mut total_vag_size_1: i32 = 0;
        let mut vag_idx: i32 = 0;
        while vag_idx <= (*vab_hdr_ptr).vs as i32 {
            total_vag_size_1 = total_vag_size_1.wrapping_add(vag_lens[vag_idx as usize]);
            let target = prog_atr_ptr.add((vag_idx / 2) as usize);
            if (vag_idx & 1) != 0 {
                (*target).m_vag_spu_addr_lo = (((spu_alloc_mem as u32)
                    .wrapping_add(total_vag_size_1 as u32))
                    >> 4) as u16;
            } else {
                (*target).m_vag_spu_addr_hi = (((spu_alloc_mem as u32)
                    .wrapping_add(total_vag_size_1 as u32))
                    >> 4) as u16;
            }
            vag_idx += 1;
        }
        *st()._svm_vab_total.as_mut_ptr().add(vab_id_tmp as usize) = total_vag_size_1;
        *st()._svm_vab_used.as_mut_ptr().add(vab_id_tmp as usize) = 2;
        return vab_id_tmp as i16;
    }
    *st()._svm_vab_used.as_mut_ptr().add(vab_id_tmp as usize) = 0;
    _spu_setInTransfer(0);
    st()._svm_vab_count -= 1;
    -1
}

/// `SsVabOpenHead` (`vs_vh2.c`).
pub unsafe fn SsVabOpenHead(addr: *mut u8, vab_id: i16) -> i16 {
    _SsVabOpenHeadWithMode(addr, vab_id as i32, VsGetAddrSpuMalloc, 0)
}

/// `VsGetAddrSpuMalloc` (`vs_vh2.c`).
extern "C" fn VsGetAddrSpuMalloc(size_in_bytes: u32, mode: i32, vab_id: i16) -> i32 {
    let _ = mode;
    let result = unsafe { SpuMalloc(size_in_bytes as i32) };
    if result == -1 {
        unsafe {
            *st()._svm_vab_used.as_mut_ptr().add(vab_id as u16 as usize) = 0;
            _spu_setInTransfer(0);
            st()._svm_vab_count -= 1;
        }
    }
    result
}

/// `SsVabTransBodyPartly` (`vs_vtbp.c`).
pub unsafe fn SsVabTransBodyPartly(addr: *mut u8, bufsize: u32, vab_id: i16) -> i16 {
    if vab_id as u16 >= 0x11 || *st()._svm_vab_used.as_ptr().add(vab_id as u16 as usize) != 2 {
        _spu_setInTransfer(0);
        return -1;
    }
    if st()._svm_vab_not_send_size == 0 {
        st().vabid_old_2 = vab_id;
        st()._svm_vab_not_send_size =
            *st()._svm_vab_total.as_ptr().add(vab_id as u16 as usize);
        SpuSetTransferMode(SPU_TRANSFER_BY_DMA as i32);
        if SpuSetTransferStartAddr(
            *st()._svm_vab_start.as_ptr().add(vab_id as u16 as usize) as u32,
        ) == 0
        {
            st()._svm_vab_not_send_size = 0;
            st().vabid_old_2 = -1;
            _spu_setInTransfer(0);
            return -1;
        }
    }
    let new_vabid = st().vabid_old_2;
    if st().vabid_old_2 != vab_id {
        _spu_setInTransfer(0);
        return -1;
    }
    let mut bufsize_tmp = bufsize;
    if (st()._svm_vab_not_send_size as u32) < bufsize {
        bufsize_tmp = st()._svm_vab_not_send_size as u32;
    }
    _spu_setInTransfer(1);
    SpuWritePartly(addr, bufsize_tmp);
    st()._svm_vab_not_send_size -= bufsize_tmp as i32;
    if st()._svm_vab_not_send_size != 0 {
        return -2;
    }
    st().vabid_old_2 = -1;
    st()._svm_vab_not_send_size = 0;
    *st()._svm_vab_used.as_mut_ptr().add(new_vabid as u16 as usize) = 1;
    new_vabid
}
