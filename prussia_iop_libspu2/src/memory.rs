//! SPU memory allocation (`s_m*.c`): the block-list allocator used for
//! sound data in SPU RAM.

use prussia_iop_kernel::imports::Kprintf;

use crate::state::{st, Libspu2Malloc};

/// `SpuInitMalloc` (`s_m_init.c`).
pub unsafe fn SpuInitMalloc(num: i32, top: *mut u8) -> i32 {
    if num <= 0 {
        return 0;
    }
    let top_tmp = top as *mut Libspu2Malloc;

    st()._spu_memList = top_tmp;
    st()._spu_AllocLastNum = 0;
    (*top_tmp).addr_area = 0x40005010;
    st()._spu_AllocBlockNum = num;
    (*top_tmp).size_area = 0x1FAFF0;
    num
}

/// `_spu_gcSPU` (`s_m_int.c`): compact and merge the allocation list.
pub unsafe fn _spu_gcSPU() {
    let mut counter_1 = 0;
    while counter_1 <= st()._spu_AllocLastNum {
        loop {
            let list = st()._spu_memList;
            if ((*list.add(counter_1 as usize)).addr_area & 0x80000000) == 0 {
                break;
            }
            let mut list_idx = counter_1 + 1;
            while (*list.add(list_idx as usize)).addr_area == 0x2fffffff {
                list_idx += 1;
            }
            let p_cur_block_2 = list.add(list_idx as usize);
            let cur = list.add(counter_1 as usize);
            if ((*p_cur_block_2).addr_area & 0x80000000) != 0
                && ((*p_cur_block_2).addr_area & 0xFFFFFFF)
                    == ((*cur).addr_area & 0xFFFFFFF) + (*cur).size_area
            {
                (*p_cur_block_2).addr_area = 0x2fffffff;
                (*cur).size_area += (*p_cur_block_2).size_area;
                continue;
            }
            break;
        }
        counter_1 += 1;
    }
    if st()._spu_AllocLastNum >= 0 {
        let list = st()._spu_memList;
        if (*list).size_area == 0 {
            (*list).addr_area = 0x2fffffff;
        }
    }
    let mut counter_3 = 0;
    while counter_3 <= st()._spu_AllocLastNum {
        let list = st()._spu_memList;
        if ((*list.add(counter_3 as usize)).addr_area & 0x40000000) != 0 {
            break;
        }
        let mut counter_next = counter_3 + 1;
        while st()._spu_AllocLastNum >= counter_next {
            let list = st()._spu_memList;
            let p_next_block = list.add(counter_next as usize);
            if ((*p_next_block).addr_area & 0x40000000) != 0 {
                break;
            }
            let addr_area = (*list.add(counter_3 as usize)).addr_area;
            if ((*p_next_block).addr_area & 0xFFFFFFF)
                < ((*list.add(counter_3 as usize)).addr_area & 0xFFFFFFF)
            {
                (*list.add(counter_3 as usize)).addr_area = (*p_next_block).addr_area;
                let size_area_1 = (*list.add(counter_3 as usize)).size_area;
                (*list.add(counter_3 as usize)).size_area = (*p_next_block).size_area;
                (*p_next_block).addr_area = addr_area;
                (*p_next_block).size_area = size_area_1;
            }
            counter_next += 1;
        }
        counter_3 += 1;
    }
    let mut idx = 0;
    while idx <= st()._spu_AllocLastNum {
        let list = st()._spu_memList;
        if ((*list.add(idx as usize)).addr_area & 0x40000000) != 0 {
            break;
        }
        if (*list.add(idx as usize)).addr_area == 0x2fffffff {
            let p_cur_block_3 = list.add(st()._spu_AllocLastNum as usize);
            (*list.add(idx as usize)).addr_area = (*p_cur_block_3).addr_area;
            let size_area_2 = (*p_cur_block_3).size_area;
            st()._spu_AllocLastNum = idx;
            (*list.add(idx as usize)).size_area = size_area_2;
            break;
        }
        idx += 1;
    }
    let mut alloc_last_num_1 = st()._spu_AllocLastNum - 1;
    while alloc_last_num_1 >= 0 {
        let list = st()._spu_memList;
        let p_prev_block = list.add(alloc_last_num_1 as usize);
        if ((*p_prev_block).addr_area & 0x80000000) == 0 {
            break;
        }
        let alloc_last_num_2 = st()._spu_AllocLastNum;
        (*p_prev_block).addr_area = ((*p_prev_block).addr_area & 0xFFFFFFF) | 0x40000000;
        let size_area_3 = (*p_prev_block).size_area;
        st()._spu_AllocLastNum = alloc_last_num_1;
        (*p_prev_block).size_area = size_area_3 + (*list.add(alloc_last_num_2 as usize)).size_area;
        alloc_last_num_1 -= 1;
    }
}

/// `SpuMalloc` (`s_m_m.c`): allocate `size` bytes of SPU RAM, returning
/// the address or -1.
pub unsafe fn SpuMalloc(size: i32) -> i32 {
    let mut found_block_idx: i32 = -1;

    let rev_size_zero: u32 = if st()._spu_rev_reserve_wa != 0 {
        0x200000u32.wrapping_sub(st()._spu_rev_offsetaddr)
    } else {
        0
    };
    let size_adjusted: u32 = (size >> 1).wrapping_mul(2) as u32;
    if ((*(st()._spu_memList)).addr_area & 0x40000000) != 0 {
        found_block_idx = 0;
    } else {
        _spu_gcSPU();
        let mut cur_idx = 0;
        while cur_idx < st()._spu_AllocBlockNum {
            let list = st()._spu_memList;
            let b = &*list.add(cur_idx as usize);
            let cond = (b.addr_area & 0x40000000) == 0
                && ((b.addr_area & 0x80000000) == 0 || b.size_area < size_adjusted);
            if !cond {
                found_block_idx = cur_idx;
                break;
            }
            cur_idx += 1;
        }
    }
    let p_allocated = found_block_idx;
    if found_block_idx == -1 {
        return -1;
    }
    let list = st()._spu_memList;
    let p_cur_block = list.add(p_allocated as usize);
    let addr_area = (*p_cur_block).addr_area;
    if (addr_area & 0x40000000) != 0 {
        if found_block_idx >= st()._spu_AllocBlockNum {
            return -1;
        }
        if (*p_cur_block).size_area.wrapping_sub(rev_size_zero) < size_adjusted {
            return -1;
        }
        let p_last_block_1 = list.add((found_block_idx + 1) as usize);
        (*p_last_block_1).addr_area = ((addr_area & 0xFFFFFFF) + size_adjusted) | 0x40000000;
        (*p_last_block_1).size_area = (*p_cur_block).size_area - size_adjusted;
        let addr_area_1 = (*p_cur_block).addr_area;
        st()._spu_AllocLastNum = found_block_idx + 1;
        (*p_cur_block).size_area = size_adjusted;
        (*p_cur_block).addr_area = addr_area_1 & 0xFFFFFFF;
        _spu_gcSPU();
        return (*st()._spu_memList.add(p_allocated as usize)).addr_area as i32;
    }
    let size_area = (*p_cur_block).size_area;
    if size_adjusted < size_area {
        let p_alloc_last_addr = addr_area + size_adjusted;
        if st()._spu_AllocLastNum < st()._spu_AllocBlockNum {
            let p_last_block_2 = list.add(st()._spu_AllocLastNum as usize);
            let addr_area_2 = (*p_last_block_2).addr_area;
            let size_area_1 = (*p_last_block_2).size_area;
            (*p_last_block_2).addr_area = p_alloc_last_addr | 0x80000000;
            (*p_last_block_2).size_area = size_area - size_adjusted;
            st()._spu_AllocLastNum += 1;
            (*p_last_block_2.add(1)).addr_area = addr_area_2;
            (*p_last_block_2.add(1)).size_area = size_area_1;
        }
    }
    let p_last_block_3 = list.add(found_block_idx as usize);
    (*p_last_block_3).size_area = size_adjusted;
    (*p_last_block_3).addr_area &= 0xFFFFFFF;
    _spu_gcSPU();
    (*st()._spu_memList.add(found_block_idx as usize)).addr_area as i32
}

/// `getNeedBlock` (`s_m_wsa.c`).
unsafe fn getNeedBlock(unk_a1: i32, unk_a2: i32, addr_area: i32, unk_a4: i32) -> i32 {
    if (addr_area & 0xFFFFFFF) >= unk_a1 {
        if unk_a2 != unk_a4 {
            return 1;
        }
        return ((addr_area & 0x40000000) != 0) as i32;
    } else if unk_a2 == unk_a4 {
        if (addr_area & 0x40000000) != 0 {
            return 2;
        }
        return 1;
    }
    2
}

/// `SpuMallocWithStartAddr` (`s_m_wsa.c`): allocate at a fixed address.
pub unsafe fn SpuMallocWithStartAddr(addr: u32, size: i32) -> i32 {
    let mut size_area: u32 = 0;
    let mut NeedBlock: i32 = 0;

    let v7: u32 = if st()._spu_rev_reserve_wa != 0 {
        0x200000u32.wrapping_sub(st()._spu_rev_offsetaddr)
    } else {
        0
    };
    let v8: i32 = 2 * ((addr as i32) >> 1);
    let v9: i32 = 2 * (size >> 1);
    if v8 < 0x5010 || (0x200000u32.wrapping_sub(v7) as i32) < v8 + v9 {
        return -1;
    }
    _spu_gcSPU();
    let mut v11: i32 = st()._spu_AllocBlockNum;
    let mut v12: i32 = -1;
    let mut v13 = 0;
    while v13 < st()._spu_AllocBlockNum {
        let list = st()._spu_memList;
        if ((*list.add(v13 as usize)).addr_area & 0x40000000) != 0 {
            v11 = v13;
            break;
        }
        v13 += 1;
    }
    let v29 = st()._spu_AllocBlockNum - v11;
    let mut v2: i32 = 0;
    let mut v15 = 0;
    while v15 < st()._spu_AllocBlockNum {
        let list = st()._spu_memList;
        let v17 = &*list.add(v15 as usize);
        size_area = (*v17).size_area;
        let addr_area = (*v17).addr_area;
        v2 = (addr_area & 0xFFFFFFF) as i32;
        let mut v19 = size_area;
        if v2 < v8 {
            v19 = size_area.wrapping_sub((v8 - v2) as u32);
        }
        if v19 >= v9 as u32 {
            if (addr_area & 0xF0000000) != 0 {
                NeedBlock = getNeedBlock(v8, v9, addr_area as i32, v19 as i32);
                if v29 >= NeedBlock {
                    v12 = v15;
                    break;
                }
            }
        }
        v15 += 1;
    }
    let _ = v2;
    if v12 < 0 {
        return -1;
    }
    let v20: i32;
    if NeedBlock != 0 {
        let mut v21 = v11;
        while v21 > v12 {
            let list = st()._spu_memList;
            let v25 = list.add(v11 as usize);
            if st()._spu_AllocBlockNum >= v21 + NeedBlock {
                let v26 = list.add((v21 + NeedBlock) as usize);
                (*v26).addr_area = (*v25).addr_area;
                (*v26).size_area = (*v25).size_area;
            }
            v21 -= 1;
        }
        let list = st()._spu_memList;
        let v2 = ((*list.add(v12 as usize)).addr_area & 0xFFFFFFF) as i32;
        if v2 >= v8 {
            v20 = v2;
            let v28 = list.add(v12 as usize);
            (*v28.add(1)).addr_area = (v2 as u32 + v9 as u32) | (addr_area_hi(v12));
            (*v28).addr_area = v2 as u32;
            (*v28).size_area = v9 as u32;
            (*v28.add(1)).size_area = size_area.wrapping_sub(v9 as u32);
        } else {
            let v27 = list.add(v12 as usize);
            (*v27).addr_area = (v2 as u32) | 0x80000000;
            (*v27).size_area = (v8 - v2) as u32;
            (*v27.add(1)).addr_area = v8 as u32;
            (*v27.add(1)).size_area = v9 as u32;
            if NeedBlock == 2 {
                (*v27.add(2)).addr_area = ((v8 + v9) as u32) | (addr_area_hi(v12));
                (*v27.add(2)).size_area =
                    size_area.wrapping_sub((v8 - v2) as u32).wrapping_sub(v9 as u32);
            }
            return v8;
        }
    } else {
        let v22 = st()._spu_memList.add(v12 as usize);
        v20 = ((*v22).addr_area & 0xFFFFFFF) as i32;
        (*v22).addr_area = v20 as u32;
    }
    v20
}

/// The `v5` high nibble saved for the block at `idx` (upstream keeps it
/// in a local from the search loop).
unsafe fn addr_area_hi(idx: i32) -> u32 {
    let list = st()._spu_memList;

    (*list.add(idx as usize)).addr_area & 0xF0000000
}

/// `SpuFree` (`s_m_f.c`).
pub unsafe fn SpuFree(addr: u32) {
    let mut block_counter = 0;
    while block_counter < st()._spu_AllocBlockNum {
        let list = st()._spu_memList;
        let b = list.add(block_counter as usize);
        if ((*b).addr_area & 0x40000000) != 0 {
            break;
        }
        if (*b).addr_area == addr {
            (*b).addr_area = addr | 0x80000000;
            break;
        }
        block_counter += 1;
    }
    _spu_gcSPU();
}

/// `_SpuIsInAllocateArea` (`s_m_util.c`).
pub unsafe fn _SpuIsInAllocateArea(addr: u32) -> i32 {
    if st()._spu_memList.is_null() {
        return 0;
    }
    let mut p_a = st()._spu_memList;
    loop {
        if ((*p_a).addr_area & 0x80000000) != 0 {
            p_a = p_a.add(1);
            continue;
        }
        let ptr = (*p_a).addr_area & 0xFFFFFFF;
        if ((*p_a).addr_area & 0x40000000) != 0 {
            break;
        }
        if ptr >= addr || addr < ptr + (*p_a).size_area {
            return 1;
        }
        p_a = p_a.add(1);
    }
    0
}

/// `_SpuIsInAllocateArea_` (`s_m_util.c`).
pub unsafe fn _SpuIsInAllocateArea_(addr: u32) -> i32 {
    _SpuIsInAllocateArea(addr)
}

/// `_spu_print` (`s_m_x.c`): dump the allocation list.
pub unsafe fn _spu_print() {
    let mut v0 = 0;
    while v0 <= st()._spu_AllocBlockNum {
        let list = st()._spu_memList;
        let b = &*list.add(v0 as usize);
        let _ = Kprintf(
            b"[%d] %08lx / %08lx (%08ld)\n\0".as_ptr(),
            v0,
            b.addr_area,
            b.size_area,
            b.size_area,
        );
        if (b.addr_area & 0x40000000) != 0 {
            break;
        }
        v0 += 1;
    }
}
