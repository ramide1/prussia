//! Password routines (`password.c`): `apaPassCmp` and the
//! DES-ECB partition-ID encryption used for APA passwords.
//!
//! Transliterated phase-by-phase from the upstream C, including
//! its bit-extraction idiom: the `(shift << 26) >= 0` tests and
//! the shifts by `shift`/`-shift` rely on 32-bit shift-count
//! masking (only the low 5 bits count), which is how the
//! original MIPS code behaves. `wrapping_shl`/`wrapping_shr`
//! reproduce that masking explicitly instead of relying on UB.
//!
//! `apa_pass_cmp` follows the hdck/hdsk builds, which do not
//! define `APA_ENABLE_PASSWORDS`: it always returns 0, exactly
//! like the upstream `#else` branch. (The `apa` driver build
//! defines it and compares the full 8 bytes; our `prussia_iop_apa`
//! predates this crate and keeps its own behaviour.)

include!("password_tables.rs");

/// `APA_PASSMAX` (mirrored for the copy below).
const PASSMAX: usize = 8;

fn tab(t: &[u8], i: usize) -> u8 {
    // Raw access: bounds are loop-controlled; avoids panic machinery
    // in the relocatable IOP link.
    unsafe { *t.as_ptr().add(i) }
}

/// The upstream bit-extraction idiom (see the module docs).
/// Returns `(key1, key2)` masks tested against `(input_lo, input_hi)`.
#[inline(never)]
fn extract(bitmask_lo: u32, bitmask_hi: u32, shift: i32) -> (u32, u32) {
    if ((shift as u32).wrapping_shl(26) as i32) >= 0 {
        let key1 = if ((shift as u32).wrapping_shl(26) as i32) > 0 {
            bitmask_lo.wrapping_shr(shift as u32) | bitmask_hi.wrapping_shl((-shift) as u32)
        } else {
            bitmask_lo.wrapping_shr(shift as u32)
        };
        let key2 = bitmask_hi.wrapping_shr(shift as u32);
        (key1, key2)
    } else {
        (bitmask_hi.wrapping_shr(shift as u32), 0)
    }
}

#[inline(never)]
fn bitperm_shift(bitperm_lo: &mut u32, bitperm_hi: &mut u32) {
    *bitperm_lo = (*bitperm_lo >> 1) | (*bitperm_hi << 31);
    *bitperm_hi >>= 1;
}

/// `apaPassCmp` (no-passwords build: always passes, upstream semantics).
pub fn apa_pass_cmp(_pw1: *const u8, _pw2: *const u8) -> i32 {
    0
}

/// `apaEncryptPassword`: encrypts the partition id with the
/// password as key (DES-ECB as implemented upstream).
pub fn apa_encrypt_password(id: *const u8, password_out: *mut u8, password_in: *const u8) {
    let mut password = [0u8; PASSMAX];
    unsafe {
        core::ptr::copy_nonoverlapping(password_in, password.as_mut_ptr(), PASSMAX);
        let id_lo = core::ptr::read_unaligned(id as *const u32);
        let id_hi = core::ptr::read_unaligned(id.add(4) as *const u32);
        des_encrypt_password(id_lo, id_hi, password_out, password.as_ptr());
    }
}

#[derive(Clone, Copy)]
struct KeyPair {
    lo: u32,
    hi: u32,
}

/// Phase 2 rotation of one 28-bit half (hi is always zero in
/// practice; kept general like the C).
#[inline(never)]
fn rotate28(lo: u32, hi: u32, rotation: u8) -> (u32, u32) {
    const MASK_LO: u32 = 0x0fff_ffff;
    const MASK_HI: u32 = 0;
    if rotation != 1 {
        let key1 = ((hi << 6) | (lo >> 26)) & 3;
        let key4 = lo << 2;
        let key2 = (hi >> 26) & 0;
        let key3 = (hi << 2) | (lo >> 30);
        ((key1 | key4) & MASK_LO, (key2 | key3) & MASK_HI)
    } else {
        let key1 = ((hi << 5) | (lo >> 27)) & 1;
        let key4 = lo << 1;
        let key2 = (hi >> 27) & 0;
        let key3 = (hi << 1) | (lo >> 31);
        ((key1 | key4) & MASK_LO, (key2 | key3) & MASK_HI)
    }
}

/// `DESEncryptPassword` (static upstream): encrypts `(id_lo, id_hi)`
/// under the 64-bit key at `password`, writing 8 bytes to `password_out`.
fn des_encrypt_password(id_lo: u32, id_hi: u32, password_out: *mut u8, password: *const u8) {
    let password_lo = unsafe { core::ptr::read_unaligned(password as *const u32) };
    let password_hi = unsafe { core::ptr::read_unaligned(password.add(4) as *const u32) };

    // Phase 1: permute the key with PC1.
    let bitmask_lo: u32 = 0;
    let bitmask_hi: u32 = 0x8000_0000;
    let mut permuted_key_lo: u32 = 0;
    let mut permuted_key_hi: u32 = 0;
    let mut bitperm_lo: u32 = 0;
    let mut bitperm_hi: u32 = 0x8000_0000;
    for i in 0..56 {
        let shift = tab(&PC1, i) as i32 - 1;
        let (key1, key2) = extract(bitmask_lo, bitmask_hi, shift);
        if (password_lo & key1) | (password_hi & key2) != 0 {
            permuted_key_lo |= bitperm_lo;
            permuted_key_hi |= bitperm_hi;
        }
        bitperm_shift(&mut bitperm_lo, &mut bitperm_hi);
    }

    // Phase 2: key schedule (C/D halves).
    let mut pair_c = [KeyPair { lo: 0, hi: 0 }; 17];
    let mut pair_d = [KeyPair { lo: 0, hi: 0 }; 17];
    pair_c[0] = KeyPair { lo: permuted_key_hi >> 4, hi: 0 };
    pair_d[0] = KeyPair {
        lo: ((permuted_key_lo >> 8) | (permuted_key_hi << 24)) & 0x0fff_ffff,
        hi: 0,
    };
    for i in 0..16 {
        let rot = tab(&ROTATIONS, i);
        let c = rotate28(pair_c[i].lo, pair_c[i].hi, rot);
        pair_c[i + 1] = KeyPair { lo: c.0, hi: c.1 };
        let d = rotate28(pair_d[i].lo, pair_d[i].hi, rot);
        pair_d[i + 1] = KeyPair { lo: d.0, hi: d.1 };
    }

    // Phase 3: PC2 subkeys K1..K16.
    let mut pair_k = [KeyPair { lo: 0, hi: 0 }; 17];
    for idx in 1..17 {
        let input_lo = pair_d[idx].lo << 8;
        let input_hi = (pair_c[idx].lo << 4) | (pair_d[idx].hi << 8) | (pair_d[idx].lo >> 24);
        let mut kval_lo: u32 = 0;
        let mut kval_hi: u32 = 0;
        let mut bp_lo: u32 = 0;
        let mut bp_hi: u32 = 0x8000_0000;
        for i in 0..48 {
            let shift = tab(&PC2, i) as i32 - 1;
            let (key1, key2) = extract(bitmask_lo, bitmask_hi, shift);
            if (input_lo & key1) | (input_hi & key2) != 0 {
                kval_lo |= bp_lo;
                kval_hi |= bp_hi;
            }
            bitperm_shift(&mut bp_lo, &mut bp_hi);
        }
        pair_k[idx] = KeyPair { lo: kval_lo, hi: kval_hi };
    }

    // Phase 4: initial permutation of the id block.
    let mut permuted_input_lo: u32 = 0;
    let mut permuted_input_hi: u32 = 0;
    let mut bp_lo: u32 = 0;
    let mut bp_hi: u32 = 0x8000_0000;
    for i in 0..64 {
        let shift = tab(&IP, i) as i32 - 1;
        let (key1, key2) = extract(bitmask_lo, bitmask_hi, shift);
        if (id_lo & key1) | (id_hi & key2) != 0 {
            permuted_input_lo |= bp_lo;
            permuted_input_hi |= bp_hi;
        }
        bitperm_shift(&mut bp_lo, &mut bp_hi);
    }

    // Phase 5: 16 Feistel rounds (expansion, s-boxes, P).
    let mut pair_l = [KeyPair { lo: 0, hi: 0 }; 17];
    let mut pair_r = [KeyPair { lo: 0, hi: 0 }; 17];
    pair_l[0] = KeyPair { lo: 0, hi: permuted_input_hi };
    pair_r[0] = KeyPair { lo: 0, hi: permuted_input_lo };
    for j in 0..16usize {
        let k = j + 1;
        pair_l[k] = pair_r[j];
        let input_lo = pair_r[j].lo;
        let input_hi = pair_r[j].hi;

        // E(Rn) expansion.
        let mut eval_lo: u32 = 0;
        let mut eval_hi: u32 = 0;
        let mut bp_lo: u32 = 0;
        let mut bp_hi: u32 = 0x8000_0000;
        for i in 0..48 {
            let shift = tab(&EXPANSION, i) as i32 - 1;
            let (key1, key2) = extract(bitmask_lo, bitmask_hi, shift);
            if (input_lo & key1) | (input_hi & key2) != 0 {
                eval_lo |= bp_lo;
                eval_hi |= bp_hi;
            }
            bitperm_shift(&mut bp_lo, &mut bp_hi);
        }

        // Phase 6: XOR with K, shift to the s-box window.
        eval_lo = (eval_lo ^ pair_k[k].lo) >> 16;
        eval_hi ^= pair_k[k].hi;
        eval_lo |= eval_hi << 16;
        eval_hi >>= 16;

        let mut sval_lo: u32 = 0;
        let mut sval_hi: u32 = 0;
        let mut shift: i32 = 32;
        for i in 0..8usize {
            let idx = ((eval_lo & 0x20)
                | (((eval_lo & 0x3f) >> 1) & 0x0f)
                | (((eval_lo & 0x3f) << 4) & 0x10)) as usize;
            let s = unsafe { *SBOX.as_ptr().cast::<u8>().add((7 - i) * 64 + idx) } as u32;
            eval_lo = (eval_lo >> 6) | (eval_hi << 26);
            eval_hi >>= 6;
            let in_lo = s;
            let in_hi: u32 = 0;
            let (key3, key4) = if ((shift as u32).wrapping_shl(26) as i32) >= 0 {
                if ((shift as u32).wrapping_shl(26) as i32) > 0 {
                    (
                        in_hi.wrapping_shl(shift as u32) | in_lo.wrapping_shr((-shift) as u32),
                        in_lo.wrapping_shl(shift as u32),
                    )
                } else {
                    (
                        in_hi.wrapping_shl(shift as u32),
                        in_lo.wrapping_shl(shift as u32),
                    )
                }
            } else {
                (in_lo.wrapping_shl(shift as u32), 0)
            };
            sval_lo |= key4;
            sval_hi |= key3;
            shift += 4;
        }

        // Phase 7: P permutation.
        let mut pval_lo: u32 = 0;
        let mut pval_hi: u32 = 0;
        let mut bp_lo: u32 = 0;
        let mut bp_hi: u32 = 0x8000_0000;
        for i in 0..32 {
            let pshift = tab(&PERMUTATION, i) as i32 - 1;
            let (key1, key2) = extract(bitmask_lo, bitmask_hi, pshift);
            if (sval_lo & key1) | (sval_hi & key2) != 0 {
                pval_lo |= bp_lo;
                pval_hi |= bp_hi;
            }
            bitperm_shift(&mut bp_lo, &mut bp_hi);
        }

        pair_r[k] = KeyPair {
            lo: pair_l[j].lo ^ pval_lo,
            hi: pair_l[j].hi ^ pval_hi,
        };
    }

    // Phase 8: final permutation of the preoutput (R16 || L16).
    let input_lo = pair_r[16].lo | pair_l[16].hi;
    let input_hi = pair_r[16].hi;
    let mut output_lo: u32 = 0;
    let mut output_hi: u32 = 0;
    let mut bp_lo: u32 = 0;
    let mut bp_hi: u32 = 0x8000_0000;
    for i in 0..64 {
        let shift = tab(&FP, i) as i32 - 1;
        let (key1, key2) = extract(bitmask_lo, bitmask_hi, shift);
        if (input_lo & key1) | (input_hi & key2) != 0 {
            output_lo |= bp_lo;
            output_hi |= bp_hi;
        }
        bitperm_shift(&mut bp_lo, &mut bp_hi);
    }

    unsafe {
        core::ptr::write_unaligned(password_out as *mut u32, output_lo);
        core::ptr::write_unaligned(password_out.add(4) as *mut u32, output_hi);
    }
}
