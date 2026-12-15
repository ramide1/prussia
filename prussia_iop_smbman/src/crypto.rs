//! DES (Eric Young SSLeay-style implementation, as in ps2sdk
//! `iop/network/smbman/src/des.c`), MD4 (RFC 1320, as in `md4.c`)
//! and the LM/NTLM password helpers from `auth.c`.
//!
//! The DES SP/SK tables in `des_tables.rs` were generated
//! mechanically from the C source arrays (same values, same order).

mod des_tables;

use des_tables::{DES_SKB, DES_SPTRANS};

fn c2l(bytes: *const u8, pos: &mut usize) -> u32 {
    unsafe {
        let v = *bytes.add(*pos) as u32
            | ((*bytes.add(*pos + 1) as u32) << 8)
            | ((*bytes.add(*pos + 2) as u32) << 16)
            | ((*bytes.add(*pos + 3) as u32) << 24);
        *pos += 4;
        v
    }
}

fn l2c(v: u32, out: *mut u8, pos: usize) {
    unsafe {
        *out.add(pos) = (v & 0xff) as u8;
        *out.add(pos + 1) = ((v >> 8) & 0xff) as u8;
        *out.add(pos + 2) = ((v >> 16) & 0xff) as u8;
        *out.add(pos + 3) = ((v >> 24) & 0xff) as u8;
    }
}

/// `PERM_OP(a, b, t, n, m)`.
fn perm_op(a: &mut u32, b: &mut u32, n: u32, m: u32) {
    let t = (((*a >> n) ^ *b) & m);
    *b ^= t;
    *a ^= t << n;
}

/// `HPERM_OP(a, t, n, m)` (only used with n = -2 here).
fn hperm_op_m2(a: &mut u32, m: u32) {
    // (16 - (-2)) = 18
    let t = (((*a << 18) ^ *a) & m);
    *a ^= t ^ (t >> 18);
}

fn key7_to_key8(key7: *const u8, key8: &mut [u8; 8]) {
    let k = |i: usize| unsafe { *key7.add(i) } as u32;
    key8[0] = ((k(0) >> 1) & 0xff) as u8;
    key8[1] = ((((k(0) & 0x01) << 6) | (((k(1) & 0xff) >> 2) & 0xff)) & 0xff) as u8;
    key8[2] = ((((k(1) & 0x03) << 5) | (((k(2) & 0xff) >> 3) & 0xff)) & 0xff) as u8;
    key8[3] = ((((k(2) & 0x07) << 4) | (((k(3) & 0xff) >> 4) & 0xff)) & 0xff) as u8;
    key8[4] = ((((k(3) & 0x0f) << 3) | (((k(4) & 0xff) >> 5) & 0xff)) & 0xff) as u8;
    key8[5] = ((((k(4) & 0x1f) << 2) | (((k(5) & 0xff) >> 6) & 0xff)) & 0xff) as u8;
    key8[6] = ((((k(5) & 0x3f) << 1) | (((k(6) & 0xff) >> 7) & 0xff)) & 0xff) as u8;
    key8[7] = (k(6) & 0x7f) as u8;
    for i in 0..8 {
        key8[i] <<= 1;
    }
}

fn des_createkeys(key: *const u8) -> [u32; 32] {
    let mut k8 = [0u8; 8];
    key7_to_key8(key, &mut k8);
    let mut pos = 0usize;
    let mut c = c2l(k8.as_ptr(), &mut pos);
    let mut d = c2l(k8.as_ptr(), &mut pos);
    perm_op(&mut d, &mut c, 4, 0x0f0f_0f0f);
    hperm_op_m2(&mut c, 0xcccc_0000);
    hperm_op_m2(&mut d, 0xcccc_0000);
    perm_op(&mut d, &mut c, 1, 0x5555_5555);
    perm_op(&mut c, &mut d, 8, 0x00ff_00ff);
    perm_op(&mut d, &mut c, 1, 0x5555_5555);
    d = ((d & 0x0000_00ff) << 16) | (d & 0x0000_ff00) | ((d & 0x00ff_0000) >> 16) | ((c & 0xf000_0000) >> 4);
    c &= 0x0fff_ffff;
    const SHIFTS: [u32; 16] = [0, 0, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 0];
    let mut keys = [0u32; 32];
    let mut ki = 0usize;
    for i in 0..16 {
        if SHIFTS[i] != 0 {
            c = (c >> 2) | (c << 26);
            d = (d >> 2) | (d << 26);
        } else {
            c = (c >> 1) | (c << 27);
            d = (d >> 1) | (d << 27);
        }
        c &= 0x0fff_ffff;
        d &= 0x0fff_ffff;
        let s = DES_SKB[0][(c & 0x3f) as usize]
            | DES_SKB[1][(((c >> 6) & 0x03) | ((c >> 7) & 0x3c)) as usize]
            | DES_SKB[2][(((c >> 13) & 0x0f) | ((c >> 14) & 0x30)) as usize]
            | DES_SKB[3][(((c >> 20) & 0x01) | ((c >> 21) & 0x06) | ((c >> 22) & 0x38)) as usize];
        let t = DES_SKB[4][(d & 0x3f) as usize]
            | DES_SKB[5][(((d >> 7) & 0x03) | ((d >> 8) & 0x3c)) as usize]
            | DES_SKB[6][((d >> 15) & 0x3f) as usize]
            | DES_SKB[7][(((d >> 21) & 0x0f) | ((d >> 22) & 0x30)) as usize];
        keys[ki] = ((t << 16) | (s & 0x0000_ffff)) & 0xffff_ffff;
        ki += 1;
        let s2 = (s >> 16) | (t & 0xffff_0000);
        keys[ki] = (s2 << 4) | (s2 >> 28);
        ki += 1;
    }
    keys
}

fn d_encrypt(l: &mut u32, r: u32, s: &[u32; 32], idx: usize) {
    let u = r ^ s[idx];
    let mut t = r ^ s[idx + 1];
    t = (t >> 4).wrapping_add(t << 28);
    *l ^= DES_SPTRANS[1][(t & 0x3f) as usize]
        | DES_SPTRANS[3][((t >> 8) & 0x3f) as usize]
        | DES_SPTRANS[5][((t >> 16) & 0x3f) as usize]
        | DES_SPTRANS[7][((t >> 24) & 0x3f) as usize]
        | DES_SPTRANS[0][(u & 0x3f) as usize]
        | DES_SPTRANS[2][((u >> 8) & 0x3f) as usize]
        | DES_SPTRANS[4][((u >> 16) & 0x3f) as usize]
        | DES_SPTRANS[6][((u >> 24) & 0x3f) as usize];
}

/// Single-block DES encryption (`DES` in des.c; encryption only —
/// LM/NTLM responses never decrypt).
pub fn des_encrypt(key7: *const u8, message: *const u8, cipher: *mut u8) {
    let keys = des_createkeys(key7);
    let mut pos = 0usize;
    let mut l = c2l(message, &mut pos);
    let mut r = c2l(message, &mut pos);
    perm_op(&mut r, &mut l, 4, 0x0f0f_0f0f);
    perm_op(&mut l, &mut r, 16, 0x0000_ffff);
    perm_op(&mut r, &mut l, 2, 0x3333_3333);
    perm_op(&mut l, &mut r, 8, 0x00ff_00ff);
    perm_op(&mut r, &mut l, 1, 0x5555_5555);
    let t = (r << 1) | (r >> 31);
    r = (l << 1) | (l >> 31);
    l = t;
    let mut i = 0usize;
    while i < 32 {
        d_encrypt(&mut l, r, &keys, i);
        d_encrypt(&mut r, l, &keys, i + 2);
        i += 4;
    }
    l = (l >> 1) | (l << 31);
    r = (r >> 1) | (r << 31);
    perm_op(&mut r, &mut l, 1, 0x5555_5555);
    perm_op(&mut l, &mut r, 8, 0x00ff_00ff);
    perm_op(&mut r, &mut l, 2, 0x3333_3333);
    perm_op(&mut l, &mut r, 16, 0x0000_ffff);
    perm_op(&mut r, &mut l, 4, 0x0f0f_0f0f);
    l2c(l, cipher, 0);
    l2c(r, cipher, 4);
}

// ---------------------------------------------------------------------
// MD4 (RFC 1320), transcribed from md4.c.

fn md4_ff(a: u32, b: u32, c: u32, d: u32, x: u32, s: u32) -> u32 {
    let t = a.wrapping_add((b & c) | (!b & d)).wrapping_add(x);
    t.rotate_left(s)
}

fn md4_gg(a: u32, b: u32, c: u32, d: u32, x: u32, s: u32) -> u32 {
    let t = a
        .wrapping_add((b & c) | (b & d) | (c & d))
        .wrapping_add(x)
        .wrapping_add(0x5a82_7999);
    t.rotate_left(s)
}

fn md4_hh(a: u32, b: u32, c: u32, d: u32, x: u32, s: u32) -> u32 {
    let t = a
        .wrapping_add(b ^ c ^ d)
        .wrapping_add(x)
        .wrapping_add(0x6ed9_eba1);
    t.rotate_left(s)
}

fn md4_transform(ctx: &mut [u32; 4], block: *const u8) {
    let mut x = [0u32; 16];
    for i in 0..16 {
        let o = i * 4;
        unsafe {
            x[i] = ((*block.add(o + 3)) as u32) << 24
                | ((*block.add(o + 2)) as u32) << 16
                | ((*block.add(o + 1)) as u32) << 8
                | (*block.add(o)) as u32;
        }
    }
    let (mut a, mut b, mut c, mut d) = (ctx[0], ctx[1], ctx[2], ctx[3]);
    a = md4_ff(a, b, c, d, x[0], 3);
    d = md4_ff(d, a, b, c, x[1], 7);
    c = md4_ff(c, d, a, b, x[2], 11);
    b = md4_ff(b, c, d, a, x[3], 19);
    a = md4_ff(a, b, c, d, x[4], 3);
    d = md4_ff(d, a, b, c, x[5], 7);
    c = md4_ff(c, d, a, b, x[6], 11);
    b = md4_ff(b, c, d, a, x[7], 19);
    a = md4_ff(a, b, c, d, x[8], 3);
    d = md4_ff(d, a, b, c, x[9], 7);
    c = md4_ff(c, d, a, b, x[10], 11);
    b = md4_ff(b, c, d, a, x[11], 19);
    a = md4_ff(a, b, c, d, x[12], 3);
    d = md4_ff(d, a, b, c, x[13], 7);
    c = md4_ff(c, d, a, b, x[14], 11);
    b = md4_ff(b, c, d, a, x[15], 19);
    a = md4_gg(a, b, c, d, x[0], 3);
    d = md4_gg(d, a, b, c, x[4], 5);
    c = md4_gg(c, d, a, b, x[8], 9);
    b = md4_gg(b, c, d, a, x[12], 13);
    a = md4_gg(a, b, c, d, x[1], 3);
    d = md4_gg(d, a, b, c, x[5], 5);
    c = md4_gg(c, d, a, b, x[9], 9);
    b = md4_gg(b, c, d, a, x[13], 13);
    a = md4_gg(a, b, c, d, x[2], 3);
    d = md4_gg(d, a, b, c, x[6], 5);
    c = md4_gg(c, d, a, b, x[10], 9);
    b = md4_gg(b, c, d, a, x[14], 13);
    a = md4_gg(a, b, c, d, x[3], 3);
    d = md4_gg(d, a, b, c, x[7], 5);
    c = md4_gg(c, d, a, b, x[11], 9);
    b = md4_gg(b, c, d, a, x[15], 13);
    a = md4_hh(a, b, c, d, x[0], 3);
    d = md4_hh(d, a, b, c, x[8], 9);
    c = md4_hh(c, d, a, b, x[4], 11);
    b = md4_hh(b, c, d, a, x[12], 15);
    a = md4_hh(a, b, c, d, x[2], 3);
    d = md4_hh(d, a, b, c, x[10], 9);
    c = md4_hh(c, d, a, b, x[6], 11);
    b = md4_hh(b, c, d, a, x[14], 15);
    a = md4_hh(a, b, c, d, x[1], 3);
    d = md4_hh(d, a, b, c, x[9], 9);
    c = md4_hh(c, d, a, b, x[5], 11);
    b = md4_hh(b, c, d, a, x[13], 15);
    a = md4_hh(a, b, c, d, x[3], 3);
    d = md4_hh(d, a, b, c, x[7], 11);
    c = md4_hh(c, d, a, b, x[11], 11);
    b = md4_hh(b, c, d, a, x[15], 15);
    ctx[0] = ctx[0].wrapping_add(a);
    ctx[1] = ctx[1].wrapping_add(b);
    ctx[2] = ctx[2].wrapping_add(c);
    ctx[3] = ctx[3].wrapping_add(d);
}

/// MD4 digest of `message[..len]` into `cipher[..16]` (md4.c).
pub fn md4(message: *const u8, len: usize, cipher: *mut u8) {
    let mut ctx: [u32; 4] = [0x6745_2301, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476];
    let bitlen = (len as u32) * 8;
    let mut off = 0usize;
    let mut remaining = len;
    while remaining > 64 {
        md4_transform(&mut ctx, unsafe { message.add(off) });
        off += 64;
        remaining -= 64;
    }
    let mut buf = [0u8; 128];
    unsafe {
        core::ptr::copy_nonoverlapping(message.add(off), buf.as_mut_ptr(), remaining);
    }
    buf[remaining] = 0x80;
    if remaining < 56 {
        buf[56..60].copy_from_slice(&bitlen.to_le_bytes());
        md4_transform(&mut ctx, buf.as_ptr());
    } else {
        buf[120..124].copy_from_slice(&bitlen.to_le_bytes());
        md4_transform(&mut ctx, buf.as_ptr());
        md4_transform(&mut ctx, unsafe { buf.as_ptr().add(64) });
    }
    for i in 0..4 {
        let b = ctx[i].to_le_bytes();
        unsafe {
            *cipher.add(i * 4) = b[0];
            *cipher.add(i * 4 + 1) = b[1];
            *cipher.add(i * 4 + 2) = b[2];
            *cipher.add(i * 4 + 3) = b[3];
        }
    }
}

// ---------------------------------------------------------------------
// auth.c: LM/NTLM password hashes and LM challenge response.

fn cstrlen(p: *const u8, max: usize) -> usize {
    let mut n = 0;
    while n < max && unsafe { *p.add(n) } != 0 {
        n += 1;
    }
    n
}

/// `LM_Password_Hash` from auth.c (password is a C string).
pub fn lm_password_hash(password: *const u8, cipher: *mut u8) {
    let mut tmp = [0u8; 14];
    let n = cstrlen(password, 14);
    for i in 0..n {
        tmp[i] = unsafe { *password.add(i) };
    }
    for b in tmp.iter_mut() {
        *b = b.to_ascii_uppercase();
    }
    let magic: [u8; 8] = *b"KGS!@#$%";
    des_encrypt(tmp.as_ptr(), magic.as_ptr(), cipher);
    des_encrypt(unsafe { tmp.as_ptr().add(7) }, magic.as_ptr(), unsafe { cipher.add(8) });
}

/// `NTLM_Password_Hash` from auth.c (password is a C string).
pub fn ntlm_password_hash(password: *const u8, cipher: *mut u8) {
    // Upstream uses a 512-byte static scratch, same bound here.
    let mut buf = [0u8; 512];
    let n = cstrlen(password, 256);
    for i in 0..n {
        buf[i * 2] = unsafe { *password.add(i) };
    }
    md4(buf.as_ptr(), n * 2, cipher);
}

/// `LM_Response` from auth.c (also used for NTLM hashes upstream).
pub fn lm_response(hash16: *const u8, chal: *const u8, cipher: *mut u8) {
    let mut p21 = [0u8; 21];
    unsafe { core::ptr::copy_nonoverlapping(hash16, p21.as_mut_ptr(), 16) };
    for i in 0..3 {
        des_encrypt(
            unsafe { p21.as_ptr().add(i * 7) },
            chal,
            unsafe { cipher.add(i * 8) },
        );
    }
}
