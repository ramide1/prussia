//! SJIS <-> ASCII conversion (`ee/libcglue/src/sjis.c`,
//! transliteration, AFL 2.0): `strcpy_sjis` / `strcpy_ascii`
//! with the upstream special-character map. `strcpy_ascii`
//! measures the source with `strlen(...)/2` (byte length over
//! 2), exactly as upstream — a SJIS code containing a zero low
//! byte would truncate the conversion, preserved verbatim.

/// (sjis, ascii) special map from `sjis.c` (raw bytes verified;
/// 0x5B81->0xB0 and 0x4581->0xA5 are the halfwidth kana yen/
/// overline bytes, not replacement characters).
const SJIS_CONVERSION: [(u16, u8); 32] = [
    (0x4081, b' '),
    (0x6d81, b'['),
    (0x6e81, b']'),
    (0x7c81, b'-'),
    (0x5b81, 0xb0),
    (0x4581, 0xa5),
    (0x4481, b'.'),
    (0x7b81, b'+'),
    (0x9681, b'*'),
    (0x5e81, b'/'),
    (0x4981, b'!'),
    (0x6881, b'"'),
    (0x9481, b'#'),
    (0x9081, b'$'),
    (0x9381, b'%'),
    (0x9581, b'&'),
    (0x6681, b'\''),
    (0x6981, b'('),
    (0x6a81, b')'),
    (0x8181, b'='),
    (0x6281, b'|'),
    (0x8f81, b'\\'),
    (0x4881, b'?'),
    (0x5181, b'_'),
    (0x6f81, b'{'),
    (0x7081, b'}'),
    (0x9781, b'@'),
    (0x4781, b';'),
    (0x4681, b':'),
    (0x8381, b'<'),
    (0x8481, b'>'),
    (0x4d81, b'`'),
];

fn is_special_sjis(sjis: u16) -> u8 {
    for &(s, a) in SJIS_CONVERSION.iter() {
        if s == sjis {
            return a;
        }
    }
    0
}

fn is_special_ascii(ascii: u8) -> u16 {
    for &(s, a) in SJIS_CONVERSION.iter() {
        if a == ascii {
            return s;
        }
    }
    0
}

/// `strcpy_ascii(ascii_buff, sjis_buff)`: convert a SJIS
/// (u16-per-char) string to ASCII bytes, NUL-terminated;
/// returns the character count (upstream `strlen(src)/2`).
///
/// # Safety
/// Both pointers must reference valid NUL-terminated strings
/// with room for the converted output in `ascii_buff`.
#[no_mangle]
pub unsafe extern "C" fn strcpy_ascii(ascii_buff: *mut u8, sjis_buff: *const u16) -> i32 {
    // Upstream: strlen((const char *)sjis_buff)/2 — byte length
    // until the first zero byte, halved.
    let bytes = sjis_buff as *const u8;
    let mut byte_len = 0usize;
    while unsafe { *bytes.add(byte_len) } != 0 {
        byte_len += 1;
    }
    let len = (byte_len / 2) as i32;
    for i in 0..len {
        let sjis = unsafe { *sjis_buff.add(i as usize) };
        let mut ascii = is_special_sjis(sjis) as i32;
        if ascii == 0 {
            ascii = (((sjis & 0xff00) >> 8) as i32) - 0x1f;
            if ascii > 96 {
                ascii -= 1;
            }
        }
        unsafe {
            *ascii_buff.add(i as usize) = ascii as u8;
        }
    }
    unsafe {
        *ascii_buff.add(len as usize) = 0;
    }
    len
}

/// `strcpy_sjis(sjis_buff, ascii_buff)`: convert an ASCII string
/// to SJIS (u16-per-char), NUL-terminated; returns the length.
///
/// # Safety
/// Both pointers must reference valid NUL-terminated strings
/// with room for the converted output in `sjis_buff`.
#[no_mangle]
pub unsafe extern "C" fn strcpy_sjis(sjis_buff: *mut u16, ascii_buff: *const u8) -> i32 {
    let mut len = 0usize;
    while unsafe { *ascii_buff.add(len) } != 0 {
        len += 1;
    }
    for i in 0..len {
        let raw = unsafe { *ascii_buff.add(i) };
        let sjis = {
            let special = is_special_ascii(raw);
            if special != 0 {
                special
            } else {
                let mut ascii = raw as u32;
                if ascii > 96 {
                    ascii += 1;
                }
                (((ascii + 0x1f) << 8) | 0x82) as u16
            }
        };
        unsafe {
            *sjis_buff.add(i) = sjis;
        }
    }
    unsafe {
        *sjis_buff.add(len) = 0;
    }
    len as i32
}
