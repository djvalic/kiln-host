//! Variable length quantity integers (msgproto.py `PT_uint32`,
//! msgblock.c `encode_int` / `parse_int`).

use crate::{Error, Result};

/// Encode like msgproto.py `PT_uint32.encode` (Python ints). For values in
/// the int32 range this is also what msgblock.c `encode_int` writes; for
/// values 2^31..2^32 Python writes 5 bytes (0x88..0x8f first), C writes the
/// int32 reinterpretation. Both decode to the same masked value, and both
/// come back byte exact when the raw (unmasked) value is re-encoded here.
pub fn encode(out: &mut Vec<u8>, v: i64) {
    if v >= 0xc000000 || v < -0x4000000 {
        out.push((((v >> 28) & 0x7f) | 0x80) as u8);
    }
    if v >= 0x180000 || v < -0x80000 {
        out.push((((v >> 21) & 0x7f) | 0x80) as u8);
    }
    if v >= 0x3000 || v < -0x1000 {
        out.push((((v >> 14) & 0x7f) | 0x80) as u8);
    }
    if v >= 0x60 || v < -0x20 {
        out.push((((v >> 7) & 0x7f) | 0x80) as u8);
    }
    out.push((v & 0x7f) as u8);
}

/// Encode a uint32 like msgblock.c `encode_int` (C side, e.g. stepcompress).
/// Small negative int32 values get the short signed form; the 5 byte form
/// takes `v >> 28` of the unsigned value, so it equals Python's encoding of
/// the unsigned value.
pub fn encode_c(out: &mut Vec<u8>, v: u32) {
    let sv = v as i32 as i64;
    if (-(1i64 << 26)..(3i64 << 26)).contains(&sv) {
        encode(out, sv)
    } else {
        encode(out, v as i64)
    }
}

/// Parse one VLQ at `pos`; returns the raw signed value (before Klipper's
/// `& 0xffffffff` for unsigned types) and the new position.
pub fn parse(s: &[u8], mut pos: usize) -> Result<(i64, usize)> {
    let mut c = byte(s, pos)?;
    pos += 1;
    let mut v = (c & 0x7f) as i64;
    if (c & 0x60) == 0x60 {
        v |= -0x20;
    }
    while c & 0x80 != 0 {
        c = byte(s, pos)?;
        pos += 1;
        v = v.wrapping_shl(7) | (c & 0x7f) as i64;
    }
    Ok((v, pos))
}

pub(crate) fn byte(s: &[u8], pos: usize) -> Result<u8> {
    s.get(pos)
        .copied()
        .ok_or_else(|| Error::new("index out of range (message truncated)"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn python_and_c_forms() {
        let mut a = vec![];
        encode(&mut a, 0xffff_ffff);
        assert_eq!(a, [0x8f, 0xff, 0xff, 0xff, 0x7f]);
        let mut b = vec![];
        encode_c(&mut b, 0xffff_ffff);
        assert_eq!(b, [0x7f]);
        assert_eq!(parse(&a, 0).unwrap().0 & 0xffff_ffff, 0xffff_ffff);
        assert_eq!(parse(&b, 0).unwrap().0 & 0xffff_ffff, 0xffff_ffff);
        for v in [0i64, 1, -1, 95, 96, -32, -33, 12287, 12288, -4096, -4097, 1 << 31, -(1 << 31)] {
            let mut o = vec![];
            encode(&mut o, v);
            let (r, p) = parse(&o, 0).unwrap();
            assert_eq!((r, p), (v, o.len()), "{v}");
        }
        // C encode_int, literal port, against encode_c
        fn c_encode_int(v: u32) -> Vec<u8> {
            let sv = v as i32 as i64;
            let mut o = vec![];
            let n = if sv < (3 << 5) && sv >= -(1 << 5) {
                1
            } else if sv < (3 << 12) && sv >= -(1 << 12) {
                2
            } else if sv < (3 << 19) && sv >= -(1 << 19) {
                3
            } else if sv < (3 << 26) && sv >= -(1 << 26) {
                4
            } else {
                5
            };
            if n >= 5 {
                o.push(((v >> 28) | 0x80) as u8);
            }
            if n >= 4 {
                o.push((((v >> 21) & 0x7f) | 0x80) as u8);
            }
            if n >= 3 {
                o.push((((v >> 14) & 0x7f) | 0x80) as u8);
            }
            if n >= 2 {
                o.push((((v >> 7) & 0x7f) | 0x80) as u8);
            }
            o.push((v & 0x7f) as u8);
            o
        }
        for v in [0u32, 5, 95, 96, 0x7fff_ffff, 0x8000_0000, 0xfc00_0000, 0xfbff_ffff,
                  0xffff_ffe0, 0xffff_ffdf, 0x0bff_ffff, 0x0c00_0000, 0xf000_0000] {
            let mut c = vec![];
            encode_c(&mut c, v);
            assert_eq!(c, c_encode_int(v), "{v:#x}");
            // raw value re-encodes to the same bytes
            let (raw, _) = parse(&c, 0).unwrap();
            let mut again = vec![];
            encode(&mut again, raw);
            assert_eq!(again, c, "{v:#x}");
        }
    }
}
