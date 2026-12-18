//! Consistent Overhead Byte Stuffing (COBS).
//!
//! Removes all zero bytes from a message at an overhead of one byte per 254
//! bytes (plus one), so that `0x00` can delimit frames.

/// Encodes `src` into `dst`. Returns the encoded length, or `None` if `dst`
/// is too small. The result contains no zero byte.
pub fn encode(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    let mut code_idx = 0usize;
    let mut out = 1usize;
    let mut code = 1u8;
    if dst.is_empty() {
        return None;
    }
    for &b in src {
        if b == 0 {
            dst[code_idx] = code;
            code_idx = out;
            out += 1;
            code = 1;
        } else {
            *dst.get_mut(out)? = b;
            out += 1;
            code += 1;
            if code == 0xFF {
                dst[code_idx] = code;
                code_idx = out;
                out += 1;
                code = 1;
            }
        }
        if code_idx >= dst.len() {
            return None;
        }
    }
    *dst.get_mut(code_idx)? = code;
    Some(out)
}

/// Decodes a COBS frame (without delimiter) in place. Returns the decoded
/// length, or `None` if the encoding is invalid.
pub fn decode_in_place(buf: &mut [u8]) -> Option<usize> {
    let mut read = 0usize;
    let mut write = 0usize;
    while read < buf.len() {
        let code = buf[read];
        if code == 0 {
            return None;
        }
        read += 1;
        let n = usize::from(code) - 1;
        if read + n > buf.len() {
            return None;
        }
        for i in 0..n {
            let b = buf[read + i];
            if b == 0 {
                return None;
            }
            buf[write] = b;
            write += 1;
        }
        read += n;
        if code != 0xFF && read < buf.len() {
            buf[write] = 0;
            write += 1;
        }
    }
    Some(write)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn enc(src: &[u8]) -> Vec<u8> {
        let mut dst = vec![0u8; src.len() + src.len() / 254 + 2];
        let n = encode(src, &mut dst).unwrap();
        dst.truncate(n);
        dst
    }

    #[test]
    fn known_vectors() {
        assert_eq!(enc(&[]), [1]);
        assert_eq!(enc(&[0]), [1, 1]);
        assert_eq!(enc(&[0, 0]), [1, 1, 1]);
        assert_eq!(enc(&[0x11, 0x22, 0x00, 0x33]), [3, 0x11, 0x22, 2, 0x33]);
        assert_eq!(enc(&[0x11, 0x00, 0x00, 0x00]), [2, 0x11, 1, 1, 1]);
        let ones: Vec<u8> = (1..=254).collect();
        let mut expected = vec![0xFF];
        expected.extend(&ones);
        expected.push(1);
        assert_eq!(enc(&ones), expected);
    }

    #[test]
    fn too_small_buffer() {
        let mut dst = [0u8; 3];
        assert_eq!(encode(&[1, 2, 3], &mut dst), None);
        assert_eq!(encode(&[1], &mut []), None);
    }

    #[test]
    fn invalid_input() {
        assert_eq!(decode_in_place(&mut [0]), None);
        assert_eq!(decode_in_place(&mut [5, 1, 2]), None);
        assert_eq!(decode_in_place(&mut [3, 1, 0]), None);
    }

    proptest! {
        #[test]
        fn roundtrip(src in proptest::collection::vec(any::<u8>(), 0..1000)) {
            let mut e = enc(&src);
            prop_assert!(!e.contains(&0));
            let n = decode_in_place(&mut e).unwrap();
            prop_assert_eq!(&e[..n], &src[..]);
        }
    }
}
