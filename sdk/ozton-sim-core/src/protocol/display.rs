/// Convert `0x00RRGGBB` to packed RGB565.
#[inline]
pub const fn rgb888_to_rgb565(rgb: u32) -> u16 {
    let r = ((rgb >> 16) & 0xFF) as u16;
    let g = ((rgb >> 8) & 0xFF) as u16;
    let b = (rgb & 0xFF) as u16;
    ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
}

/// Convert packed RGB565 to `[r, g, b, 255]`.
#[inline]
pub const fn rgb565_to_rgba8(c: u16) -> [u8; 4] {
    let r5 = (c >> 11) & 0x1F;
    let g6 = (c >> 5) & 0x3F;
    let b5 = c & 0x1F;
    let r = ((r5 << 3) | (r5 >> 2)) as u8;
    let g = ((g6 << 2) | (g6 >> 4)) as u8;
    let b = ((b5 << 3) | (b5 >> 2)) as u8;
    [r, g, b, 255]
}

/// Encode a V5 Brain display framebuffer (`pixels.len() == width * height`, RGB565)
/// using fast PackBits-style run-length encoding for low-bandwidth simulator IPC.
pub fn encode_display_rgb565(width: u16, height: u16, pixels: &[u16]) -> Vec<u8> {
    let total = usize::from(width) * usize::from(height);
    let src = &pixels[..pixels.len().min(total)];
    let mut out = Vec::with_capacity(5 + src.len() / 4);
    out.extend_from_slice(&width.to_le_bytes());
    out.extend_from_slice(&height.to_le_bytes());
    out.push(1); // encoding = 1 (RLE RGB565)

    let mut i = 0;
    while i < src.len() {
        let mut run = 1;
        while i + run < src.len() && run < 128 && src[i + run] == src[i] {
            run += 1;
        }
        if run >= 2 {
            out.push(0x80 | ((run - 1) as u8));
            out.extend_from_slice(&src[i].to_le_bytes());
            i += run;
        } else {
            let start = i;
            let mut lit = 1;
            while start + lit < src.len() && lit < 128 {
                if start + lit + 1 < src.len() && src[start + lit] == src[start + lit + 1] {
                    break;
                }
                lit += 1;
            }
            out.push((lit - 1) as u8);
            for &px in &src[start..start + lit] {
                out.extend_from_slice(&px.to_le_bytes());
            }
            i += lit;
        }
    }
    out
}

/// Decode a `MSG_DISPLAY` payload into `(width, height, rgba8_bytes)`.
pub fn decode_display_rgba(payload: &[u8]) -> Option<(u16, u16, Vec<u8>)> {
    if payload.len() < 5 {
        return None;
    }
    let width = u16::from_le_bytes([payload[0], payload[1]]);
    let height = u16::from_le_bytes([payload[2], payload[3]]);
    if width == 0 || height == 0 || width > 1024 || height > 1024 {
        return None;
    }
    let total = usize::from(width) * usize::from(height);
    let encoding = payload[4];
    let body = &payload[5..];
    let mut rgba = vec![0u8; total * 4];
    match encoding {
        0 => {
            if body.len() != total * 2 {
                return None;
            }
            for idx in 0..total {
                let c = u16::from_le_bytes([body[idx * 2], body[idx * 2 + 1]]);
                rgba[idx * 4..idx * 4 + 4].copy_from_slice(&rgb565_to_rgba8(c));
            }
            Some((width, height, rgba))
        }
        1 => {
            let mut pos = 0;
            let mut out_px = 0;
            while pos < body.len() && out_px < total {
                let hdr = body[pos];
                pos += 1;
                if (hdr & 0x80) != 0 {
                    let count = usize::from((hdr & 0x7F) + 1);
                    if pos + 2 > body.len() {
                        return None;
                    }
                    let c = u16::from_le_bytes([body[pos], body[pos + 1]]);
                    pos += 2;
                    let px = rgb565_to_rgba8(c);
                    let end = out_px + count;
                    if end > total {
                        return None;
                    }
                    for idx in out_px..end {
                        rgba[idx * 4..idx * 4 + 4].copy_from_slice(&px);
                    }
                    out_px = end;
                } else {
                    let count = usize::from(hdr + 1);
                    if pos + count * 2 > body.len() {
                        return None;
                    }
                    let end = out_px + count;
                    if end > total {
                        return None;
                    }
                    for idx in out_px..end {
                        let c = u16::from_le_bytes([body[pos], body[pos + 1]]);
                        pos += 2;
                        rgba[idx * 4..idx * 4 + 4].copy_from_slice(&rgb565_to_rgba8(c));
                    }
                    out_px = end;
                }
            }
            (out_px == total && pos == body.len()).then_some((width, height, rgba))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn display_rle_rgb565_roundtrips_and_compresses() {
        let w = 64u16;
        let h = 32u16;
        let mut px = vec![rgb888_to_rgb565(0x10_20_30); usize::from(w) * usize::from(h)];
        for x in 10..30 {
            px[usize::from(w) * 5 + x] = rgb888_to_rgb565(0xFF_80_00);
        }
        px[7] = rgb888_to_rgb565(0x00_FF_40);
        let encoded = encode_display_rgb565(w, h, &px);
        assert!(
            encoded.len() < px.len() / 2,
            "expected strong RLE compression"
        );
        let (dw, dh, rgba) = decode_display_rgba(&encoded).expect("decode RLE display");
        assert_eq!((dw, dh), (w, h));
        assert_eq!(rgba.len(), usize::from(w) * usize::from(h) * 4);
        assert_eq!(&rgba[0..4], &rgb565_to_rgba8(px[0]));
        assert_eq!(&rgba[7 * 4..7 * 4 + 4], &rgb565_to_rgba8(px[7]));
        let idx = usize::from(w) * 5 + 15;
        assert_eq!(&rgba[idx * 4..idx * 4 + 4], &rgb565_to_rgba8(px[idx]));
    }
}
