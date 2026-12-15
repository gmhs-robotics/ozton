use super::{DisplayState, H, PIXELS, W, font::ascii_glyph_8x8, rgb888_to_rgb565};

impl DisplayState {
    pub(super) fn new() -> Self {
        Self {
            fg_rgb: 0x00FF_FFFF,
            bg_rgb: 0x0000_0000,
            pen_size: 1,
            text_num: 1,
            text_den: 3, // FontSize::MEDIUM (~16 px tall)
            clip: [0, 0, (W - 1) as i32, (H - 1) as i32],
            double_buffered: false,
            back: vec![0u16; PIXELS],
            front: vec![0u16; PIXELS],
            dirty: true,
            last_sent: Vec::new(),
        }
    }

    pub(super) fn commit_immediate(&mut self) {
        if !self.double_buffered {
            self.dirty = true;
        }
    }

    pub(super) fn visible(&self) -> &[u16] {
        if self.double_buffered {
            &self.front
        } else {
            &self.back
        }
    }

    pub(super) fn flush_double_buffer(&mut self) {
        self.front.copy_from_slice(&self.back);
        self.dirty = true;
    }

    #[inline]
    pub(super) fn put_px(&mut self, x: i32, y: i32, col565: u16) {
        if x < self.clip[0] || x > self.clip[2] || y < self.clip[1] || y > self.clip[3] {
            return;
        }
        if x >= 0 && x < W as i32 && y >= 0 && y < H as i32 {
            self.back[y as usize * W + x as usize] = col565;
        }
    }

    pub(super) fn fill_rect(&mut self, x1: i32, y1: i32, x2: i32, y2: i32, col_rgb: u32) {
        let lo_x = x1.min(x2).max(self.clip[0]).max(0);
        let hi_x = x1.max(x2).min(self.clip[2]).min((W - 1) as i32);
        let lo_y = y1.min(y2).max(self.clip[1]).max(0);
        let hi_y = y1.max(y2).min(self.clip[3]).min((H - 1) as i32);
        if lo_x > hi_x || lo_y > hi_y {
            return;
        }
        let col = rgb888_to_rgb565(col_rgb);
        for y in lo_y..=hi_y {
            let row = y as usize * W;
            self.back[row + lo_x as usize..=row + hi_x as usize].fill(col);
        }
        self.commit_immediate();
    }

    pub(super) fn draw_rect(&mut self, x1: i32, y1: i32, x2: i32, y2: i32, col_rgb: u32) {
        let lx = x1.min(x2);
        let rx = x1.max(x2);
        let ty = y1.min(y2);
        let by = y1.max(y2);
        let t = (self.pen_size as i32).clamp(1, 16) - 1;
        let was_db = self.double_buffered;
        self.double_buffered = true;
        self.fill_rect(lx, ty, rx, ty + t, col_rgb);
        self.fill_rect(lx, by - t, rx, by, col_rgb);
        self.fill_rect(lx, ty, lx + t, by, col_rgb);
        self.fill_rect(rx - t, ty, rx, by, col_rgb);
        self.double_buffered = was_db;
        self.commit_immediate();
    }

    pub(super) fn draw_line(&mut self, x1: i32, y1: i32, x2: i32, y2: i32, col_rgb: u32) {
        let col = rgb888_to_rgb565(col_rgb);
        let r = ((self.pen_size as i32).clamp(1, 12) - 1) / 2;
        let dx = (x2 - x1).abs();
        let sx = if x1 < x2 { 1 } else { -1 };
        let dy = -(y2 - y1).abs();
        let sy = if y1 < y2 { 1 } else { -1 };
        let mut err = dx + dy;
        let mut x = x1;
        let mut y = y1;
        loop {
            for oy in -r..=r {
                for ox in -r..=r {
                    self.put_px(x + ox, y + oy, col);
                }
            }
            if x == x2 && y == y2 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                if x == x2 {
                    break;
                }
                err += dy;
                x += sx;
            }
            if e2 <= dx {
                if y == y2 {
                    break;
                }
                err += dx;
                y += sy;
            }
        }
        self.commit_immediate();
    }

    pub(super) fn fill_circle(&mut self, xc: i32, yc: i32, radius: i32, col_rgb: u32) {
        if radius <= 0 {
            self.put_px(xc, yc, rgb888_to_rgb565(col_rgb));
            self.commit_immediate();
            return;
        }
        let col = rgb888_to_rgb565(col_rgb);
        let r2 = i64::from(radius) * i64::from(radius);
        for dy in -radius..=radius {
            let y = yc + dy;
            if y < self.clip[1] || y > self.clip[3] || y < 0 || y >= H as i32 {
                continue;
            }
            let max_dx = ((r2 - i64::from(dy) * i64::from(dy)) as f64).sqrt() as i32;
            let lx = (xc - max_dx).max(self.clip[0]).max(0);
            let rx = (xc + max_dx).min(self.clip[2]).min((W - 1) as i32);
            if lx <= rx {
                let row = y as usize * W;
                self.back[row + lx as usize..=row + rx as usize].fill(col);
            }
        }
        self.commit_immediate();
    }

    pub(super) fn draw_circle(&mut self, xc: i32, yc: i32, radius: i32, col_rgb: u32) {
        if radius <= 0 {
            self.put_px(xc, yc, rgb888_to_rgb565(col_rgb));
            self.commit_immediate();
            return;
        }
        let col = rgb888_to_rgb565(col_rgb);
        let mut x = radius;
        let mut y = 0;
        let mut d = 1 - radius;
        while x >= y {
            for (px, py) in [
                (xc + x, yc + y),
                (xc + y, yc + x),
                (xc - y, yc + x),
                (xc - x, yc + y),
                (xc - x, yc - y),
                (xc - y, yc - x),
                (xc + y, yc - x),
                (xc + x, yc - y),
            ] {
                self.put_px(px, py, col);
            }
            y += 1;
            if d < 0 {
                d += 2 * y + 1;
            } else {
                x -= 1;
                d += 2 * (y - x) + 1;
            }
        }
        self.commit_immediate();
    }

    pub(super) fn scroll_rect(&mut self, x1: i32, y1: i32, x2: i32, y2: i32, lines: i32) {
        let lx = x1.min(x2).max(0).min((W - 1) as i32) as usize;
        let rx = x1.max(x2).max(0).min((W - 1) as i32) as usize;
        let ty = y1.min(y2).max(0).min((H - 1) as i32) as usize;
        let by = y1.max(y2).max(0).min((H - 1) as i32) as usize;
        if lx > rx || ty > by || lines == 0 {
            return;
        }
        let bg = rgb888_to_rgb565(self.bg_rgb);
        let shift = lines.unsigned_abs() as usize;
        if lines > 0 {
            for y in ty..=by {
                let dst = y * W;
                if y + shift <= by {
                    let src = (y + shift) * W;
                    self.back.copy_within(src + lx..=src + rx, dst + lx);
                } else {
                    self.back[dst + lx..=dst + rx].fill(bg);
                }
            }
        } else {
            for y in (ty..=by).rev() {
                let dst = y * W;
                if y >= ty + shift {
                    let src = (y - shift) * W;
                    self.back.copy_within(src + lx..=src + rx, dst + lx);
                } else {
                    self.back[dst + lx..=dst + rx].fill(bg);
                }
            }
        }
        self.commit_immediate();
    }

    pub(super) fn glyph_metrics(&self) -> (i32, i32) {
        let scale = f64::from(self.text_num.max(1)) / f64::from(self.text_den.max(1));
        let h = (48.0 * scale).round().clamp(8.0, 64.0) as i32;
        let w = (f64::from(h) * 0.625).round().clamp(5.0, 40.0) as i32;
        (w, h)
    }

    pub(super) fn draw_text_scaled(
        &mut self,
        x0: i32,
        y0: i32,
        opaque: bool,
        text: &str,
        char_w: i32,
        char_h: i32,
    ) {
        let fg = rgb888_to_rgb565(self.fg_rgb);
        let bg = rgb888_to_rgb565(self.bg_rgb);
        let mut cx = x0;
        let mut cy = y0;
        for ch in text.chars() {
            if ch == '\n' {
                cx = x0;
                cy += char_h + 2;
                continue;
            }
            if ch == '\r' {
                cx = x0;
                continue;
            }
            let glyph = ascii_glyph_8x8(ch);
            for py in 0..char_h {
                let gy = ((py * 8) / char_h.max(1)).clamp(0, 7) as usize;
                let bits = glyph[gy];
                for px in 0..char_w {
                    let gx = ((px * 8) / char_w.max(1)).clamp(0, 7) as usize;
                    let on = ((bits >> (7 - gx)) & 1) != 0;
                    if on {
                        self.put_px(cx + px, cy + py, fg);
                    } else if opaque {
                        self.put_px(cx + px, cy + py, bg);
                    }
                }
            }
            cx += char_w;
        }
        self.commit_immediate();
    }

    pub(super) fn draw_text(&mut self, x0: i32, y0: i32, opaque: bool, text: &str) {
        let (cw, ch) = self.glyph_metrics();
        self.draw_text_scaled(x0, y0, opaque, text, cw, ch);
    }
}
