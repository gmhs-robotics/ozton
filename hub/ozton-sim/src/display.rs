//! Virtual VEX V5 Brain LCD framebuffer (480x240 RGB565) for simulator-only display rendering.
//!
//! Renders `vexDisplay*` primitives (fills, strokes, lines, circles, pixels, scrolls, blits,
//! and scaled ASCII text) into a double-buffered RGB565 framebuffer that `ozton-sim` streams
//! to Ozton Hub over `MSG_DISPLAY`.

mod font;
mod raster;
mod text;

use core::ffi::{CStr, c_char};
use std::sync::{Mutex, OnceLock};

use ozton_sim_core::protocol::{DISPLAY_HEIGHT, DISPLAY_WIDTH, rgb888_to_rgb565};
#[cfg(test)]
pub(crate) use text::vexDisplayPrintf;
pub use vex_sdk::v5_image;

const W: usize = DISPLAY_WIDTH as usize;
const H: usize = DISPLAY_HEIGHT as usize;
const PIXELS: usize = W * H;

struct DisplayState {
    fg_rgb: u32,
    bg_rgb: u32,
    pen_size: u32,
    text_num: u32,
    text_den: u32,
    clip: [i32; 4], // [x1, y1, x2, y2] inclusive
    double_buffered: bool,
    back: Vec<u16>,
    front: Vec<u16>,
    dirty: bool,
    last_sent: Vec<u16>,
}

static DISPLAY: OnceLock<Mutex<DisplayState>> = OnceLock::new();

fn display() -> &'static Mutex<DisplayState> {
    DISPLAY.get_or_init(|| Mutex::new(DisplayState::new()))
}

/// If the V5 Brain screen framebuffer has changed since the last read, returns a snapshot
/// of the 480x240 RGB565 front buffer and clears the dirty flag.
pub(crate) fn take_dirty_frame() -> Option<Vec<u16>> {
    let mut d = display().lock().ok()?;
    if !d.dirty {
        return None;
    }
    d.dirty = false;
    if d.visible() == d.last_sent {
        return None;
    }
    let pixels = d.visible().to_vec();
    d.last_sent.clone_from(&pixels);
    Some(pixels)
}

#[cfg(test)]
pub(crate) fn snapshot_front_buffer() -> Vec<u16> {
    display()
        .lock()
        .map(|d| d.visible().to_vec())
        .unwrap_or_else(|_| vec![0u16; PIXELS])
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayForegroundColor(col: u32) {
    if let Ok(mut d) = display().lock() {
        d.fg_rgb = col & 0x00FF_FFFF;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayBackgroundColor(col: u32) {
    if let Ok(mut d) = display().lock() {
        d.bg_rgb = col & 0x00FF_FFFF;
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayErase() {
    if let Ok(mut d) = display().lock() {
        let bg = d.bg_rgb;
        d.fill_rect(0, 0, (W - 1) as i32, (H - 1) as i32, bg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayScroll(nStartLine: i32, nLines: i32) {
    if let Ok(mut d) = display().lock() {
        d.scroll_rect(0, nStartLine, (W - 1) as i32, (H - 1) as i32, nLines);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayScrollRect(x1: i32, y1: i32, x2: i32, y2: i32, nLines: i32) {
    if let Ok(mut d) = display().lock() {
        d.scroll_rect(x1, y1, x2, y2, nLines);
    }
}

/// # Safety
/// The source must contain the pixels for the inclusive rectangle, with `srcStride` pixels per row.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayCopyRect(
    x1: i32,
    y1: i32,
    x2: i32,
    y2: i32,
    pSrc: *mut u32,
    srcStride: i32,
) {
    if pSrc.is_null() || x1 > x2 || y1 > y2 || i64::from(x2) - i64::from(x1) >= i64::from(srcStride)
    {
        return;
    }
    if let Ok(mut d) = display().lock() {
        let stride = srcStride as usize;
        for y in y1.max(0)..=y2.min(H as i32 - 1) {
            let row = (i64::from(y) - i64::from(y1)) as usize;
            for x in x1.max(0)..=x2.min(W as i32 - 1) {
                let col = (i64::from(x) - i64::from(x1)) as usize;
                // SAFETY: the SDK caller supplies the source rectangle with this stride.
                let rgb = unsafe { *pSrc.add(row * stride + col) };
                d.put_px(x, y, rgb888_to_rgb565(rgb));
            }
        }
        d.commit_immediate();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayPixelSet(x: u32, y: u32) {
    if let Ok(mut d) = display().lock() {
        let fg = rgb888_to_rgb565(d.fg_rgb);
        d.put_px(x as i32, y as i32, fg);
        d.commit_immediate();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayPixelClear(x: u32, y: u32) {
    if let Ok(mut d) = display().lock() {
        let bg = rgb888_to_rgb565(d.bg_rgb);
        d.put_px(x as i32, y as i32, bg);
        d.commit_immediate();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayLineDraw(x1: i32, y1: i32, x2: i32, y2: i32) {
    if let Ok(mut d) = display().lock() {
        let fg = d.fg_rgb;
        d.draw_line(x1, y1, x2, y2, fg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayLineClear(x1: i32, y1: i32, x2: i32, y2: i32) {
    if let Ok(mut d) = display().lock() {
        let bg = d.bg_rgb;
        d.draw_line(x1, y1, x2, y2, bg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayRectDraw(x1: i32, y1: i32, x2: i32, y2: i32) {
    if let Ok(mut d) = display().lock() {
        let fg = d.fg_rgb;
        d.draw_rect(x1, y1, x2, y2, fg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayRectClear(x1: i32, y1: i32, x2: i32, y2: i32) {
    if let Ok(mut d) = display().lock() {
        let bg = d.bg_rgb;
        d.fill_rect(x1, y1, x2, y2, bg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayRectFill(x1: i32, y1: i32, x2: i32, y2: i32) {
    if let Ok(mut d) = display().lock() {
        let fg = d.fg_rgb;
        d.fill_rect(x1, y1, x2, y2, fg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayCircleDraw(xc: i32, yc: i32, radius: i32) {
    if let Ok(mut d) = display().lock() {
        let fg = d.fg_rgb;
        d.draw_circle(xc, yc, radius, fg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayCircleClear(xc: i32, yc: i32, radius: i32) {
    if let Ok(mut d) = display().lock() {
        let bg = d.bg_rgb;
        d.fill_circle(xc, yc, radius, bg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayCircleFill(xc: i32, yc: i32, radius: i32) {
    if let Ok(mut d) = display().lock() {
        let fg = d.fg_rgb;
        d.fill_circle(xc, yc, radius, fg);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayTextSize(n: u32, d: u32) {
    if let Ok(mut disp) = display().lock() {
        disp.text_num = n.max(1);
        disp.text_den = d.max(1);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayFontNamedSet(_pFontName: *const c_char) {}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayForegroundColorGet() -> u32 {
    display().lock().map(|d| d.fg_rgb).unwrap_or(0x00FF_FFFF)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayBackgroundColorGet() -> u32 {
    display().lock().map(|d| d.bg_rgb).unwrap_or(0)
}

/// # Safety
/// The string pointer must be null or point to a readable NUL-terminated string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayStringWidthGet(pString: *const c_char) -> i32 {
    if pString.is_null() {
        return 0;
    }
    let text = unsafe { CStr::from_ptr(pString) }.to_string_lossy();
    let Ok(d) = display().lock() else {
        return 0;
    };
    let (cw, _) = d.glyph_metrics();
    let max_chars = text.lines().map(|l| l.chars().count()).max().unwrap_or(0);
    max_chars as i32 * cw
}

/// # Safety
/// The string pointer must be null or point to a readable NUL-terminated string.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn vexDisplayStringHeightGet(pString: *const c_char) -> i32 {
    if pString.is_null() {
        return 0;
    }
    let text = unsafe { CStr::from_ptr(pString) }.to_string_lossy();
    let Ok(d) = display().lock() else {
        return 0;
    };
    let (_, ch) = d.glyph_metrics();
    let lines = text.lines().count().max(1);
    lines as i32 * ch
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayPenSizeSet(width: u32) {
    if let Ok(mut d) = display().lock() {
        d.pen_size = width.clamp(1, 32);
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayPenSizeGet() -> u32 {
    display().lock().map(|d| d.pen_size).unwrap_or(1)
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayClipRegionSet(x1: i32, y1: i32, x2: i32, y2: i32) {
    if let Ok(mut d) = display().lock() {
        d.clip = [
            x1.min(x2).clamp(0, (W - 1) as i32),
            y1.min(y2).clamp(0, (H - 1) as i32),
            x1.max(x2).clamp(0, (W - 1) as i32),
            y1.max(y2).clamp(0, (H - 1) as i32),
        ];
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayRender(_bVsyncWait: bool, _bRunScheduler: bool) {
    if let Ok(mut d) = display().lock() {
        d.double_buffered = true;
        d.flush_double_buffer();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayDoubleBufferDisable() {
    if let Ok(mut d) = display().lock() {
        d.double_buffered = false;
        d.flush_double_buffer();
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn vexDisplayClipRegionSetWithIndex(
    _index: i32,
    x1: i32,
    y1: i32,
    x2: i32,
    y2: i32,
) {
    vexDisplayClipRegionSet(x1, y1, x2, y2);
}

#[unsafe(no_mangle)]
pub extern "C" fn vexImageBmpRead(
    _ibuf: *const u8,
    _oBuf: *mut v5_image,
    _maxw: u32,
    _maxh: u32,
) -> u32 {
    0
}

#[unsafe(no_mangle)]
pub extern "C" fn vexImagePngRead(
    _ibuf: *const u8,
    _oBuf: *mut v5_image,
    _maxw: u32,
    _maxh: u32,
    _ibuflen: u32,
) -> u32 {
    0
}
