//! Status area for the full LCD preview. Firmware still draws in 480 × 240 coordinates.

use std::sync::{Mutex, OnceLock};

use ozton_sim_core::protocol::DISPLAY_HEADER_HEIGHT;

use super::{DisplayState, W, display, glyphs::TextStyle, rgb888_to_rgb565};

const HEADER_PIXELS: usize = W * DISPLAY_HEADER_HEIGHT as usize;

// Header layout and brain.png from RoboScope (634fb201d3b3).
// See font/ROBOSCOPE-LICENSE-MIT.
const CYAN: u32 = 0x0099cc;
const ICON_X: i32 = W as i32 - 36 - 4;

fn display_name(name: &str) -> String {
    if name.chars().count() > 15 {
        format!("{}...", name.chars().take(13).collect::<String>())
    } else {
        name.to_owned()
    }
}

fn header() -> DisplayState {
    let mut canvas = DisplayState::new();
    let bottom = i32::from(DISPLAY_HEADER_HEIGHT) - 1;
    canvas.fill_rect(0, 0, W as i32 - 1, bottom, CYAN);
    let name = std::env::current_exe()
        .ok()
        .and_then(|path| {
            path.file_stem()
                .and_then(|stem| stem.to_str())
                .map(display_name)
        })
        .unwrap_or_default();
    canvas.fg_rgb = 0;
    canvas.clip = [0, 0, 239, bottom];
    canvas.draw_styled_text(
        8,
        0,
        false,
        &name,
        &TextStyle::named("proportional", (2, 5)),
    );
    canvas.clip[2] = W as i32 - 1;

    let mut pixels = [0; 36 * 26 * 4];
    let decoder = png::Decoder::new(std::io::Cursor::new(include_bytes!("brain.png")));
    decoder
        .read_info()
        .expect("embedded Brain icon")
        .next_frame(&mut pixels)
        .expect("RGBA Brain icon");
    for (i, pixel) in pixels.as_chunks::<4>().0.iter().enumerate() {
        let rgb = u32::from_be_bytes([0, pixel[0], pixel[1], pixel[2]]);
        canvas.put_px(
            ICON_X + (i % 36) as i32,
            (i / 36) as i32 - 1,
            rgb888_to_rgb565(rgb),
        );
    }
    canvas.fill_rect(465, 26, 466, 28, 0);
    canvas
}

#[derive(Default)]
struct StatusBar {
    previous: Option<(u64, u8, bool)>,
    canvas: Option<DisplayState>,
}

impl StatusBar {
    fn update(&mut self, elapsed_us: u64, battery_pct: f64) -> bool {
        let seconds = elapsed_us / 1_000_000;
        let charge = (battery_pct.clamp(0.0, 100.0) / 10.0) as u8;
        let low = battery_pct <= 30.0;
        let status = (seconds, charge, low);
        if self.previous == Some(status) {
            return false;
        }
        self.previous = Some(status);

        let canvas = self.canvas.get_or_insert_with(header);
        canvas.fill_rect(
            246,
            0,
            ICON_X - 1,
            i32::from(DISPLAY_HEADER_HEIGHT) - 1,
            CYAN,
        );
        let elapsed = format!("{}:{:02}", seconds / 60, seconds % 60);
        canvas.draw_styled_text(
            246,
            3,
            false,
            &elapsed,
            &TextStyle::named("NotoMono_39pt", (3, 5)),
        );
        canvas.fill_rect(452, 23, 464, 31, 0);
        let color = if low { 0xffa500 } else { 0x93c83f };
        canvas.fill_rect(453, 24, 453 + i32::from(charge), 30, color);
        true
    }
}

pub(crate) fn take_dirty_frame(elapsed_us: u64, battery_pct: f64) -> Option<Vec<u16>> {
    static STATUS: OnceLock<Mutex<StatusBar>> = OnceLock::new();

    let mut display = display().lock().ok()?;
    let mut status = STATUS.get_or_init(Mutex::default).lock().ok()?;
    let status_changed = status.update(elapsed_us, battery_pct);

    let user_changed = display.dirty && display.visible() != display.last_sent;
    display.dirty = false;
    if !user_changed && !status_changed {
        return None;
    }

    let status = &status.canvas.as_ref()?.visible()[..HEADER_PIXELS];
    let mut frame = Vec::with_capacity(HEADER_PIXELS + display.visible().len());
    frame.extend_from_slice(status);
    frame.extend_from_slice(display.visible());
    if user_changed {
        display.last_sent.clear();
        display.last_sent.extend_from_slice(&frame[HEADER_PIXELS..]);
    }
    Some(frame)
}

#[cfg(test)]
mod tests {
    use ozton_sim_core::protocol::{
        DISPLAY_LCD_HEIGHT, DISPLAY_WIDTH, decode_display_rgba, encode_display_rgb565,
    };

    use super::*;

    #[test]
    fn firmware_header_has_program_timer_and_charge_indicator() {
        assert_eq!(display_name("drivetrain-28002a"), "drivetrain-28...");
        let mut bar = StatusBar::default();
        for (percent, color, end) in [
            (100., 0x93c83f, 463),
            (30.1, 0x93c83f, 456),
            (30., 0xffa500, 456),
        ] {
            assert!(bar.update(65_000_000, percent));
            let pixels = bar.canvas.as_ref().unwrap().visible();
            assert_eq!(pixels[0], rgb888_to_rgb565(CYAN));
            assert_eq!(pixels[24 * W + end], rgb888_to_rgb565(color));
            assert_eq!(pixels[24 * W + end + 1], 0);
            for range in [8..240, 246..320, 440..476] {
                assert!((0..23).any(|y| {
                    pixels[y * W..][range.clone()]
                        .iter()
                        .any(|&px| px != pixels[0])
                }));
            }
        }
    }

    #[test]
    fn preview_keeps_header_outside_firmware_coordinates() {
        super::super::vexDisplayForegroundColor(0xff0000);
        super::super::vexDisplayPixelSet(0, 0);

        let frame = take_dirty_frame(0, 100.0).expect("initial full LCD frame");
        let payload = encode_display_rgb565(DISPLAY_WIDTH, DISPLAY_LCD_HEIGHT, &frame);
        let (width, height, rgba) = decode_display_rgba(&payload).unwrap();
        assert_eq!((width, height), (480, 272));
        assert_eq!(&rgba[HEADER_PIXELS * 4..][..4], &[255, 0, 0, 255]);
        assert!(take_dirty_frame(20_000, 100.0).is_none());

        let elapsed = take_dirty_frame(1_000_000, 100.0).expect("status changed by elapsed time");
        assert_ne!(&elapsed[..HEADER_PIXELS], &frame[..HEADER_PIXELS]);
        assert_eq!(&elapsed[HEADER_PIXELS..], &frame[HEADER_PIXELS..]);
    }
}
