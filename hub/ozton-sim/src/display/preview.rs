//! Status area for the full LCD preview. Firmware still draws in 480 × 240 coordinates.

use std::sync::{Mutex, OnceLock};

use ozton_sim_core::protocol::DISPLAY_HEADER_HEIGHT;

use super::{DisplayState, W, display, glyphs::TextStyle};

const HEADER_PIXELS: usize = W * DISPLAY_HEADER_HEIGHT as usize;

#[derive(Default)]
struct StatusBar {
    previous: Option<(u64, u8)>,
    canvas: Option<DisplayState>,
}

impl StatusBar {
    fn update(&mut self, elapsed_us: u64, battery_pct: f64) -> bool {
        let seconds = elapsed_us / 1_000_000;
        let battery = battery_pct.round().clamp(0.0, 100.0) as u8;
        let status = (seconds, battery);
        if self.previous == Some(status) {
            return false;
        }
        self.previous = Some(status);

        let canvas = self.canvas.get_or_insert_with(DisplayState::new);
        canvas.fill_rect(
            0,
            0,
            W as i32 - 1,
            i32::from(DISPLAY_HEADER_HEIGHT) - 1,
            0x182530,
        );
        canvas.fg_rgb = 0xeaf2f8;
        let label = TextStyle::named("proportional", (1, 4));
        canvas.draw_styled_text(12, 5, false, "Ozton  /  V5 Sim", &label);

        let readout = format!("{:02}:{:02}    {:>3}%", seconds / 60, seconds % 60, battery);
        let values = TextStyle::named("monospace", (1, 3));
        let x = W as i32 - 12 - values.width(&readout);
        canvas.draw_styled_text(x, 5, false, &readout, &values);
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
