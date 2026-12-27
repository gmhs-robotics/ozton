use gpui::{prelude::*, *};
use ozton_v5::V5BrainSnapshot;

use super::detail_row;
use crate::theme::{ui_px, Palette};

pub(super) fn brain_hardware_rows(snap: &V5BrainSnapshot, p: Palette) -> Vec<AnyElement> {
    let mut rows = Vec::new();
    for (label, value) in [
        (
            "Serial number",
            snap.serial_number.map(|serial| format!("{serial:#010X}")),
        ),
        ("CPU0", snap.cpu0_version.clone()),
        ("CPU1", snap.cpu1_version.clone()),
        ("Touch", snap.touch_version.clone()),
        (
            "Event log entries",
            snap.event_log_count.map(|count| count.to_string()),
        ),
    ] {
        if let Some(value) = value {
            rows.push(detail_row(label, value, p.text, p).into_any_element());
        }
    }
    if !snap.smart_devices.is_empty() {
        rows.push(
            div()
                .px_4()
                .pt_3()
                .pb_1()
                .text_size(ui_px(12.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.text)
                .child("Smart Ports")
                .into_any_element(),
        );
        rows.extend(snap.smart_devices.iter().map(|device| {
            let port = match device.port {
                22 => "ADI".to_owned(),
                23 => "BAT".to_owned(),
                number => format!("Port {number}"),
            };
            detail_row(
                port,
                format!("{} · v{}", device.kind, device.version),
                p.text,
                p,
            )
            .into_any_element()
        }));
    }
    rows
}
