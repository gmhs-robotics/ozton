use gpui::*;

use crate::{shell::Hub, theme::Palette};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum DeviceCategory {
    #[default]
    Connections,
    Inputs,
    Tracking,
}

impl DeviceCategory {
    pub(super) const ALL: &'static [Self] = &[Self::Connections, Self::Inputs, Self::Tracking];

    pub(super) fn presentation(self) -> (&'static str, &'static str) {
        match self {
            Self::Connections => ("V5 Brain", "usb"),
            Self::Inputs => ("Gamepads", "controller"),
            Self::Tracking => ("Camera tracking", "phone"),
        }
    }

    pub(super) fn status(self, hub: &Hub, p: Palette) -> (String, Rgba) {
        match self {
            Self::Connections => {
                let (label, color) = hub.brain_status(p);
                (label.to_owned(), color)
            }
            Self::Inputs => match hub.model.gamepads.count() {
                0 => ("On-screen controls".into(), p.muted),
                1 => ("1 gamepad".into(), p.green),
                n => (format!("{n} gamepads"), p.green),
            },
            Self::Tracking => {
                let listener_running = hub.model.field.listener().is_some();
                let phone_count = hub.model.field.companion_publisher_count();
                if !listener_running {
                    ("Listener stopped".to_owned(), p.dim)
                } else if phone_count == 0 {
                    ("Listening · no sources".to_owned(), p.yellow)
                } else if phone_count == 1 {
                    ("1 source active".to_owned(), p.green)
                } else {
                    (format!("{phone_count} sources active"), p.green)
                }
            }
        }
    }

    pub(super) fn render_detail(
        self,
        hub: &mut Hub,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Hub>,
    ) -> Div {
        match self {
            Self::Connections => hub.devices_v5_section(p, cx),
            Self::Inputs => hub.devices_controllers_section(p, cx),
            Self::Tracking => hub.devices_iphones_section(p, window, cx),
        }
    }
}
