use gpui::*;
use ozton_v5::ControllerLink;

use crate::{shell::Hub, theme::Palette};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum DeviceCategory {
    #[default]
    Inputs,
    Connections,
    Tracking,
}

impl DeviceCategory {
    pub(super) const ALL: &'static [Self] = &[Self::Inputs, Self::Connections, Self::Tracking];

    pub(super) fn presentation(self) -> (&'static str, &'static str) {
        match self {
            Self::Connections => ("Robot connections", "usb"),
            Self::Inputs => ("Driving inputs", "controller"),
            Self::Tracking => ("Tracking", "phone"),
        }
    }

    pub(super) fn status(self, hub: &Hub, p: Palette) -> (String, Rgba) {
        let v5 = &hub.model.v5;
        let snap = v5.snapshot.as_ref();
        match self {
            Self::Connections => {
                let brain_connected = v5.brain_device().is_some()
                    || snap.is_some_and(|s| {
                        matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless)
                    });
                if v5.paused_for_io {
                    ("Serial busy".to_owned(), p.yellow)
                } else if brain_connected {
                    let name = snap
                        .and_then(|s| s.brain_name.as_deref())
                        .filter(|n| !n.is_empty())
                        .unwrap_or("Connected");
                    (name.to_owned(), p.green)
                } else if v5.controllers_count() > 0 {
                    ("Controller USB".into(), p.yellow)
                } else {
                    ("Not connected".to_owned(), p.dim)
                }
            }
            Self::Inputs => match hub.model.gamepads.count() {
                0 => ("On-screen controls".into(), p.muted),
                1 => ("1 gamepad".into(), p.green),
                n => (format!("{n} gamepads"), p.green),
            },
            Self::Tracking => {
                let listener_running = hub.model.field.listener().is_some();
                let phone_count = hub.model.field.publishers().len();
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
