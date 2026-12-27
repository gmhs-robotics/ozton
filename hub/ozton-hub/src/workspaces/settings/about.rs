use gpui::{prelude::*, *};

use super::primitives::{outline_btn, section_block, setting_row};
use crate::{shell::Hub, theme::Palette, ui::icons::brand};

impl Hub {
    pub(super) fn render_about_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let version = env!("CARGO_PKG_VERSION");
        let platform = format!("{} · {}", std::env::consts::OS, std::env::consts::ARCH);
        let logo = div()
            .flex()
            .flex_col()
            .gap_3()
            .p_5()
            .rounded_xl()
            .border_1()
            .border_color(p.border)
            .bg(p.panel)
            .child(brand(p.is_light, 32.))
            .child(
                div()
                    .text_color(p.muted)
                    .child("Robotics engineering workspace for VEX V5"),
            );

        let details = section_block(
            "Application",
            None,
            vec![
                setting_row(
                    "Version",
                    format!("Ozton Hub {version}"),
                    self.settings.highlighted_id == Some("about-version"),
                    outline_btn(
                        "copy-hub-version",
                        Some("copy"),
                        "Copy version",
                        true,
                        p,
                        cx,
                        move |_, _, cx| {
                            crate::clipboard::set_text(
                                cx,
                                &format!(
                                    "Ozton Hub {version} ({}/{})",
                                    std::env::consts::OS,
                                    std::env::consts::ARCH
                                ),
                            );
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Platform",
                    platform,
                    false,
                    outline_btn(
                        "hub-releases",
                        Some("external-link"),
                        "Releases",
                        true,
                        p,
                        cx,
                        |_, _, cx| {
                            cx.open_url("https://github.com/gmhs-robotics/ozton/releases");
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Source and license",
                    "MIT or Apache 2.0 · Garces Memorial Robotics, team 28002A",
                    false,
                    outline_btn(
                        "hub-source",
                        Some("external-link"),
                        "Source code",
                        true,
                        p,
                        cx,
                        |_, _, cx| {
                            cx.open_url("https://github.com/gmhs-robotics/ozton");
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );
        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_4()
            .child(logo)
            .child(details)
    }
}
