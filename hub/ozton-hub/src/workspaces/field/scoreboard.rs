//! Top-of-viewport match scoreboard and competition state overlay.
use gpui::{prelude::*, *};

use crate::{
    shell::Hub,
    theme::{self, Palette},
    workspaces::field::{Data, Source},
};

fn format_clock(secs: f64) -> String {
    let whole = secs.max(0.0).floor() as u64;
    format!("{}:{:02}", whole / 60, whole % 60)
}

impl Hub {
    pub(crate) fn scoreboard(
        &self,
        id: u64,
        p: Palette,
        window: &Window,
        cx: &Context<Self>,
    ) -> Option<Div> {
        let driver = self.driver_id() == Some(id);
        let caption = if driver { 14. } else { 10. };
        let value_size = if driver { 22. } else { 18. };
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
        let Data::Telemetry(data) = tab.data.as_ref()? else {
            return None;
        };
        let sim = match &tab.source {
            Source::Simulation(sim) => Some(sim.as_ref()),
            _ => None,
        };
        let live_status = sim.and_then(|s| s.status());
        let running = sim.is_some_and(|s| s.running());

        let recorded = data
            .session
            .as_ref()
            .and_then(|s| s.latest(s.competition_stream(), tab.replay.t));
        let live = live_status.as_ref().filter(|s| running && s.received);
        let clock = live.and_then(|s| s.competition.clock);
        let stage = if running {
            clock.map(|c| c.stage.name())
        } else {
            recorded.and_then(|r| r.label("stage"))
        };
        let (mode_label, mode_color) = if let Some(stage) = stage {
            match stage {
                "ready" => (Some("READY"), p.yellow),
                "autonomous" => (Some("AUTON"), p.green),
                "intermission" => (Some("BREAK"), p.yellow),
                "driver" => (Some("DRIVER"), p.blue),
                "complete" => (Some("FINAL"), p.muted),
                _ => (None, p.muted),
            }
        } else if let Some(s) = live {
            use ozton_simulator::competition::CompetitionMode;
            match s.competition.mode() {
                CompetitionMode::Disabled => (Some("DISABLED"), p.yellow),
                CompetitionMode::Autonomous => (Some("AUTON"), p.green),
                CompetitionMode::DriverControl => (Some("DRIVER"), p.blue),
            }
        } else if let Some(session) = &data.session {
            if let Some(status) = session.latest(session.competition_stream(), tab.replay.t) {
                match status.text("mode") {
                    "disabled" => (Some("DISABLED"), p.yellow),
                    "autonomous" => (Some("AUTON"), p.green),
                    "driver_control" => (Some("DRIVER"), p.blue),
                    _ => (None, p.muted),
                }
            } else if running {
                (Some("READY"), p.dim)
            } else if data.simulator {
                (None, p.muted)
            } else {
                return None;
            }
        } else {
            return None;
        };

        let clock_secs = if stage == Some("complete") {
            0.
        } else if let Some(s) = live {
            clock
                .and_then(|c| c.remaining_ms)
                .map_or(s.time_s, |ms| ms.div_ceil(1000) as f64)
        } else {
            recorded
                .and_then(|r| {
                    Some(
                        (r.num("remaining_ms")? * 0.001 - (tab.replay.t - r.time?))
                            .max(0.)
                            .ceil(),
                    )
                })
                .unwrap_or(tab.replay.t)
        };

        let score = data.score(&tab.replay);

        let center = div()
            .flex()
            .flex_col()
            .items_center()
            .justify_center()
            .px_3()
            .py_1()
            .min_w(px(96.))
            .child(
                div()
                    .font_family(theme::mono_font())
                    .text_size(px(if driver { 20. } else { 16. }))
                    .font_weight(FontWeight::BOLD)
                    .text_color(p.text)
                    .line_height(px(value_size))
                    .child(format_clock(clock_secs)),
            )
            .when_some(mode_label, |el, label| {
                el.child(
                    div().flex().items_center().gap_1().child(
                        div()
                            .text_size(px(caption))
                            .font_weight(FontWeight::BOLD)
                            .text_color(mode_color)
                            .child(label),
                    ),
                )
            });

        let radius = window.rem_size() * 0.5;
        let border_width = px(1.);
        // GPUI's overflow mask is rectangular, so round the fills inside the frame.
        let fill_radius = (radius - border_width).max(px(0.));
        let mut bar = div()
            .flex()
            .items_stretch()
            .rounded(radius)
            .border(border_width)
            .border_color(p.border)
            .bg(p.panel)
            .overflow_hidden()
            .shadow_md()
            .occlude()
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                    cx.stop_propagation();
                    hub.open_context_menu(e.position, hub.viewport_menu_items(id), w, cx);
                }),
            );

        if let Some(sc) = score {
            let is_skills = matches!(
                sc.mode,
                ozton_simulator::MatchMode::CodingSkills | ozton_simulator::MatchMode::DriverSkills
            );
            if is_skills {
                bar = bar.child(center).child(div().w_px().bg(p.border)).child(
                    div()
                        .flex()
                        .flex_col()
                        .items_center()
                        .justify_center()
                        .px_4()
                        .py_1()
                        .bg(p.accent)
                        .rounded_r(fill_radius)
                        .text_color(p.on_action)
                        .child(
                            div()
                                .font_family(theme::mono_font())
                                .text_size(px(value_size))
                                .font_weight(FontWeight::BOLD)
                                .line_height(px(value_size))
                                .child(sc.skills_score.to_string()),
                        )
                        .child(
                            div()
                                .text_size(px(caption))
                                .font_weight(FontWeight::SEMIBOLD)
                                .child("SKILLS"),
                        ),
                );
            } else {
                let side = |label: &'static str, value: i32, bg: Rgba, bonus: i32, awp: bool| {
                    div()
                        .flex()
                        .flex_col()
                        .items_center()
                        .justify_center()
                        .min_w(px(58.))
                        .px_3()
                        .py_1()
                        .bg(bg)
                        .text_color(rgb(0xFFFFFF))
                        .child(
                            div()
                                .font_family(theme::mono_font())
                                .text_size(px(value_size))
                                .font_weight(FontWeight::BOLD)
                                .line_height(px(value_size))
                                .child(value.to_string()),
                        )
                        .child(
                            div()
                                .text_size(px(caption))
                                .font_weight(FontWeight::SEMIBOLD)
                                .child(if awp {
                                    format!("{label} · AWP")
                                } else if bonus > 0 {
                                    format!("{label} +{bonus}")
                                } else {
                                    label.to_owned()
                                }),
                        )
                };
                bar = bar
                    .child(
                        side("RED", sc.red_score, p.red, sc.red_auton_bonus, sc.red_awp)
                            .rounded_l(fill_radius),
                    )
                    .child(center)
                    .child(
                        side(
                            "BLUE",
                            sc.blue_score,
                            p.blue,
                            sc.blue_auton_bonus,
                            sc.blue_awp,
                        )
                        .rounded_r(fill_radius),
                    );
            }
        } else {
            bar = bar.child(center);
        }

        Some(bar)
    }
}
