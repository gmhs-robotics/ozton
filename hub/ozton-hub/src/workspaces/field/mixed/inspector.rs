use gpui::{div, prelude::*, Role};

use super::{alignment::pose, Data, Source, Tab};
use crate::{shell::navigator::source_glyph, theme::ui_px, ui::icons::icon, App, Form};

fn source_row(ui: &mut Form, tab: &Tab, selected: bool) -> bool {
    let p = ui.p;
    let pose = match (&tab.source, &tab.data) {
        (Source::Usb(live), _) => live.pose(),
        (Source::Camera(view), Some(Data::Camera(camera))) if !view.is_combined() => camera
            .current_reference()
            .map(|pose| [pose.x_m, pose.y_m, pose.heading_rad]),
        _ => None,
    };
    let (status, color) = match (&tab.source, &tab.data) {
        (Source::Camera(_), _) if pose.is_some() => ("Tag locked", p.green),
        (Source::Camera(_), Some(Data::Camera(camera))) => {
            if camera
                .pose
                .as_ref()
                .is_some_and(|pose| pose.received.elapsed() < crate::companion::STALE_AFTER)
            {
                ("Pose", p.blue)
            } else if camera
                .frame
                .as_ref()
                .is_some_and(|frame| frame.received.elapsed() < crate::companion::STALE_AFTER)
            {
                ("Preview", p.blue)
            } else {
                ("Waiting", p.yellow)
            }
        }
        (Source::Usb(_), _) if pose.is_some() => ("Live", p.green),
        (Source::Usb(live), _) if live.connected() => ("Connected", p.blue),
        (Source::Usb(live), _) if live.active() => ("Opening", p.dim),
        (Source::Usb(_), _) => ("Connect", p.yellow),
        _ if tab.is_loading() => ("Loading", p.dim),
        _ if tab.source.streaming() => ("Live", p.green),
        (Source::Replay { .. }, _) => ("Recorded", p.muted),
        _ => ("Waiting", p.yellow),
    };
    let title = match &tab.source {
        Source::Camera(view) => {
            let publisher = &view.publisher;
            if publisher.len() == 36 && publisher.chars().filter(|c| *c == '-').count() == 4 {
                format!("iPhone · {}", publisher.chars().take(8).collect::<String>())
            } else {
                publisher.clone()
            }
        }
        Source::Usb(live) => live.active_port().map_or_else(
            || "USB robot".to_owned(),
            |port| format!("V5 · {}", port.trim_start_matches("/dev/")),
        ),
        _ => tab.display_title(),
    };
    ui.custom_action(("source", tab.id), |id, _| {
        div()
            .id(id)
            .role(Role::Button)
            .aria_label(format!("{title} {status}"))
            .w_full()
            .flex()
            .items_center()
            .gap_2()
            .px_2()
            .py_1p5()
            .rounded_md()
            .when(selected, |row| row.bg(p.raised))
            .when(!tab.detached, |row| {
                row.cursor_pointer().hover(|row| row.bg(p.raised))
            })
            .child(icon(
                source_glyph(&tab.source),
                if selected { p.accent } else { p.muted },
            ))
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(div().truncate().child(title))
                    .when_some(pose, |row, [x, y, heading]| {
                        row.child(
                            div()
                                .text_size(ui_px(11.))
                                .text_color(p.muted)
                                .truncate()
                                .font_family(crate::theme::mono_font())
                                .child(format!("{x:.2}, {y:.2} m · {:.0}°", heading.to_degrees())),
                        )
                    }),
            )
            .child(div().flex_none().size(ui_px(6.)).rounded_full().bg(color))
            .child(
                div()
                    .flex_none()
                    .text_color(p.muted)
                    .text_size(ui_px(11.))
                    .child(status),
            )
    })
}

impl App {
    pub(crate) fn session_controls(&mut self, ui: &mut Form, id: u64) {
        ui.card_section("Sources", true, |ui| {
            self.source_list(ui, id);
            self.source_controls(ui, id);
            if let Some(tab) = self.field.tab_mut(id) {
                if !matches!(tab.source, Source::Simulation(_)) {
                    tab.control_section(ui);
                }
            }
        });
    }

    fn source_list(&mut self, ui: &mut Form, id: u64) {
        let field = &mut self.field;
        let Some(primary) = field.tabs.iter().find(|t| t.id == id) else {
            return;
        };
        let selected = primary.input;
        let base = field.sessions.inputs[&selected];
        let mut focus = None;
        let mut toggle = None;
        let inputs = field
            .tabs
            .iter()
            .filter(|tab| {
                !matches!(tab.source, Source::Shared { .. })
                    && field.sessions.inputs[&tab.input].session == base.session
            })
            .collect::<Vec<_>>();

        let time = base.clock.and_then(|clock| primary.session_time(clock));
        ui.item_list(|ui| {
            for other in inputs {
                let key = other.input;
                if source_row(ui, other, key == selected) && !other.detached {
                    focus = Some(other.id);
                }
                if key == selected {
                    continue;
                }
                ui.scope(key, |ui| {
                    ui.collapsing("Timing and overlay", |ui| {
                        let input = field.sessions.inputs[&key];
                        if let Some(t) = time {
                            ui.readout("Session time", format!("{:.3} s", t as f64 / 1e6));
                        }
                        if let Some(history) = other.history() {
                            ui.readout("Duration", format!("{:.3} s", history.duration));
                        }
                        if !primary.compatible(other) {
                            ui.weak("Different fields · overlay unavailable");
                        } else if let Some(clock) = input.clock {
                            let observed = primary.history().and_then(|session| {
                                pose(&session, primary.cursor(), primary.replay.policy).ok()
                            });
                            super::evidence::inspect(
                                ui,
                                clock,
                                time,
                                other,
                                primary,
                                observed.map(|(position, _)| position),
                            );
                        } else {
                            ui.weak("Independent clock");
                        }
                        if field.sessions.source_options(ui, primary, other) {
                            toggle = Some(key);
                        }
                    });
                });
            }
        });
        if let Some(key) = toggle {
            let Some(tab) = field.tab_mut(id) else { return };
            let hidden = &mut tab.hidden;
            if !hidden.remove(&key) {
                hidden.insert(key);
            }
        }
        if let Some(other) = focus {
            field.inspect_source(other);
        }
    }
}
