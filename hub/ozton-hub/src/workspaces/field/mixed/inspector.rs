use gpui::{div, prelude::*, Role};

use super::{alignment::pose, Data, Source, Tab};
use crate::{
    shell::{commands::Command, navigator::source_glyph},
    theme::ui_px,
    ui::icons::icon,
    App, Form,
};

fn source_row(ui: &mut Form, tab: &Tab, selected: bool, included: bool) -> bool {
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
        Source::Camera(view) => view.publisher.clone(),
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
                    .child(if included { status } else { "Excluded" }),
            )
    })
}

impl App {
    pub(crate) fn session_controls(&mut self, ui: &mut Form, id: u64) {
        let root = self.root().map(std::path::Path::to_owned);
        let field = &mut self.field;
        let Some(primary) = field.tabs.iter().find(|t| t.id == id) else {
            return;
        };
        let selected = primary.input;
        let base = field.sessions.inputs[&selected];
        let recording = field.sessions.captures.contains_key(&base.session);
        let mut capture = false;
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
        let count = inputs.len();
        let live = inputs.iter().any(|tab| {
            !matches!(tab.source, Source::Replay { .. })
                && !field.sessions.excluded.contains(&tab.input)
        });
        let heading = if recording {
            "Sources · Recording"
        } else {
            "Sources"
        };
        ui.card_section(heading, live || count > 1, |ui| {
            ui.item_list(|ui| {
                for &other in &inputs {
                    let included = !field.sessions.excluded.contains(&other.input);
                    if source_row(ui, other, other.input == selected, included) && !other.detached {
                        focus = Some((other.id, true));
                    }
                }
            });
            ui.row(|ui| {
                if field.sessions.finishing.contains_key(&base.session) {
                    ui.weak("Saving…");
                } else if count > 1 || recording {
                    capture = if recording {
                        ui.destructive("Stop recording")
                    } else {
                        let ready =
                            root.is_some() && field.sessions.ready(&field.tabs, base.session);
                        ui.enabled(ready, |ui| {
                            ui.primary(if live {
                                "Record session"
                            } else {
                                "Save session"
                            })
                        })
                    };
                }
                if !recording {
                    ui.command_button(true, false, "+ USB", Command::AddUsb);
                    ui.command_button(true, false, "+ iPhone", Command::AddPhone);
                }
            });
            if !recording && count > 1 {
                if root.is_none() {
                    ui.weak("Open a project to save a session.");
                } else if let Some(tab) = inputs.iter().find(|tab| {
                    !field.sessions.excluded.contains(&tab.input) && !tab.capture_ready()
                }) {
                    ui.weak(format!("Waiting for {}", tab.display_title()));
                } else if inputs
                    .iter()
                    .all(|tab| field.sessions.excluded.contains(&tab.input))
                {
                    ui.weak("Select inputs in Session options.");
                }
            }
            if !recording {
                if let Some(path) = field.sessions.saved.get(&base.session) {
                    ui.command_button(
                        true,
                        false,
                        "Review last recording",
                        Command::LoadRecording(path.clone()),
                    );
                }
            }
            ui.collapsing("Session options", |ui| {
                let time = base.clock.and_then(|clock| primary.session_time(clock));
                let observed = primary.history().and_then(|session| {
                    pose(&session, primary.cursor(), primary.replay.policy).ok()
                });
                ui.row(|ui| {
                    ui.command_button(true, false, "Recording…", Command::AttachRecording(id));
                    ui.command_button(
                        self.project.is_some(),
                        false,
                        "Simulation",
                        Command::SetupSimulation,
                    );
                    for (&key, input) in &field.sessions.inputs {
                        if input.session == base.session {
                            continue;
                        }
                        if let Some(other) = field.tabs.iter().find(|t| t.input == key) {
                            if ui.button(format!("Attach {}", other.title())) {
                                focus = Some((key, false));
                            }
                        }
                    }
                });
                if let Some(t) = time {
                    ui.readout("Session time", format!("{:.3} s", t as f64 / 1e6));
                } else {
                    ui.weak("Independent clock. Align matching events in Source options.");
                }
                for &other in &inputs {
                    let key = other.input;
                    let input = field.sessions.inputs[&key];
                    ui.scope(key, |ui| {
                        let history = other.history();
                        ui.strong(other.title());
                        if let Some(s) = &history {
                            ui.readout(
                                &format!("Robot {}", input.entity),
                                format!("0 – {:.3} s", s.duration),
                            );
                        }
                        if count > 1 && !recording {
                            let mut include = !field.sessions.excluded.contains(&key);
                            if ui.toggle(&mut include, "Include in recording") {
                                if include {
                                    field.sessions.excluded.remove(&key);
                                } else {
                                    field.sessions.excluded.insert(key);
                                }
                            }
                        }
                        if key == selected {
                            if matches!(primary.source, Source::Shared { .. })
                                && ui.button("Show control view")
                            {
                                focus = Some((other.id, true));
                            }
                            return;
                        }
                        if !other.detached && ui.button("Make primary") {
                            focus = Some((other.id, true));
                        }
                        let compatible = primary.compatible(other);
                        if !compatible {
                            ui.weak("Different fields · overlay unavailable");
                        }
                        if let Some(clock) = input.clock {
                            super::evidence::inspect(
                                ui,
                                clock,
                                time,
                                other,
                                primary,
                                observed.as_ref().map(|(p, _)| *p),
                            );
                        } else {
                            ui.weak("Independent clock");
                        }
                        ui.menu("Source options", |ui| {
                            if field.sessions.source_options(ui, primary, other) {
                                toggle = Some(key);
                            }
                        });
                    });
                }
            });
        });
        if let Some(key) = toggle {
            let Some(tab) = field.tab_mut(id) else { return };
            let hidden = &mut tab.hidden;
            if !hidden.remove(&key) {
                hidden.insert(key);
            }
        }
        if capture {
            if recording {
                field.finish_capture(base.session, None);
            } else if let Some(root) = root {
                if let Err(error) = field.start_capture(base.session, &root) {
                    self.fail(error);
                    return;
                }
            }
        }
        match focus {
            Some((other, true)) => field.focus(other),
            Some((other, false)) => field.sessions.join(selected, other),
            None => {}
        }
    }
}
