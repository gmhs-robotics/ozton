use super::{
    alignment::{in_range, micros, pose},
    anchor, Source,
};
use crate::{shell::commands::Command, App, Form};

impl App {
    pub(crate) fn session_controls(&mut self, ui: &mut Form, id: u64) {
        let root = self.root().map(std::path::Path::to_owned);
        let field = &mut self.field;
        let Some(primary) = field.tabs.iter().find(|t| t.id == id) else {
            return;
        };
        let selected = primary.input;
        let base = field.sessions.inputs[&selected];
        let time = base.clock.and_then(|c| primary.session_time(c));
        let observed = primary
            .history()
            .and_then(|s| pose(&s, primary.cursor(), primary.replay.policy));
        let count = field
            .sessions
            .inputs
            .values()
            .filter(|i| i.session == base.session)
            .count();
        let recording = field.sessions.captures.contains_key(&base.session);
        let mut capture = false;
        let mut focus = None;
        let mut toggle = None;
        ui.card_section(
            format!(
                "Session · {count} {}",
                if count == 1 { "source" } else { "sources" }
            ),
            count > 1,
            |ui| {
                if count > 1 || recording {
                    let live = field.tabs.iter().any(|t| {
                        field.sessions.inputs[&t.input].session == base.session
                            && t.source.streaming()
                            && !field.sessions.excluded.contains(&t.input)
                    });
                    capture = ui.action(
                        recording || root.is_some(),
                        recording,
                        if recording {
                            "Finish session recording"
                        } else if live {
                            "Record session"
                        } else {
                            "Save session recording"
                        },
                    );
                    if root.is_none() {
                        ui.weak("Open a project to save a session.");
                    }
                    if recording {
                        ui.weak("Recording selected inputs using their starting alignment.");
                    }
                }
                ui.menu("Add source", |ui| {
                    ui.command_button(true, false, "Recording…", Command::AttachRecording(id));
                    ui.command_button(true, false, "USB robot", Command::AddUsb);
                    ui.command_button(true, false, "Phone camera", Command::AddPhone);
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
                    ui.weak("Select an aligned source to link this clock.");
                }
                for other in field
                    .tabs
                    .iter()
                    .filter(|t| !matches!(t.source, Source::Shared { .. }))
                {
                    let key = other.input;
                    let input = field.sessions.inputs[&key];
                    if input.session != base.session
                        || (other.id != id
                            && key == selected
                            && !matches!(primary.source, Source::Shared { .. }))
                    {
                        continue;
                    }
                    ui.scope(key, |ui| {
                        let history = other.history();
                        let status = if other.is_loading() {
                            "Loading"
                        } else if other.source.streaming() {
                            "Live"
                        } else if history.is_some() {
                            "Recorded"
                        } else {
                            "Waiting"
                        };
                        ui.readout(&format!("#{key} · {status}"), other.title());
                        if let Some(s) = &history {
                            ui.readout(
                                &format!("Robot {}", input.entity),
                                format!("0 – {:.3} s", s.duration),
                            );
                        } else {
                            ui.weak("No history available");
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
                            let offset =
                                clock.first.session_us as f64 - clock.first.elapsed_us as f64;
                            ui.readout("Clock offset", format!("{:+.3} s", offset / 1e6));
                            let bound = clock.uncertainty_us(micros(other.cursor()));
                            ui.readout(
                                "Uncertainty",
                                bound.map_or_else(
                                    || "Unknown".to_string(),
                                    |us| format!("±{us} µs"),
                                ),
                            );
                            if let Some(t) = time {
                                let sample = history.as_ref().and_then(|s| {
                                    in_range(clock, t, s)
                                        .and_then(|at| pose(s, at, primary.replay.policy))
                                });
                                if let Some((p, origin)) = sample.filter(|_| compatible) {
                                    if let Some((q, _)) = observed {
                                        let angle = p[2] - q[2];
                                        ui.readout(
                                            origin,
                                            format!(
                                                "Δ {:.3} m · {:.1}°",
                                                (p[0] - q[0]).hypot(p[1] - q[1]),
                                                angle.sin().atan2(angle.cos()).to_degrees()
                                            ),
                                        );
                                    } else {
                                        ui.weak(origin);
                                    }
                                } else {
                                    ui.weak("No registered pose at this time");
                                }
                            }
                        } else {
                            ui.weak("Independent clock");
                        }
                        ui.menu("Source options", |ui| {
                            if let Some(t) = time {
                                if ui.action(
                                    history.is_some() && primary.history().is_some(),
                                    false,
                                    "Align current cursors",
                                ) {
                                    field.sessions.inputs.get_mut(&key).unwrap().clock =
                                        Some(anchor(micros(other.cursor()), t));
                                }
                            } else if let Some(t) =
                                input.clock.and_then(|clock| other.session_time(clock))
                            {
                                if ui.action(
                                    history.is_some() && primary.history().is_some(),
                                    false,
                                    "Align current cursors",
                                ) {
                                    field.sessions.inputs.get_mut(&selected).unwrap().clock =
                                        Some(anchor(micros(primary.cursor()), t));
                                }
                            }
                            if ui.action(
                                time.is_some() && input.clock.is_some(),
                                false,
                                "Unlink clock",
                            ) {
                                field.sessions.inputs.get_mut(&key).unwrap().clock = None;
                            }
                            if ui.action(
                                compatible && input.clock.is_some(),
                                false,
                                if primary.hidden.contains(&key) {
                                    "Show overlay"
                                } else {
                                    "Hide overlay"
                                },
                            ) {
                                toggle = Some(key);
                            }
                            if compatible && !primary.simulated() && !other.simulated() {
                                let same = input.entity == base.entity;
                                if ui.button(if same {
                                    "Separate robot"
                                } else {
                                    "Same physical robot"
                                }) {
                                    field.sessions.inputs.get_mut(&key).unwrap().entity = if same {
                                        field.sessions.next += 1;
                                        field.sessions.next
                                    } else {
                                        base.entity
                                    };
                                }
                            }
                            if ui.button("Move to independent session") {
                                field.sessions.remove(key);
                                field.sessions.insert(key);
                            }
                        });
                    });
                }
            },
        );
        if let Some(key) = toggle {
            let hidden = &mut field.tab_mut(id).unwrap().hidden;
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
