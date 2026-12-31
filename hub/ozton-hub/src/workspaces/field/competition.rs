//! Live field controls target a source, even when the visible pane is its camera or a second view.
use gpui::{prelude::*, Context, Div, Window};
use ozton_log::CompetitionMode as Mode;
use ozton_simulator::{competition::MatchTiming, MatchMode};

use super::{Source, Workspace};
use crate::{
    shell::{
        commands::{Command, SessionCommand},
        Hub,
    },
    theme::{ui_px, Palette},
    ui::Button,
    Form,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Action {
    Set(Mode),
    Run(MatchTiming),
}

#[derive(Default)]
pub(super) struct Settings {
    timing: MatchTiming,
    manual_s: u32,
    edit: bool,
    custom: bool,
}

impl Settings {
    fn manual(&self, mode: Mode) -> Action {
        if self.manual_s == 0 || mode == Mode::Disabled {
            return Action::Set(mode);
        }
        Action::Run(MatchTiming {
            ready_s: 0,
            autonomous_s: if mode == Mode::Autonomous {
                self.manual_s
            } else {
                0
            },
            intermission_s: 0,
            driver_s: if mode == Mode::DriverControl {
                self.manual_s
            } else {
                0
            },
        })
    }

    fn controls(
        &mut self,
        ui: &mut Form,
        target: u64,
        mode: Option<Mode>,
        history: bool,
        standard: MatchTiming,
    ) {
        let command = |action| Command::Session(target, SessionCommand::Field(action));
        let timing = self.timing;
        ui.row(|ui| {
            ui.command_button_kind(
                !history && (timing.autonomous_s > 0 || timing.driver_s > 0),
                Button::Primary,
                "Start match",
                command(Action::Run(timing)),
            );
            if ui.action(true, self.edit, "Timing") {
                self.edit = !self.edit;
            }
        });
        ui.row(|ui| {
            for value in [Mode::Disabled, Mode::Autonomous, Mode::DriverControl] {
                let disable = value == Mode::Disabled;
                let kind = if mode == Some(value) {
                    Button::Selected
                } else if disable {
                    Button::Destructive
                } else {
                    Button::Secondary
                };
                ui.command_button_kind(
                    !history || disable,
                    kind,
                    label(value),
                    command(self.manual(value)),
                );
            }
        });
        ui.row(|ui| {
            ui.weak("Manual");
            if ui.action(true, !self.custom && self.manual_s == 0, "∞") {
                self.custom = false;
                self.manual_s = 0;
            }
            if ui.action(true, !self.custom && self.manual_s == 15, "15 s") {
                self.custom = false;
                self.manual_s = 15;
            }
            if ui.action(true, self.custom, "Custom") {
                self.custom = true;
                if self.manual_s == 0 {
                    self.manual_s = 15;
                }
            }
            if self.custom {
                ui.number(&mut self.manual_s, None, "s");
                if self.manual_s == 0 {
                    self.custom = false;
                }
            }
        });
        if self.edit {
            ui.row(|ui| {
                for (label, seconds) in [
                    ("Ready", &mut self.timing.ready_s),
                    ("Auton", &mut self.timing.autonomous_s),
                    ("Break", &mut self.timing.intermission_s),
                    ("Driver", &mut self.timing.driver_s),
                ] {
                    ui.scope(label, |ui| {
                        ui.row(|ui| {
                            ui.label(label);
                            ui.number(seconds, None, "s");
                        })
                    });
                }
                if ui.button("Reset match") {
                    self.timing = standard;
                }
            });
        }
    }
}

fn label(mode: Mode) -> &'static str {
    match mode {
        Mode::Disabled => "Disabled",
        Mode::Autonomous => "Auton",
        Mode::DriverControl => "Driver",
    }
}

impl Hub {
    pub(super) fn competition_bars(
        &mut self,
        view: u64,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Vec<Div> {
        let game = self
            .model
            .project
            .as_ref()
            .map(|project| project.game)
            .unwrap_or_default();
        let standard = MatchTiming::preset(game, MatchMode::HeadToHead);
        let driver = self.driver_id().is_some();
        let field = &mut self.model.field;
        let targets = field.live_targets(view);
        if targets.is_empty() {
            return Vec::new();
        }
        let sidebar = self.panels.inspector_visible
            && !driver
            && field.visible_inspector_tab() == 0
            && !field.comparing_poses()
            && field.attached().any(|tab| tab.id == view)
            && field
                .active
                .is_some_and(|active| active == view || field.live_targets(active) == targets);
        if sidebar {
            return Vec::new();
        }
        let mut ui = Form::new(("field-control", view), p, &mut self.fields, window, cx);
        field.field_controls(&mut ui, view, standard, false);
        vec![ui
            .finish()
            .flex_none()
            .px_2()
            .py_1()
            .bg(p.panel)
            .border_b_1()
            .border_color(p.border)
            .text_size(ui_px(12.))]
    }
}

impl Workspace {
    pub(super) fn field_controls(
        &mut self,
        ui: &mut Form,
        view: u64,
        standard: MatchTiming,
        sidebar: bool,
    ) {
        let history = self
            .tabs
            .iter()
            .any(|v| v.id == view && v.inspecting_history());
        let p = ui.p;
        for target in self.live_targets(view) {
            let Some(tab) = self.tab_mut(target) else {
                continue;
            };
            let history = history || tab.inspecting_history();
            let (title, detail, mode, controllable, warning) = match &tab.source {
                Source::Simulation(sim) => {
                    let snapshot = sim.status().map(|s| s.competition);
                    let mode = snapshot.map(|s| s.mode());
                    let detail = snapshot.and_then(|s| s.clock).map_or_else(
                        || mode.map(label).unwrap_or("Waiting").to_owned(),
                        clock_label,
                    );
                    (format!("Sim #{}", tab.input), detail, mode, true, false)
                }
                Source::Usb(live) => {
                    let Some((state, port)) = live.field_status().zip(live.active_port()) else {
                        continue;
                    };
                    let port = port.trim_start_matches("/dev/");
                    let brain = state.reported.map(label).unwrap_or("—");
                    let warning = state.uncertain
                        || matches!((state.reported, state.accepted), (Some(a), Some(b)) if a != b);
                    let mut detail = if !state.controller {
                        format!("Brain {brain} · Connect a USB Controller for FC")
                    } else if let Some(mode) = state.pending {
                        format!("Sending {}… · Brain {brain}", label(mode))
                    } else if state.uncertain {
                        format!("Unconfirmed · Brain {brain} · Check Controller")
                    } else if let Some(mode) = state.accepted {
                        format!("Controller {} · Brain {brain}", label(mode))
                    } else {
                        format!("Brain {brain}")
                    };
                    if let Some(clock) = state.clock {
                        detail.push_str(&format!(" · {}", clock_label(clock)));
                    } else if let Some(elapsed) = state
                        .elapsed
                        .filter(|_| state.accepted != Some(Mode::Disabled))
                    {
                        detail.push_str(&format!(
                            " · {}:{:02}",
                            elapsed.as_secs() / 60,
                            elapsed.as_secs() % 60
                        ));
                    }
                    (
                        format!("V5 · {port}"),
                        detail,
                        state.accepted,
                        state.controller,
                        warning,
                    )
                }
                _ => continue,
            };
            let Some(settings) = self.control_settings(target) else {
                continue;
            };
            ui.scope(("fc", target), |ui| {
                let controls = |ui: &mut Form| {
                    if !sidebar {
                        ui.strong(format!("FC · {title}"));
                    }
                    ui.colored_label(if warning { p.yellow } else { p.muted }, detail);
                    if controllable {
                        settings
                            .get_or_insert_with(|| Settings {
                                timing: standard,
                                ..Default::default()
                            })
                            .controls(ui, target, mode, history, standard);
                    }
                    if history {
                        ui.weak("Viewing history · Go live to switch modes");
                    }
                };
                if sidebar {
                    ui.card_section(format!("Field control · {title}"), true, controls);
                } else {
                    ui.row(controls);
                }
            });
        }
    }
}

fn clock_label(clock: ozton_log::competition::MatchClock) -> String {
    let seconds = clock.remaining_ms.unwrap_or_default().div_ceil(1000);
    format!(
        "{} · {}:{:02}",
        clock.stage.name(),
        seconds / 60,
        seconds % 60
    )
}

#[test]
fn manual_modes_use_the_same_schedule_and_always_end_disabled() {
    let mut settings = Settings::default();
    for mode in [Mode::Autonomous, Mode::DriverControl] {
        settings.manual_s = 0;
        assert_eq!(settings.manual(mode), Action::Set(mode));
        for seconds in [1, 15, 320] {
            settings.manual_s = seconds;
            let Action::Run(timing) = settings.manual(mode) else {
                panic!("timer missing")
            };
            let end = u64::from(seconds) * 1000;
            assert_eq!(timing.snapshot(0).mode(), mode);
            assert_eq!(timing.snapshot(end - 1).mode(), mode);
            assert_eq!(timing.snapshot(end).mode(), Mode::Disabled);
            assert_eq!(settings.manual(Mode::Disabled), Action::Set(Mode::Disabled));
        }
    }
}
