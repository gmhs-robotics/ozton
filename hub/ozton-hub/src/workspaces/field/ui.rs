mod layout {
    //! Session tiling and comparison commands.
    use super::super::{SplitMode, Workspace};

    impl Workspace {
        pub(crate) fn is_tiled(&self) -> bool {
            self.tiled
        }

        pub(crate) fn toggle_tiling(&mut self) {
            let tiled = !self.tiled;
            self.set_split(None, SplitMode::Single);
            self.tiled = tiled;
        }

        pub(crate) fn is_pinned(&self, id: u64) -> bool {
            self.tabs.iter().any(|tab| tab.id == id && tab.pinned)
        }

        pub(crate) fn toggle_pin(&mut self, id: u64) {
            if let Some(tab) = self.tab_mut(id) {
                tab.pinned = !tab.pinned;
            }
        }

        pub(crate) fn open_comparison(&mut self) {
            self.inspector_open = Some(true);
            self.comparison.open = true;
        }

        pub(crate) fn comparing_poses(&self) -> bool {
            self.comparison.open
        }

        pub(crate) fn select_inspector(&mut self, index: usize) {
            self.comparison.open = false;
            self.inspector_open = Some(true);
            self.inspector_tab = index;
        }
    }
}
mod panes;
mod referee {
    use ozton_simulator::MatchMode;

    use super::super::{Data, Tab};
    use crate::Form;

    impl Tab {
        pub(super) fn game_section(&self, ui: &mut Form) {
            let Some(Data::Telemetry(data)) = &self.data else {
                return;
            };
            let Some(score) = data.score(&self.replay) else {
                return;
            };
            let report = &score.referee;
            if report.manual.is_empty() {
                return;
            }

            ui.section(
                "Game referee",
                !matches!(self.source, super::super::Source::Simulation(_)),
                |ui| {
                    ui.weak(format!(
                        "{} · {}",
                        report.manual,
                        if report.provisional {
                            "Provisional"
                        } else {
                            "Final"
                        }
                    ));
                    let points = match score.mode {
                        MatchMode::CodingSkills | MatchMode::DriverSkills => {
                            format!("Skills {}", score.skills_score)
                        }
                        _ => format!("Red {} · Blue {}", score.red_score, score.blue_score),
                    };
                    ui.strong(points);
                    if let Some(detail) = score.referee_score_detail() {
                        ui.label(detail);
                    }
                    for (index, finding) in
                        report.findings.iter().enumerate().filter(|(_, finding)| {
                            !ozton_simulator::field::judging::is_inspection_rule(&finding.rule)
                        })
                    {
                        ui.finding_link(self.id, &report.manual, finding, index);
                        ui.weak(format!("{:.2} s", finding.time_s));
                        ui.label(&finding.message);
                    }
                },
            );
        }
    }
}
mod source_controls {
    use super::super::Source;
    use crate::{shell::commands::Command, App, Form};

    impl App {
        pub(in crate::workspaces::field) fn source_controls(&mut self, ui: &mut Form, id: u64) {
            let root = self.root().map(std::path::Path::to_path_buf);
            let blocked = self.deployment.busy() || self.terminal.busy();
            let sim_blocked = blocked || self.sim_building();
            let occupied = self.field.occupied_ports(id);
            let mut sim_error = None;
            if matches!(self.field.tab_mut(id).map(|t|&t.source),Some(Source::Usb(live)) if !live.active())
            {
                for owner in &self.field.tabs {
                    if let Source::Usb(live) = &owner.source {
                        if let Some(port) = live.active_port() {
                            if owner.can_duplicate() && !owner.detached && !owner.background {
                                ui.command_button(
                                    true,
                                    false,
                                    format!("New view of {port}"),
                                    Command::DuplicateTab(owner.id),
                                );
                            } else {
                                ui.weak(format!("{port} is in use"));
                            }
                        }
                    }
                }
            }
            let Some(tab) = self.field.tab_mut(id) else {
                return;
            };
            if tab.inspecting_history() {
                ui.weak("Viewing history. Return to live to control this input.");
                ui.command_button(
                    true,
                    false,
                    "Go live",
                    Command::Replay(id, crate::shell::commands::ReplayCommand::GoLive),
                );
                return;
            }
            let has_route_history = tab.has_route_history();
            ui.scope(id, |ui| {
                if let Source::Simulation(sim) = &mut tab.source {
                    sim.toolbar(ui, id, root.as_deref(), sim_blocked, &mut tab.replay);
                    sim_error = sim.take_pending_error();
                } else {
                    ui.row(|ui| match &mut tab.source {
                        Source::Usb(live) => {
                            live.ensure_scanned();
                            live.toolbar(ui, id, blocked, &occupied);
                            if live.stopping() {
                                ui.label("Disconnecting…");
                            }
                        }
                        Source::Replay { run, index, .. } => {
                            if run.sessions.len() > 1 && run.sessions[0].input.is_none() {
                                ui.menu(format!("Session {}", *index + 1), |ui| {
                                    for i in 0..run.sessions.len() {
                                        ui.command_button(
                                            true,
                                            i == *index,
                                            format!("Session {}", i + 1),
                                            Command::SelectRecordingSession(id, i),
                                        );
                                    }
                                });
                            }
                            ui.menu("Recording", |ui| {
                                for (label, _, command) in
                                    crate::shell::context_menus::recording_actions(&run.path)
                                {
                                    ui.command_button(true, false, label, command);
                                }
                                if has_route_history {
                                    ui.command_button(
                                        true,
                                        false,
                                        "Render MP4 in Blender…",
                                        Command::ExportBlender(Some(id)),
                                    );
                                }
                            });
                        }
                        Source::Shared { .. } | Source::Camera(_) | Source::Simulation(_) => {}
                    });
                }
            });
            if let Some(err) = sim_error {
                self.fail(err);
            }
        }
    }
}
use super::{Source, Workspace, BEHAVIOR_PROFILES_TAB, SIM_SETTINGS_TAB};
use crate::{shell::Page, App, Form};

impl App {
    pub(crate) fn field_inspector(&mut self, ui: &mut Form) {
        if self.field.draft.is_some() && !self.field.choosing_field() {
            let root = self.root().map(std::path::Path::to_owned);
            let occupied = self.field.occupied_ports(0);
            let blocked = self.terminal.busy() || self.deployment.busy() || self.sim_building();
            let mut commit = false;
            let mut cancel = false;
            let layout = self.field.draft_layout();
            ui.stack(|ui| {
                match self.field.draft.as_mut() {
                    Some(Source::Usb(live)) => {
                        ui.heading("Add USB source");
                        live.toolbar(ui, 0, blocked, &occupied);
                    }
                    Some(Source::Simulation(sim)) => {
                        ui.heading("Add simulation");
                        sim.set_field_layout(layout);
                        sim.configure_source(ui, root.as_deref(), blocked);
                        commit = ui.enabled(!sim.locked(), |ui| ui.primary("Add simulation"));
                    }
                    _ => {}
                }
                cancel = ui.button("Cancel");
            });
            if cancel {
                self.field.draft = None;
            } else if commit {
                if let Err(error) = self.field.commit_draft() {
                    self.fail(error);
                }
            }
            return;
        }
        if self.field.comparison.open {
            if let Some((id, time)) = self.field.comparison.ui(ui, &self.field.tabs) {
                self.field.focus(id);
                if let Some(tab) = self.field.tab_mut(id) {
                    if tab.has_route_history() {
                        tab.replay.seek(time);
                    }
                }
            }
            return;
        }
        let inspector_tab = self.field.visible_inspector_tab();
        let Some(id) = self.field.active else {
            if inspector_tab == 3 {
                self.run_comparison_ui(ui);
            } else {
                ui.stack(|ui| {
                    ui.weak("Select a source to see its controls here.");
                });
            }
            return;
        };

        ui.scope((id, inspector_tab), |ui| match inspector_tab {
            // 0: Control & Pose
            0 => {
                self.session_controls(ui, id);
                let game = self
                    .project
                    .as_ref()
                    .map(|project| project.game)
                    .unwrap_or_default();
                let timing = ozton_simulator::competition::MatchTiming::preset(
                    game,
                    ozton_simulator::MatchMode::HeadToHead,
                );
                self.field.field_controls(ui, id, timing, true);
                if let Some(tab) = self.field.tab_mut(id) {
                    if !matches!(tab.source, Source::Simulation(_)) {
                        tab.summary_inspector(ui);
                    }
                    tab.game_section(ui);
                    if matches!(tab.source, Source::Simulation(_)) {
                        tab.control_section(ui);
                    }
                }
            }
            // 1: Display
            1 => {
                if let Some(tab) = self.field.tab_mut(id) {
                    tab.display_section(ui);
                }
            }
            // 2: Telemetry & Motion
            2 => {
                if let Some(tab) = self.field.tab_mut(id) {
                    if matches!(tab.source, Source::Simulation(_)) {
                        tab.summary_inspector(ui);
                    }
                    tab.telemetry_section(ui);
                }
            }
            SIM_SETTINGS_TAB | BEHAVIOR_PROFILES_TAB => {
                let root = self.root().map(std::path::Path::to_path_buf);
                if let Some(tab) = self.field.tab_mut(id) {
                    if let Source::Simulation(sim) = &mut tab.source {
                        if inspector_tab == SIM_SETTINGS_TAB {
                            sim.simulation_settings(ui, id, root.as_deref());
                        } else {
                            sim.behavior_profiles(ui, id, root.as_deref(), &mut self.behaviors);
                        }
                    }
                }
                if std::mem::take(&mut self.behaviors.open_requested) {
                    self.page = Page::Behaviors;
                }
            }
            // 3: Events, Logs & Diagnostics
            _ => {
                self.run_comparison_ui(ui);
                if let Some(tab) = self.field.tab_mut(id) {
                    tab.logs_section(ui);
                }
                self.replay_diagnostics(ui, id);
            }
        });
    }

    /// The selected Field session owns input, including when its view is detached.
    pub(crate) fn controller_target(&self) -> Option<u64> {
        let id = self.field.input_target()?;
        (self.page == Page::Field
            && self
                .field
                .tabs
                .iter()
                .any(|tab| tab.id == id && matches!(tab.source, Source::Simulation(_))))
        .then_some(id)
    }

    pub(crate) fn update_sim_input(&mut self, ctx: &crate::shell::Input) {
        let active = self
            .controller_target()
            .filter(|_| !self.modal_open() && !self.v5.popover_open);
        for tab in &mut self.field.tabs {
            if let Source::Simulation(sim) = &mut tab.source {
                sim.poll_driver_input(
                    ctx,
                    Some(tab.id) == active && tab.replay.follow_live,
                    &self.gamepads,
                );
            }
        }
    }
}

impl Workspace {
    pub(crate) fn input_target(&self) -> Option<u64> {
        self.detached_controller.or(self.active)
    }

    /// Devices can route controllers to a detached simulation without replacing a main tab.
    pub(crate) fn select_simulation(&mut self, id: u64) {
        if self
            .tabs
            .iter()
            .any(|tab| tab.id == id && tab.detached && matches!(tab.source, Source::Simulation(_)))
        {
            self.detached_controller = Some(id);
        } else {
            self.focus(id);
        }
    }
}
