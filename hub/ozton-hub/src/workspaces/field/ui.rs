mod layout;
mod panes;
mod referee;
mod source_controls;
use super::{Source, Workspace, BEHAVIOR_PROFILES_TAB, SIM_SETTINGS_TAB};
use crate::{shell::Page, App, Form};

impl App {
    pub(crate) fn field_inspector(&mut self, ui: &mut Form) {
        if self.field.draft.is_some() {
            let root = self.root().map(std::path::Path::to_owned);
            let occupied = self.field.occupied_ports(0);
            let blocked = self.terminal.busy() || self.deployment.busy() || self.sim_building();
            let mut commit = false;
            let mut cancel = false;
            ui.panel(|ui| {
                match self.field.draft.as_mut() {
                    Some(Source::Usb(live)) => {
                        ui.heading("Add USB source");
                        live.toolbar(ui, 0, blocked, &occupied);
                    }
                    Some(Source::Simulation(sim)) => {
                        ui.heading("Add simulation");
                        use crate::scene::FieldLayout;
                        ui.select(
                            "Session field",
                            &mut self.field.draft_layout,
                            [FieldLayout::Empty, FieldLayout::Skills, FieldLayout::Match]
                                .map(|choice| (choice, choice.label().to_owned())),
                        );
                        sim.set_field_layout(self.field.draft_layout);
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
                ui.panel(|ui| {
                    ui.weak("Add a source to inspect this session.");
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
                self.source_controls(ui, id);
                if let Some(tab) = self.field.tab_mut(id) {
                    if !matches!(tab.source, Source::Simulation(_)) {
                        tab.summary_inspector(ui);
                    }
                    tab.game_section(ui);
                    tab.control_section(ui);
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
