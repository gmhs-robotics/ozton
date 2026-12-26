mod companion_menu;
mod layout;
mod panes;
mod referee;
mod source_controls;
use super::{Source, SplitMode, Workspace};
use crate::{App, Form, Page};

impl App {
    pub(crate) fn field_inspector(&mut self, ui: &mut Form) {
        if self.field.comparison.open {
            if let Some((id, time)) = self.field.comparison.ui(ui, &self.field.tabs) {
                self.field.focus(id);
                if let Some(tab) = self.field.tab_mut(id) {
                    if matches!(tab.source, Source::Replay { .. }) {
                        tab.replay.seek(time);
                    }
                }
            }
            return;
        }
        let inspector_tab = self.field.inspector_tab;
        let Some(id) = self.field.active else {
            if inspector_tab == 3 {
                self.run_comparison_ui(ui);
            } else {
                ui.panel(|ui| {
                    ui.weak("Open a recording or start a simulation from Sources.");
                });
            }
            return;
        };

        ui.scope((id, inspector_tab), |ui| match inspector_tab {
            // 0: Control & Pose
            0 => {
                self.source_controls(ui, id);
                if let Some(tab) = self.field.tab_mut(id) {
                    if !matches!(tab.source, Source::Simulation(_)) {
                        tab.summary_inspector(ui);
                    }
                    tab.game_section(ui);
                    tab.control_section(ui);
                }
            }
            // 1: Display & Overlays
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
        let id = self.field.active?;
        (self.page == Page::Field
            && self
                .field
                .tabs
                .iter()
                .any(|tab| tab.id == id && matches!(tab.source, Source::Simulation(_))))
        .then_some(id)
    }

    pub(crate) fn update_sim_input(&mut self, ctx: &crate::desktop_shell::Keys) {
        let active = self
            .controller_target()
            .filter(|_| !self.modal_open() && !self.v5.popover_open);
        if self.project.is_some()
            || self.v5.popover_open
            || self
                .field
                .tabs
                .iter()
                .any(|tab| matches!(tab.source, Source::Simulation(_)))
        {
            self.gamepads.poll();
        }
        for tab in &mut self.field.tabs {
            if let Source::Simulation(sim) = &mut tab.source {
                sim.poll_driver_input(ctx, Some(tab.id) == active, &self.gamepads);
            }
        }
    }
}

impl Workspace {
    pub(crate) fn visible(&self) -> Vec<u64> {
        self.tabs
            .iter()
            .filter(|t| {
                !t.detached
                    && (Some(t.id) == self.active
                        || match self.split_mode {
                            SplitMode::Single => self.tiled && t.pinned,
                            _ => Some(t.id) == self.secondary,
                        })
            })
            .map(|t| t.id)
            .collect()
    }
}
