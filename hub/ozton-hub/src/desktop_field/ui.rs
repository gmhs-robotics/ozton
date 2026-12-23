mod companion_menu;
mod layout;
mod panes;
mod source_controls;
use super::{Data, Source, SplitMode, Workspace};
use crate::{App, Form, Page};

impl App {
    pub(crate) fn field_inspector(&mut self, ui: &mut Form) {
        self.run_comparison_ui(ui);
        if self.field.comparison.open {
            if let Some((id, time)) = self.field.comparison.ui(ui, &self.field.tabs) {
                self.field.focus(id);
                if let Some(tab) = self.field.tab_mut(id) {
                    tab.replay.seek(time);
                }
            }
            return;
        }
        if let Some(id) = self.field.active {
            ui.scope(id, |ui| {
                // 1. Primary actions, competition mode & start position FIRST
                self.source_controls(ui, id);
                self.replay_diagnostics(ui, id);
                if let Some(tab) = self.field.tab_mut(id) {
                    // 2. Compact 3-column pose summary
                    tab.summary_inspector(ui);
                    // 3. Driving hint, battery & details (collapsed)
                    match &mut tab.source {
                        Source::Camera(view) => {
                            view.controls(ui);
                            if ui.button(view.follow_label()) {
                                view.toggle_follow(&mut tab.replay);
                            }
                        }
                        _ => tab.display_card(ui),
                    }
                    tab.properties(ui);
                    if let Some(Data::Telemetry(data)) = &tab.data {
                        if let Some(s) = &data.session {
                            tab.replay.initialize_channels(s);
                            if tab.replay.show_plots {
                                tab.replay.plots(ui, s);
                            }
                        }
                    }
                }
            });
        }
    }
    pub(crate) fn confirm_session_close(&mut self, ui: &mut Form) {
        if let Some(id) = self.field.pending_close {
            ui.heading("Stop this active session?");
            if ui.button("Keep running") {
                self.field.pending_close = None;
            }
            if ui.button("Stop and close") {
                self.field.pending_close = None;
                self.field.close(id);
            }
        }
    }
    pub(crate) fn update_sim_input(&mut self, ctx: &crate::desktop_shell::Keys) {
        let active = (self.page == Page::Field && !self.modal_open())
            .then_some(self.field.active)
            .flatten();
        for tab in &mut self.field.tabs {
            if let Source::Simulation(sim) = &mut tab.source {
                sim.poll_driver_input(ctx, Some(tab.id) == active);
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
