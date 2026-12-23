use super::*;
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Page {
    #[default]
    Robot,
    Field,
    Runs,
    Analysis,
    Tuning,
    Deploy,
    Settings,
}

impl Page {
    pub(crate) const ALL: [Self; 7] = [
        Self::Robot,
        Self::Field,
        Self::Runs,
        Self::Analysis,
        Self::Tuning,
        Self::Deploy,
        Self::Settings,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Robot => "Robot",
            Self::Field => "Field",
            Self::Runs => "Recordings",
            Self::Analysis => "Diagnostics",
            Self::Tuning => "Tuning",
            Self::Deploy => "Firmware",
            Self::Settings => "Settings",
        }
    }

    pub(crate) fn help(self) -> &'static str {
        match self {
            Self::Robot => "Configure robot geometry, hardware devices, and sensor mounts",
            Self::Field => "View and tile live USB, camera, simulation and replay sessions",
            Self::Runs => "Browse, import, and delete recorded runs",
            Self::Analysis => "Review and compare recorded evidence",
            Self::Tuning => "Fit calibration, response, and coast-stopping parameters",
            Self::Deploy => "Build release firmware and upload over USB/controller",
            Self::Settings => "Change appearance and view agent MCP connection details",
        }
    }
}

impl Model {
    pub(super) fn page_form(&mut self, ui: &mut Form) {
        match self.page {
            Page::Robot => self.robot_ui(ui),
            Page::Deploy => {
                let blocked = self.build_blocked();
                if self
                    .deployment
                    .ui(ui, blocked, self.field.usb_active() || self.terminal.busy())
                {
                    self.start_build();
                }
                self.firmware_pipeline(ui);
            }
            Page::Runs => self.runs_ui(ui),
            Page::Analysis => self.analysis_ui(ui),
            Page::Tuning => {
                let recording = self.field.recording();
                let session = recording
                    .and_then(|(run, index)| run.sessions.get(index))
                    .map(std::sync::Arc::as_ref);
                let loaded_log = recording.map(|(run, _)| run.path.as_path());
                let root = self.manifest.as_deref().and_then(|path| path.parent());
                if let Some(params) = self.tuning.ui(ui, session, root, loaded_log) {
                    if let Some(r) = root {
                        self.sim_config.reload(r);
                    }
                    #[cfg(unix)]
                    for sim in self.field.sims() {
                        sim.load_params(params);
                    }
                }
            }

            Page::Settings => self.settings_ui(ui),
            Page::Field => self.field_inspector(ui),
        }
    }
}
