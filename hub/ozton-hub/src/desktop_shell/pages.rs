use super::*;
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Page {
    #[default]
    Robot,
    Field,
    Runs,
    Analysis,
    Deploy,
    Settings,
}

impl Page {
    pub(crate) const ALL: [Self; 6] = [
        Self::Robot,
        Self::Field,
        Self::Runs,
        Self::Analysis,
        Self::Deploy,
        Self::Settings,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Robot => "Robot",
            Self::Field => "Field",
            Self::Runs => "Recordings",
            Self::Analysis => "Diagnostics",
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
            Page::Settings => self.settings_ui(ui),
            Page::Field => self.field_inspector(ui),
        }
    }
}
