use super::*;
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Page {
    #[default]
    Robot,
    Field,
    Behaviors,
    Devices,
    Deploy,
}

impl Page {
    pub(crate) const ALL: [Self; 5] = [
        Self::Robot,
        Self::Field,
        Self::Behaviors,
        Self::Devices,
        Self::Deploy,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Robot => "Robot",
            Self::Field => "Field",
            Self::Behaviors => "Behaviors",
            Self::Devices => "Devices",
            Self::Deploy => "Firmware",
        }
    }

    pub(crate) fn help(self) -> &'static str {
        match self {
            Self::Robot => "Configure robot geometry, hardware devices, and sensor mounts",
            Self::Field => "View and tile live USB, camera, simulation and replay sessions",
            Self::Behaviors => "Build teammate behavior graphs and assign them to routes",
            Self::Devices => "Manage V5 Brains, controllers, HID gamepads, and multi-iPhone sync",
            Self::Deploy => "Build release firmware and upload over USB/controller",
        }
    }
}

impl Model {
    pub(super) fn page_form(&mut self, ui: &mut Form) {
        match self.page {
            Page::Robot => self.robot_ui(ui),
            Page::Behaviors | Page::Deploy | Page::Devices => {}
            Page::Field => self.field_inspector(ui),
        }
    }
}
