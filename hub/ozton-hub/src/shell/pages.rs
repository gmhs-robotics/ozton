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
