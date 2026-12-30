//! Component previews become part of the model only after Apply.
use super::{RobotSection, RobotSelection};
use crate::{shell::Page, App};

impl App {
    /// Restore a pending editor before an action that would overwrite or bypass its draft.
    pub(crate) fn require_finished_component(&mut self) -> bool {
        if let Some(id) = self.sim_config.modified_band() {
            self.robot_ui.selection = Some(RobotSelection::RubberBand(id.into()));
            self.robot_ui.set_section(RobotSection::Part);
        } else if self.sim_config.route_modified() {
            self.robot_ui.set_section(RobotSection::Parts);
        } else {
            return false;
        }
        self.page = Page::Robot;
        self.field.inspector_open = Some(true);
        self.fail("Apply or cancel the component edit first.");
        true
    }
}
