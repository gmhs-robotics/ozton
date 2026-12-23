use crate::{App, Form};
impl App {
    pub(super) fn firmware_pipeline(&mut self, ui: &mut Form) {
        if self.deployment.busy() {
            return;
        }
        ui.menu("Build and transfer", |ui| {
            let blocked = self.pipeline_blocked();
            if let Some(reason) = blocked {
                ui.weak(reason);
            }
            ui.weak(self.upload_tooltip());
            if ui.enabled_action(blocked.is_none(), "Build and upload") {
                self.start_upload();
            }
            ui.weak(self.run_tooltip());
            if ui.enabled_action(blocked.is_none(), "Build, upload, and run") {
                self.start_run();
            }
        });
    }
}
