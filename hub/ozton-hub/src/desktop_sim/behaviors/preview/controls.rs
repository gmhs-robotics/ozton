use super::*;

impl Preview {
    pub fn section(&self, ui: &mut Form) {
        ui.weak("Raised loader · side section · inward →");
        ui.diagram(&self.side, 272., vec![], vec![]);
    }
    pub fn show_stack(&self, ui: &mut Form, item: &serde_json::Value) {
        if item.get("pin").is_none_or(|p| p.is_null()) && item["cup"] != true {
            ui.colored_label(ui.p.danger, "Choose a pin or a cup.")
        } else {
            self.section(ui)
        }
    }
    pub fn place(&self, ui: &mut Form, sim: &mut Sim) {
        ui.strong(format!("Field · {}", sim.route));
        let [_, _, heading] = sim.start_pose();
        ui.enabled(!sim.locked(), |ui| {
            if let Some([x, y]) = ui.diagram(&self.top, 272., vec![], vec![]) {
                let [w, h] = self.half;
                sim.set_start_pose(
                    ((2. * x - 1.) * w) as f64,
                    ((1. - 2. * y) * h) as f64,
                    heading,
                );
            }
            ui.row(|ui| {
                if ui.button("↶ 15°") {
                    let [x, y, h] = sim.start_pose();
                    sim.set_start_pose(x, y, h + 15_f64.to_radians());
                }
                if ui.button("↷ 15°") {
                    let [x, y, h] = sim.start_pose();
                    sim.set_start_pose(x, y, h - 15_f64.to_radians());
                }
            });
        });
        ui.weak(if sim.locked() {
            "Start locked during a run."
        } else {
            "Drag to move the robot in the active simulation."
        })
    }
}
