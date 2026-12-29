use super::*;

impl Preview {
    pub fn field_diagram(&self, ui: &mut Form) -> Option<[f32; 2]> {
        let [width, height] = self.half;
        let aspect = if width > 0. && height > 0. {
            width / height
        } else {
            1.
        };
        ui.diagram_aspect(&self.top, 272., aspect, vec![], vec![])
    }

    pub fn section(&self, ui: &mut Form) {
        ui.weak("Release · side section · inward →");
        ui.diagram(&self.side, 272., vec![], vec![]);
    }
    pub fn show_item(
        &self,
        game: ozton_simulator::games::ProjectGame,
        ui: &mut Form,
        item: &serde_json::Value,
    ) {
        let Some(node) = game.item_node() else { return };
        if let Err(error) = (node.validate)(item) {
            ui.colored_label(ui.p.danger, error)
        } else {
            self.section(ui)
        }
    }
    pub fn place(&self, ui: &mut Form, sim: &mut Sim) {
        ui.strong(format!("Field · {}", sim.route));
        let [_, _, heading] = sim.start_pose();
        ui.enabled(!sim.locked(), |ui| {
            if let Some([x, y]) = self.field_diagram(ui) {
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
