//! Field and CAD replay joint metadata editor. Hardware description lives in `robot.yaml`
//! and Onshape CAD import lives in `cad/robot.ozcad/` (Robot → Simulation).
use std::path::Path;

use eframe::egui as eg;
use ozton_analysis::project::Project;
use ozton_sim_core::CadModelSpec;

mod joints;

#[derive(Default)]
pub struct Editor {
    pub section: usize,
    joints: joints::Editor,
}

fn metres(ui: &mut eg::Ui, label: &str, value: &mut f32) -> bool {
    let mut mm = *value * 1000.0;
    let changed = ui
        .horizontal(|ui| {
            ui.label(label);
            ui.add(
                eg::DragValue::new(&mut mm)
                    .speed(0.5)
                    .suffix(" mm")
                    .fixed_decimals(2),
            )
            .changed()
        })
        .inner;
    if changed {
        *value = mm / 1000.0;
    }
    changed
}

impl Editor {
    /// Field layout metadata (independent of `robot.yaml` hardware).
    pub fn metadata_ui(&mut self, ui: &mut eg::Ui, p: &mut Project) -> bool {
        let mut changed = metres(ui, "Field width", &mut p.scene.width_m);
        changed |= metres(ui, "Field length", &mut p.scene.length_m);
        changed |= ui
            .checkbox(
                &mut p.scene.override_goals,
                "Override goals and field fixtures",
            )
            .changed();
        changed |= ui
            .checkbox(
                &mut p.scene.initial_objects,
                "Show starting scoring objects",
            )
            .changed();
        changed |= ui
            .add(
                eg::DragValue::new(&mut p.scene.range_max_age_s)
                    .speed(0.01)
                    .prefix("Maximum range age ")
                    .suffix(" s"),
            )
            .changed();
        changed
    }

    /// Onshape CAD bundle summary and replay joint bindings.
    pub fn cad_ui(
        &mut self,
        ui: &mut eg::Ui,
        p: &mut Project,
        root: &Path,
        sim_cad: Option<&CadModelSpec>,
    ) -> bool {
        let mut changed = false;
        ui.heading("Robot model");
        if p.cad.is_some() {
            ui.colored_label(
                crate::theme::Palette::from_ui(ui).yellow,
                "Legacy standalone GLB setting ignored. Robot CAD is now imported exclusively from Onshape URLs.",
            );
            if ui.button("Clear legacy GLB metadata").clicked() {
                p.cad = None;
                changed = true;
            }
        }
        if let Some(sim) = sim_cad {
            ui.label(format!(
                "Using Onshape CAD bundle · {}",
                sim.glb_path.display()
            ));
            changed |= self.joints.ui(
                ui,
                &root.join(&sim.glb_path),
                &mut p.simulation_replay_joints,
                true,
            );
        } else {
            ui.label("No Onshape CAD bundle loaded. Import an Onshape assembly URL in the Simulation tab.");
        }
        changed
    }
}
