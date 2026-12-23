//! Field and CAD replay joint metadata editor. Hardware description lives in `robot.yaml`
//! and Onshape CAD import lives in `cad/robot.ozcad/` (Robot → Simulation).
use std::path::Path;

use ozton_analysis::project::Project;
use ozton_sim_core::CadModelSpec;

use crate::Form;

mod joints;

#[derive(Default)]
pub struct Editor {
    pub section: usize,
    joints: joints::Editor,
}

fn metres(ui: &mut Form, label: &str, value: &mut f32) -> bool {
    let mut mm = *value * 1000.0;
    let changed = ui.row(|ui| {
        ui.label(label);
        ui.number(&mut mm, None, " mm")
    });
    if changed {
        *value = mm / 1000.0;
    }
    changed
}

impl Editor {
    /// Field layout metadata (independent of `robot.yaml` hardware).
    pub fn metadata_ui(&mut self, ui: &mut Form, p: &mut Project) -> bool {
        let mut changed = metres(ui, "Field width", &mut p.scene.width_m);
        changed |= metres(ui, "Field length", &mut p.scene.length_m);
        changed |= ui.toggle(
            &mut p.scene.override_goals,
            "Override goals and field fixtures",
        );
        changed |= ui.toggle(
            &mut p.scene.initial_objects,
            "Show starting scoring objects",
        );
        changed |= ui.number(&mut p.scene.range_max_age_s, None, " s");
        changed
    }

    /// Onshape CAD bundle summary and replay joint bindings.
    pub fn cad_ui(
        &mut self,
        ui: &mut Form,
        p: &mut Project,
        root: &Path,
        sim_cad: Option<&CadModelSpec>,
    ) -> bool {
        let mut changed = false;
        ui.heading("Robot model");
        if p.cad.is_some() {
            ui.colored_label(
                ui.p.yellow,
                "Legacy standalone GLB setting ignored. Robot CAD is now imported exclusively from Onshape URLs.",
            );
            if ui.button("Clear legacy GLB metadata") {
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
