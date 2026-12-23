//! Field and CAD replay joint metadata editor.
use std::path::Path;

use ozton_analysis::project::Project;
use ozton_sim_core::CadModelSpec;

use crate::{desktop_shell::form::units::LengthUnit, Form};

mod joints;

#[derive(Default)]
pub struct Editor {
    joints: joints::Editor,
}

impl Editor {
    /// Field layout metadata (independent of `robot.yaml` hardware).
    pub fn metadata_ui(&mut self, ui: &mut Form, p: &mut Project) -> bool {
        let mut changed = false;
        let mut w = f64::from(p.scene.width_m);
        if ui.quantity_unit("Field width", &mut w, LengthUnit::Ft, Some(0.5..=20.0)) {
            p.scene.width_m = w as f32;
            changed = true;
        }
        let mut l = f64::from(p.scene.length_m);
        if ui.quantity_unit("Field length", &mut l, LengthUnit::Ft, Some(0.5..=20.0)) {
            p.scene.length_m = l as f32;
            changed = true;
        }
        changed |= ui.toggle(
            &mut p.scene.override_goals,
            "Override goals and field fixtures",
        );
        changed |= ui.toggle(
            &mut p.scene.initial_objects,
            "Show starting scoring objects",
        );
        ui.row(|ui| {
            ui.weak("Range max age");
            changed |= ui.number(&mut p.scene.range_max_age_s, Some(0.01..=10.0), "s");
        });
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
        if p.cad.is_some() {
            ui.colored_label(
                ui.p.yellow,
                "Legacy standalone GLB setting ignored. Robot CAD is imported from Onshape URLs.",
            );
            if ui.button("Clear legacy GLB metadata") {
                p.cad = None;
                changed = true;
            }
        }
        if let Some(sim) = sim_cad {
            changed |= self.joints.ui(
                ui,
                &root.join(&sim.glb_path),
                &mut p.simulation_replay_joints,
                true,
            );
        }
        changed
    }
}
