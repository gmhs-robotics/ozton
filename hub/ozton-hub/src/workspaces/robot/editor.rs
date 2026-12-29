//! Field and CAD replay joint metadata editor.
use std::path::Path;

use ozton_analysis::project::Project;
use ozton_robot_model::CadModelSpec;

use crate::Form;

mod joints;

#[derive(Default)]
pub struct Editor {
    joints: joints::Editor,
}

impl Editor {
    /// Field layout metadata (independent of `robot.yaml` hardware).
    pub fn metadata_ui(&mut self, ui: &mut Form, p: &mut Project, can_change_game: bool) -> bool {
        let mut changed = false;
        ui.strong("Game");
        ui.enabled(can_change_game, |ui| {
            ui.row(|ui| {
                for &game in ozton_simulator::games::GAMES {
                    changed |= ui.choice(&mut p.game, game, game.title());
                }
            })
        });
        if changed {
            p.scene.set_game(p.game);
        }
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
