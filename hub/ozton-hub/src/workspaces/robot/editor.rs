//! Project metadata independent of imported hardware.
use ozton_analysis::project::Project;

use crate::Form;

/// Field layout metadata (independent of `robot.yaml` hardware).
pub fn metadata_ui(ui: &mut Form, p: &mut Project, can_change_game: bool) -> bool {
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

pub fn cad_ui(ui: &mut Form, p: &mut Project) -> bool {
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
    changed
}
