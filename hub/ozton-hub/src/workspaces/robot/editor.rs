//! Project metadata independent of imported hardware.
use ozton_analysis::project::Project;

use crate::Form;

/// Field layout metadata.
pub fn metadata_ui(ui: &mut Form, p: &mut Project, can_change_game: bool) -> bool {
    let mut changed = false;
    ui.label("Game");
    if ozton_simulator::games::GAMES.len() == 1 {
        ui.weak(p.game.title());
    } else {
        ui.enabled(can_change_game, |ui| {
            ui.row(|ui| {
                for &game in ozton_simulator::games::GAMES {
                    changed |= ui.choice(&mut p.game, game, game.title());
                }
            })
        });
    }
    if changed {
        p.scene.set_game(p.game);
    }
    changed
}

pub(super) fn bounds(ui: &mut Form, bundle: &ozton_robot_model::RobotCadBundle) {
    let geometry = bundle.cad_geometry();
    let [width, depth] = geometry.size();
    ui.strong("Footprint · from CAD");
    let mm = |n: f64| format!("{:.1} mm", n * 1000.);
    ui.readout("Width", mm(width));
    ui.readout("Depth", mm(depth));
    if let Some(h) = geometry.height {
        ui.readout("Height", mm(h.metres()));
    }
    ui.collapsing("Extents from drivetrain origin", |ui| {
        for (label, v) in [
            ("Left", geometry.left),
            ("Right", geometry.right),
            ("Front", geometry.front),
            ("Rear", geometry.rear),
        ] {
            ui.readout(label, mm(v.metres()));
        }
    });
    if let Some(saved) = bundle.hardware.geometry {
        if saved != geometry {
            ui.collapsing("Previous measurements · inactive", |ui| {
                ui.weak("CAD sets the footprint. Tracking retains its surveyed offset.");
                for (label, v) in [
                    ("Left", saved.left),
                    ("Right", saved.right),
                    ("Front", saved.front),
                    ("Rear", saved.rear),
                ] {
                    ui.readout(label, mm(v.metres()));
                }
                if let Some(h) = saved.height {
                    ui.readout("Height", mm(h.metres()));
                }
            });
        }
    }
}
