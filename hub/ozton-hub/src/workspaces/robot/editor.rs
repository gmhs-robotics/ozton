//! Project metadata independent of imported hardware.
use ozton_analysis::project::Project;

use crate::Form;

/// Field layout metadata (independent of `robot.yaml` hardware).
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
    ui.separator();
    ui.strong("Field display");
    ui.row(|ui| {
        ui.label("Range ray lifetime");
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
