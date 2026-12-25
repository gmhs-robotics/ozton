use ozton_sim_core::{competition::MatchTiming, MatchMode};

use crate::Form;

pub(super) fn controls(
    game: super::ProjectGame,
    ui: &mut Form,
    mode: Option<MatchMode>,
    t: &mut MatchTiming,
) {
    ui.row(|ui| {
        if matches!(
            mode,
            Some(MatchMode::DriverSkills | MatchMode::CodingSkills)
        ) {
            for (name, mode) in [
                ("Driver skills", MatchMode::DriverSkills),
                ("Coding skills", MatchMode::CodingSkills),
            ] {
                if ui.button(name) {
                    *t = MatchTiming::preset(game, mode);
                }
            }
        } else if ui.button("Standard match") {
            *t = MatchTiming::preset(game, MatchMode::HeadToHead);
        }
    });
    for (label, value) in [
        ("Ready", &mut t.ready_s),
        ("Auton", &mut t.autonomous_s),
        ("Pause", &mut t.intermission_s),
        ("Driver", &mut t.driver_s),
    ] {
        ui.row(|ui| {
            ui.label(label);
            ui.number(value, Some(0..=3600), "s");
        });
    }
}
