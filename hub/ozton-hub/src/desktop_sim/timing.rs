use ozton_sim_core::{competition::MatchTiming, MatchMode};

use crate::Form;

pub(super) fn preset(mode: MatchMode) -> MatchTiming {
    let autonomous_s = match mode {
        MatchMode::DriverSkills => 0,
        MatchMode::CodingSkills => 60,
        _ => return MatchTiming::default(),
    };
    MatchTiming {
        ready_s: 3,
        autonomous_s,
        intermission_s: 0,
        driver_s: 60 - autonomous_s,
    }
}

pub(super) fn controls(ui: &mut Form, mode: Option<MatchMode>, t: &mut MatchTiming) {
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
                    *t = preset(mode);
                }
            }
        } else if ui.button("Standard match") {
            *t = MatchTiming::default();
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
