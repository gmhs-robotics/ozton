//! The selected event owns its field and clock. A route supplies robot code and a start pose.
use ozton_simulator::{
    competition::{MatchStage, MatchTiming},
    MatchMode,
};

use super::{field_display_name, route_display_name, Form, Sim, SimMode};

impl Sim {
    pub fn match_clock(&self, time_s: f64) -> Option<(MatchStage, u64)> {
        let (stage, ms) = self.practice.active?.stage((time_s * 1000.).round() as u64);
        Some((stage, ms.unwrap_or_default().div_ceil(1000)))
    }

    pub(super) fn select_event(&mut self, format: MatchMode) {
        if format == MatchMode::Practice {
            self.mode = SimMode::Driver;
            return;
        }
        let Some(layout) = self
            .game
            .layouts()
            .iter()
            .find(|l| l.mode == format)
            .or_else(|| {
                self.game
                    .layouts()
                    .iter()
                    .find(|l| skills(format) && skills(l.mode))
            })
        else {
            return;
        };
        self.mode = SimMode::Match;
        self.layout_id = layout.id;
        self.practice.format = format;
        self.practice.timing = MatchTiming::preset(self.game, format);
        // Prefer a registered start on this field. A project with just one routine
        // can run that routine in every format.
        let matches_field = |route: &str| {
            self.route_layouts
                .get(route)
                .copied()
                .unwrap_or_else(|| self.game.for_route(route).id)
                == layout.id
        };
        if !matches_field(&self.route) {
            if let Some(route) = self.available_routes.iter().find(|r| matches_field(r)) {
                self.route = route.clone();
                self.practice.custom = false;
            }
        }
    }

    pub(super) fn setup(&mut self, ui: &mut Form, id: u64, placement: bool) {
        let mut event = if self.mode == SimMode::Match {
            self.practice.format
        } else {
            MatchMode::Practice
        };
        if skills(event) {
            event = MatchMode::DriverSkills;
        }
        ui.segmented(|ui| {
            let layouts = self.game.layouts();
            if layouts.iter().any(|l| l.mode == MatchMode::HeadToHead)
                && ui.seg(&mut event, MatchMode::HeadToHead, "Match")
            {
                self.select_event(event);
            }
            if layouts.iter().any(|l| skills(l.mode))
                && ui.seg(&mut event, MatchMode::DriverSkills, "Skills")
            {
                self.select_event(event);
            }
            if ui.seg(&mut event, MatchMode::Practice, "Practice") {
                self.select_event(event);
            }
        });
        if self.mode == SimMode::Match {
            if skills(self.practice.format) {
                ui.segmented(|ui| {
                    let mut format = self.practice.format;
                    for (value, label) in [
                        (MatchMode::DriverSkills, "Driver"),
                        (MatchMode::CodingSkills, "Autonomous"),
                    ] {
                        if ui.seg(&mut format, value, label) {
                            self.select_event(value);
                        }
                    }
                });
            }
            self.clock_settings(ui);
        } else {
            self.manual_switch(ui, id);
            ui.collapsing(field_display_name(self.layout_id), |ui| {
                for layout in self.game.layouts() {
                    ui.choice(&mut self.layout_id, layout.id, layout.label);
                }
            });
        }
        if self
            .game
            .layouts()
            .iter()
            .any(|l| l.id == self.layout_id && l.mode == MatchMode::HeadToHead)
        {
            ui.weak("Alliance");
            ui.segmented(|ui| {
                ui.seg(&mut self.practice.alliance, None, "Auto");
                ui.seg(&mut self.practice.alliance, Some("red"), "Red");
                ui.seg(&mut self.practice.alliance, Some("blue"), "Blue");
            });
        }
        if self.available_routes.len() > 1 {
            let title = format!("Route   {}", route_display_name(&self.route));
            ui.collapsing(title, |ui| {
                for route in &self.available_routes {
                    if ui.choice(&mut self.route, route.clone(), route_display_name(route)) {
                        self.practice.custom = false;
                    }
                }
            });
        }
        if self.practice.custom {
            if ui.button("Reset start position") {
                self.practice.custom = false;
            }
        } else if placement {
            ui.weak("Drag the robot to set its start.");
        }
    }

    fn clock_settings(&mut self, ui: &mut Form) {
        let standard = MatchTiming::preset(self.game, self.practice.format);
        let t = &mut self.practice.timing;
        let customized = *t != standard;
        let phases = [
            ("Ready", &mut t.ready_s),
            ("Autonomous", &mut t.autonomous_s),
            ("Break", &mut t.intermission_s),
            ("Driver", &mut t.driver_s),
        ];
        for (label, seconds) in &phases {
            if **seconds > 0 {
                crate::theme::inspector_row(
                    ui,
                    label,
                    &format!("{}:{:02}", **seconds / 60, **seconds % 60),
                    true,
                );
            }
        }
        if ui.collapsing("Edit timing", |ui| {
            for (label, seconds) in phases {
                ui.row(|ui| {
                    ui.label(label);
                    ui.number(seconds, Some(0..=3600), "s");
                });
            }
            customized && ui.button("Restore timing")
        }) == Some(true)
        {
            *t = standard;
        }
    }
}

fn skills(mode: MatchMode) -> bool {
    matches!(mode, MatchMode::DriverSkills | MatchMode::CodingSkills)
}
