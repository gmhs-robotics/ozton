//! V5RC Override, game manual v2.2 (December 3, 2026).
pub(crate) mod cad;
pub mod controls;
mod field_controls {
    use serde::{Deserialize, Serialize};
    use serde_json::Value;

    use super::loaders::{Lift, Loader, Status};
    use crate::{
        catalog::loader,
        override_game::LoaderId,
        simulation::games::{FieldControl, GameUi},
    };

    #[derive(Deserialize, Serialize)]
    #[serde(default)]
    struct Settings {
        buttons: bool,
        height: bool,
    }

    impl Default for Settings {
        fn default() -> Self {
            Self {
                buttons: true,
                height: true,
            }
        }
    }

    pub(super) fn settings(ui: &mut dyn GameUi, value: &mut Value) {
        ui.section("Field display", false, &mut |ui| {
            let mut options = Settings::deserialize(&*value).unwrap_or_default();
            let mut changed = ui.toggle(&mut options.buttons, "Loader buttons");
            if options.buttons {
                changed |= ui.toggle(&mut options.height, "Measured height");
            }
            if changed {
                *value = serde_json::json!(options);
            }
        });
    }

    pub fn loader_buttons_enabled(settings: &Value) -> bool {
        Settings::deserialize(settings).unwrap_or_default().buttons
    }

    pub(super) fn buttons(state: &Value, settings: &Value) -> Vec<FieldControl> {
        let options = Settings::deserialize(settings).unwrap_or_default();
        if !options.buttons {
            return Vec::new();
        }
        let Some(status) = state
            .get("loaders")
            .and_then(|v| Status::deserialize(v).ok())
        else {
            return Vec::new();
        };
        let Some(c) = &status.controls else {
            return Vec::new();
        };
        let stations = if c.west {
            [LoaderId::WestNorth, LoaderId::WestSouth]
        } else {
            [LoaderId::EastNorth, LoaderId::EastSouth]
        };
        [Loader::North, Loader::South]
            .into_iter()
            .zip(stations)
            .filter_map(|(end, station)| {
                let [x, y] = station.center_m();
                let height = status.height(!c.west, end == Loader::North);
                let plan = status.toggle(end).ok()?;
                let action = if plan.lift == Some(Lift::Down) {
                    "Lower"
                } else {
                    "Raise"
                };
                let mm = height.max(0.) * 1000.;
                Some(FieldControl {
                    id: station.zone_id(),
                    point_m: [x, y, loader::TOP + height],
                    label: format!(
                        "{action} {}",
                        match end {
                            Loader::North => "north",
                            Loader::South => "south",
                        }
                    ),
                    readout: options.height.then(|| format!("{mm:.0} mm")),
                    hint:
                        "Choose Restore auto lift in the Override panel to resume automatic motion."
                            .into(),
                    payload: serde_json::json!(plan).to_string(),
                })
            })
            .collect()
    }
}
mod geometry;
pub(crate) mod inspection {
    //! Inspection of modeled geometry and the declared mechanical graph.

    use crate::{override_game::rules::Rules, simulation::field::judging::*};

    pub(super) const START: f64 = Rules::STARTING_SPAN_M;
    // A span beyond the square's diagonal cannot fit at any yaw. In the
    // intermediate range a rotated sizing box may fit, so request inspection.
    pub(super) fn horizontal(span: f64, limit: f64, excess: Decision) -> Decision {
        if span > limit * std::f64::consts::SQRT_2 + 1e-9 {
            excess
        } else if span > limit + 1e-9 {
            Decision::Review
        } else {
            Decision::Pass
        }
    }
    pub(crate) fn inspect(robot: Inspection) -> Vec<Finding> {
        use Decision::*;
        let mut findings = Vec::new();
        let Inspection {
            bounds,
            total_w: total,
            drive_w: base,
            raised_w: raised,
            incomplete,
        } = robot;
        let mut record = |rule: &str, decision, message: String| {
            findings.push(Finding {
                mark: bounds.and_then(|bounds| {
                    if rule == "R3" {
                        return Some(Mark::sizing(bounds, [START; 3]).labeled("Starting size"));
                    }
                    let label = match (rule, decision) {
                        ("R10", Fail | Review) => "Declared motor power",
                        ("R11", Fail | Review) => "Drivetrain motor power",
                        _ => return None,
                    };
                    Some(Mark::contact(bounds.top()).labeled(label))
                }),
                rule: rule.into(),
                decision,
                message,
                time_s: 0.,
                phase: Phase::Disabled,
            });
        };
        if let Some(Envelope {
            span_m: [x, y, z], ..
        }) = bounds
        {
            record(
                "R3",
                if z > START + 1e-9 {
                    Fail
                } else {
                    horizontal(x.max(y), START, Fail)
                },
                format!(
                    "Modeled size {:.1} × {:.1} × {:.1} mm ({:.1} mm limit)",
                    x * 1000.,
                    y * 1000.,
                    z * 1000.,
                    START * 1000.,
                ),
            );
        } else {
            record("R3", Review, "No solid robot geometry".into());
        }

        let total_limit = Rules::TOTAL_MOTOR_LIMIT_W;
        let drivetrain_limit = Rules::DRIVETRAIN_MOTOR_LIMIT_W;
        record(
            "R10",
            if total > total_limit {
                Fail
            } else if total == 0. {
                Review
            } else {
                Pass
            },
            format!("Declared motors {total} W / {total_limit} W"),
        );
        record(
            "R11",
            if base > drivetrain_limit {
                Fail
            } else if incomplete || base == 0. || base + raised > drivetrain_limit {
                Review
            } else {
                Pass
            },
            format!(
                "Floor wheel motors {base} W / {drivetrain_limit} W. Raised wheel motors {raised} W. Verify deployable and shared drives."
            ),
        );
        record(
            "R2",
            Review,
            "Verify parts, wiring, battery, plates, safety and legal configurations in person."
                .into(),
        );
        findings
    }
}
mod items;
mod layout;
pub mod loaders;
mod observations {
    //! Translate physical measurements into game state for scoring and replay.
    use rapier3d_f64::prelude::{RigidBody, Vector};

    use super::*;
    use crate::simulation::ToggleSpec;

    impl ToggleSpec {
        pub fn state(&self) -> DynamicToggleState {
            DynamicToggleState {
                id: self.id.clone(),
                quadrant: self.quadrant.clone(),
                state: self.initial_state,
                angle_rad: self.initial_state.angle(),
                angular_speed_radps: 0.,
                axle_offset_m: [0.; 3],
                axle_speed_mps: 0.,
                touched_by_robot: false,
            }
        }
    }
    impl DynamicToggleState {
        pub fn update(&mut self, spec: &ToggleSpec, rb: &RigidBody) {
            let axis = Vector::from(spec.hinge_axis).normalize_or(Vector::X);
            let angle = ozton_rigid_body::hinge_angle(rb.position().rotation, axis);
            let angle = angle.sin().atan2(angle.cos());
            self.angle_rad = angle;
            self.angular_speed_radps = rb.angvel().dot(axis);
            let center = Vector::from(spec.center_m);
            self.axle_offset_m = (rb.translation() - center).to_array();
            self.axle_speed_mps = rb.linvel().length();
            self.state = ToggleState::nearest(angle);
        }
    }
    impl DynamicPieceState {
        pub fn update(&mut self, rb: &RigidBody) {
            let pos = rb.position();
            let lv = rb.linvel();
            let av = rb.angvel();
            self.pos_m = [pos.translation.x, pos.translation.y, pos.translation.z];
            self.quat_xyzw = pos.rotation.to_array();
            self.vel_mps = [lv.x, lv.y, lv.z];
            self.angvel_radps = [av.x, av.y, av.z];
            let disp =
                (self.pos_m[0] - self.init_pos_m[0]).hypot(self.pos_m[1] - self.init_pos_m[1]);
            self.moved = !self.static_body && disp > 0.015;
            self.captured_by = None;
        }
    }
}
mod pieces;
mod placements {
    //! Change detection for calls that require attribution by a referee.
    use super::{referee::Judge, *};
    use crate::simulation::field::judging::*;

    impl Judge {
        pub(super) fn placements(&mut self, f: &Frame) {
            // Sample stack changes at 50 Hz. They are review evidence only.
            if f.time_s < self.next_check {
                return;
            }
            self.next_check = f.time_s + 0.02;
            let skills = is_skills(f.field.mode);
            // RSC1 permits objects to leave the Skills field.
            if !skills
                && let Some(p) = f.pieces.iter().find(|p| {
                    p.active
                        && (0..2).any(|i| {
                            p.pos_m[i].abs()
                                > f.field.half_extents_m[i]
                                    + f.field.wall_thickness_m
                                    + p.radius_m.hypot(p.half_len_m)
                        })
                })
            {
                self.located(
                    f,
                    "SG4",
                    Decision::Review,
                    "Object outside the field. Check removal and return.",
                    || {
                        let [x, y] = f.field.half_extents_m.map(|v| v + f.field.wall_thickness_m);
                        Some(
                            Mark::contact(p.pos_m)
                                .labeled("Object outside field")
                                .with_boundary(vec![[-x, -y], [x, -y], [x, y], [-x, y], [-x, -y]]),
                        )
                    },
                );
            }
            let goals = Stacks::build(f.field, f.pieces).goal;
            if !self.last_goals.is_empty() {
                for (i, &now) in goals.iter().enumerate() {
                    let was = self.last_goals.get(i).copied().flatten();
                    if now == was {
                        continue;
                    }
                    if let Some(goal) = was.filter(|&g| f.field.goals[g].alliance.is_none()) {
                        self.located(
                            f,
                            "SG10",
                            Decision::Review,
                            "An object left a neutral goal. Check attribution and whether it was simply a failed placement (Q&A 3250).",
                            || Some(goal_mark(f, goal, "Object left neutral goal")),
                        );
                    }
                    // Skills has no Endgame (Q&A 3242).
                    if !skills
                        && f.phase == Phase::Driver
                        && f.remaining_ms.is_some_and(|t| t <= 10_000)
                        && let Some(goal) = now.filter(|&g| f.field.goals[g].quadrant.is_none())
                    {
                        self.located(
                            f,
                            "SG12",
                            Decision::Review,
                            "New Midfield placement during Endgame. Check who placed it.",
                            || Some(goal_mark(f, goal, "Midfield placement in Endgame")),
                        );
                    }
                }
            }
            self.last_goals = goals;
        }
    }

    fn goal_mark(f: &Frame, goal: usize, label: &str) -> Mark {
        let [x, y] = f.field.goals[goal].center_m;
        Mark::contact([x, y, 0.]).labeled(label)
    }
}
mod referee;
mod rules;
#[cfg(feature = "scene")]
mod scene;
mod scoring;
mod season {
    use serde_json::Value;

    use super::*;
    use crate::{
        games::{GameRules, MatchFormat, PhaseDurations},
        simulation::{
            field::judging::{Finding, Inspection},
            games::{FieldControl, GameUi, ItemNode, ScorePanel, Season},
        },
    };
    impl Season for OverrideCompetitionField {
        #[cfg(feature = "scene")]
        fn scene(&self) -> &'static dyn crate::simulation::games::scene::Scene {
            &scene::LAYOUT
        }
        fn item_node(&self) -> Option<&'static ItemNode> {
            Some(&items::NODE)
        }
        fn field_settings(&self, ui: &mut dyn GameUi, settings: &mut Value) {
            field_controls::settings(ui, settings);
        }
        fn field_controls(&self, state: &Value, settings: &Value) -> Vec<FieldControl> {
            field_controls::buttons(state, settings)
        }
        fn select_control(&self, plan: &mut Value, control: &FieldControl) {
            if let Ok(request) = serde_json::from_str::<controls::DropPlan>(&control.payload) {
                let mut draft: controls::DropPlan =
                    serde::Deserialize::deserialize(&*plan).unwrap_or_default();
                draft.loader = request.loader;
                *plan = serde_json::json!(draft);
            }
        }
        fn controls(
            &self,
            ui: &mut dyn GameUi,
            plan: &mut Value,
            state: &Value,
            send: &dyn Fn(String),
        ) -> bool {
            let Some(status) = state
                .get("loaders")
                .and_then(|v| serde::Deserialize::deserialize(v).ok())
            else {
                return false;
            };
            let mut draft = serde::Deserialize::deserialize(&*plan).unwrap_or_default();
            controls::controls(ui, &mut draft, &status, |request| {
                send(serde_json::json!(request).to_string());
            });
            *plan = serde_json::json!(draft);
            true
        }
        fn panel(&self, state: &Value) -> ScorePanel {
            let Ok(s) = <wire::Details as serde::Deserialize>::deserialize(state) else {
                return ScorePanel::default();
            };
            let rows = vec![
                (
                    "Placed Pins / Cups",
                    format!("{} / {}", s.placed_pins, s.placed_cups),
                ),
                (
                    "Midfield R / B",
                    format!("{} / {}", s.red_midfield_robots, s.blue_midfield_robots),
                ),
            ];
            let badges = s
                .toggle_states
                .iter()
                .map(|(q, state)| {
                    let (tag, col) = match state {
                        ToggleState::Red => ("R", Some(Alliance::Red)),
                        ToggleState::Blue => ("B", Some(Alliance::Blue)),
                        ToggleState::Neutral => ("N", None),
                    };
                    let short = match q.as_str() {
                        "blue_north" => "N",
                        "blue_east" => "E",
                        "red_south" => "S",
                        "red_west" => "W",
                        other => other,
                    };
                    (format!("{short}:{tag}"), col)
                })
                .collect();
            ScorePanel { rows, badges }
        }
        fn id(&self) -> &'static str {
            "override"
        }
        fn title(&self) -> &'static str {
            "Override"
        }
        fn layouts(&self) -> &'static [Layout] {
            LAYOUTS
        }
        fn for_route(&self, route: &str) -> &'static Layout {
            for_route(route)
        }
        fn half_extents_m(&self) -> [f64; 2] {
            HALF_EXTENTS_M
        }
        fn phase_durations(&self, format: MatchFormat) -> PhaseDurations {
            crate::override_game::rules::Rules.phase_durations(format)
        }
        fn inspect(&self, robot: Inspection) -> Vec<Finding> {
            inspection::inspect(robot)
        }
    }
}
mod toggle;
mod visibility;
pub mod wire;

pub use referee::Judge;
use visibility::Stacks;

pub use crate::override_game::{
    Goal, GoalKind, LoaderId, MIDFIELD_TAPE_POLYGON, OverrideField, ToggleId,
};
use crate::{
    Field, Game,
    catalog::field,
    portable,
    simulation::{
        field::{
            Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldSpec,
            GamePieceKind, MatchMode, PinHalfColor, RobotScorePose, ScoreBreakdown, Snapshot,
            ToggleState,
        },
        games::{Layout, PERIMETER},
    },
};

pub const MATCH: Layout = Layout {
    id: "override_match",
    label: "Override Match",
    aliases: &["", "override", "match"],
    mode: MatchMode::HeadToHead,
    create: || Box::new(OverrideCompetitionField),
};
pub const SKILLS: Layout = Layout {
    id: "override_skills",
    label: "Override Skills",
    aliases: &["skills"],
    mode: MatchMode::CodingSkills,
    create: || Box::new(OverrideCompetitionField),
};
pub(crate) const LAYOUTS: &[Layout] = &[MATCH, SKILLS, PERIMETER];
pub(crate) const HALF_EXTENTS_M: [f64; 2] = [portable::HALF_SPAN.value; 2];

pub(crate) fn for_route(route: &str) -> &'static Layout {
    if route.to_ascii_lowercase().contains("skills") {
        &SKILLS
    } else {
        &MATCH
    }
}

pub struct OverrideCompetitionField;

impl CompetitionField for OverrideCompetitionField {
    fn preload(&self, item: &str) -> Option<crate::simulation::GamePieceSpec> {
        layout::preload(item)
    }

    fn default_alliance(&self, mode: MatchMode) -> Alliance {
        if is_skills(mode) {
            Alliance::Red
        } else {
            Alliance::Blue
        }
    }
    fn referee(&self) -> Option<Box<dyn crate::simulation::field::judging::Referee>> {
        Some(Box::new(self.new_referee()))
    }
    fn id(&self) -> &str {
        "override"
    }

    fn name(&self) -> &str {
        "VEX V5 Override (2026-2027)"
    }

    fn build_spec(&self, mode: MatchMode) -> FieldSpec {
        self.setup(mode)
    }

    fn evaluate_score(
        &self,
        spec: &FieldSpec,
        pieces: &[DynamicPieceState],
        toggles: &[DynamicToggleState],
        robots: &[RobotScorePose],
        auton_phase: bool,
    ) -> Option<crate::simulation::field::ScoreRecord> {
        Some(
            self.score(Snapshot {
                field: spec,
                pieces,
                toggles,
                robots,
                auton_phase,
            })
            .into(),
        )
    }
}

impl Game for OverrideCompetitionField {
    type Mode = MatchMode;
    type Layout = FieldSpec;
    type Snapshot<'a> = Snapshot<'a>;
    type Score = ScoreBreakdown;
    type Frame<'a> = crate::simulation::field::judging::Frame<'a>;
    type Referee = Judge;

    fn new_referee(&self) -> Judge {
        Judge::default()
    }

    fn score(&self, state: Snapshot<'_>) -> ScoreBreakdown {
        scoring::score(
            state.field,
            state.pieces,
            state.toggles,
            state.robots,
            state.auton_phase,
        )
    }

    fn setup(&self, mode: MatchMode) -> FieldSpec {
        let layout = if is_skills(mode) {
            OverrideField::SKILLS_PORTABLE
        } else {
            OverrideField::MATCH_PORTABLE
        };
        let (_, _, height) = layout.perimeter().dimensions();
        let mut field = FieldSpec {
            id: match mode {
                MatchMode::CodingSkills | MatchMode::DriverSkills => SKILLS.id.into(),
                _ => MATCH.id.into(),
            },
            name: self.name().into(),
            mode,
            half_extents_m: HALF_EXTENTS_M,
            wall_height_m: height.value,
            wall_thickness_m: portable::WALL_THICKNESS.value,
            floor_material: crate::simulation::surfaces::FLOOR,
            wall_material: crate::simulation::surfaces::WALL,
            floor_restitution: field::FLOOR_RESTITUTION,
            static_obstacles: Vec::new(),
            goals: Vec::new(),
            toggles: Vec::new(),
            zones: Vec::new(),
            pieces: Vec::new(),
        };
        layout::populate(&mut field, layout);
        loaders::install(&mut field);
        field
    }
}
fn is_skills(mode: MatchMode) -> bool {
    matches!(mode, MatchMode::CodingSkills | MatchMode::DriverSkills)
}
