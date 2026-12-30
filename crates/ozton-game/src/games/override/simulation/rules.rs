use super::{referee::Judge, *};
use crate::{
    games::GameRules,
    override_game::rules::Rules,
    simulation::field::judging::{Decision::*, *},
};

pub(super) fn shared(point: [f64; 2], radius: f64) -> bool {
    Rules.overlaps_shared_area(point, radius)
}

fn side(team: Alliance, point: [f64; 2]) -> f64 {
    Rules.autonomous_side(team, point)
}
fn opponent_zone(r: &RobotScorePose) -> Option<&Projection> {
    let end = if r.alliance == Alliance::Blue {
        "load_west_"
    } else {
        "load_east_"
    };
    r.projections.iter().find(|z| z.id.starts_with(end))
}

impl Judge {
    pub(super) fn moving(robot: &RobotScorePose) -> bool {
        robot.max_speed_mps > 0.001 || robot.max_angular_speed_radps > 0.01
    }

    pub(super) fn start(&mut self, f: &Frame) {
        let r = f.robot;
        let skills = is_skills(f.field.mode);
        let team = if skills { Alliance::Red } else { r.alliance };
        if Self::moving(r) {
            self.on_robot(
                f,
                "SG1e",
                Fail,
                "Robot moving at enable",
                "Robot moving at enable.",
            );
        }
        if let Some([x, y, z]) = r.size_m {
            let size = if z > inspection::START + 1e-9 {
                Fail
            } else {
                inspection::horizontal(x.max(y), inspection::START, Fail)
            };
            if size != Pass {
                self.located(
                    f,
                    "SG1a",
                    size,
                    "Check starting size in the sizing box.",
                    || {
                        r.bounds.map(|bounds| {
                            Mark::sizing(bounds, [inspection::START; 3]).labeled("Starting size")
                        })
                    },
                );
            }
        }
        if let Some(hit) = r.projections.iter().find(|z| z.id.starts_with("load_")) {
            self.located(
                f,
                "SG1c",
                Fail,
                "Starting robot overlaps a Load Zone.",
                || Some(hit.mark(f.field).labeled("Starting in Load Zone")),
            );
        }
        if let Some((c, p)) = r.contacts.iter().find(|(c, _)| match c {
            Contact::Floor(_) | Contact::Wall(_) => false,
            // Assigned preload contact is reviewed separately under SG5.
            Contact::Piece(i) => !f.pieces.get(*i).is_some_and(|p| p.is_preload),
            _ => true,
        }) {
            self.located(
                f,
                if matches!(c, Contact::Piece(_)) {
                    "SG1b"
                } else {
                    "SG1c"
                },
                Fail,
                "Starting robot contacts a field element or scoring object.",
                || Some(Mark::contact(*p).labeled("Contact at start")),
            );
        }
        // Q&A 3370 identifies the Skills start as Red Quadrant 1 at the red station.
        let legal_contact = |p: [f64; 2]| side(team, p) > 0. && (!skills || p[0] < -p[1].abs());
        let floor = r
            .contacts
            .iter()
            .any(|(c, _)| matches!(c, Contact::Floor(p) if legal_contact(*p)));
        let wall = r
            .contacts
            .iter()
            .any(|(c, _)| matches!(c, Contact::Wall(p) if legal_contact(*p)));
        if !floor || !wall {
            self.located(
                f,
                if skills { "RSC2" } else { "SG1f" },
                if r.contacts.is_empty() { Review } else { Fail },
                "Verify starting floor and perimeter contact in the required quadrant.",
                || {
                    let [x, y] = f.field.half_extents_m;
                    let perimeter = match (skills, team) {
                        (true, _) => vec![[-x, -y.min(x)], [-x, y.min(x)]],
                        (false, Alliance::Red) => vec![[-x, x.min(y)], [-x, -y], [x.min(y), -y]],
                        (false, Alliance::Blue) => vec![[x, -x.min(y)], [x, y], [-x.min(y), y]],
                    };
                    r.bounds.map(|bounds| {
                        Mark::contact(bounds.top())
                            .labeled("Starting contact")
                            .with_boundary(perimeter)
                    })
                },
            );
        }
        self.on_robot(
            f,
            "SG5",
            Review,
            "Verify preload",
            "Verify the alliance preload and its starting contact with the robot.",
        );
    }

    pub(super) fn live(&mut self, f: &Frame) {
        let r = f.robot;
        let limits = Rules.robot_limits();
        if let Some([x, y, z]) = r.size_m {
            if x.max(y) > limits.horizontal_span_m + 1e-9 {
                self.located(
                    f,
                    "SG2",
                    inspection::horizontal(x.max(y), limits.horizontal_span_m, Violation),
                    &format!(
                        "Chassis-aligned horizontal span exceeds {} mm.",
                        limits.horizontal_span_m * 1000.
                    ),
                    || {
                        r.bounds.map(|bounds| {
                            Mark::sizing(
                                bounds,
                                [limits.horizontal_span_m, limits.horizontal_span_m, z],
                            )
                            .labeled("Horizontal expansion")
                        })
                    },
                );
            }
            if z > limits.height_m + 1e-9 {
                self.located(
                    f,
                    "SG3",
                    Violation,
                    &format!("Vertical span exceeds {} mm.", limits.height_m * 1000.),
                    || {
                        r.bounds.map(|bounds| {
                            Mark::sizing(bounds, [x, y, limits.height_m]).labeled("Height limit")
                        })
                    },
                );
            }
        }
        let skills = is_skills(f.field.mode);
        if !skills
            && f.phase == Phase::Driver
            && let Some(hit) = opponent_zone(r)
        {
            self.located(
                f,
                "SG13",
                Review,
                "Entered the opposing Load Zone. Check duration and interference.",
                || Some(hit.mark(f.field).labeled("Opposing Load Zone")),
            );
        }
        let mut touched = [None; 2];
        for &(c, point) in &r.contacts {
            if let Contact::Piece(i) = c {
                let slot = usize::from(f.pieces[i].kind == GamePieceKind::Cup);
                if touched[slot].replace(i).is_some_and(|other| other != i) {
                    self.located(
                        f,
                        "SG6",
                        Review,
                        "Multiple objects of one kind contacted. Verify possession.",
                        || Some(Mark::contact(point).labeled("Multiple objects")),
                    );
                }
            }
            if skills {
                continue;
            }
            let goal = match c {
                Contact::Goal(g) => Some(g),
                Contact::Piece(i) => self.last_goals.get(i).copied().flatten(),
                _ => None,
            };
            if goal.is_some_and(|g| f.field.goals[g].alliance.is_some_and(|a| a != r.alliance)) {
                self.located(
                    f,
                    "SG9",
                    if matches!(c, Contact::Goal(_)) {
                        Violation
                    } else {
                        Review
                    },
                    "Contact at an opposing alliance goal or stack.",
                    || Some(Mark::contact(point).labeled("Opposing goal contact")),
                );
            }
            if f.phase == Phase::Autonomous {
                self.autonomous(f, c, point);
            }
        }
    }

    fn autonomous(&mut self, f: &Frame, c: Contact, point: [f64; 3]) {
        let team = f.robot.alliance;
        let [hx, hy] = f.field.half_extents_m;
        let offset =
            crate::catalog::referee::AUTON_LINE_M * if team == Alliance::Red { 1. } else { -1. };
        let line = |label| {
            let x0 = (-hx).max(offset - hy);
            let x1 = hx.min(offset + hy);
            Some(
                Mark::contact(point)
                    .labeled(label)
                    .with_boundary(vec![[x0, offset - x0], [x1, offset - x1]]),
            )
        };
        let pos = match c {
            Contact::Floor(p) | Contact::Wall(p) => p,
            Contact::Goal(i) => f.field.goals[i].center_m,
            Contact::Toggle(i) => {
                let [x, y, _] = f.field.toggles[i].center_m;
                [x, y]
            }
            Contact::Obstacle(i) => {
                let [x, y, _] = f.field.static_obstacles[i].pos_m;
                [x, y]
            }
            Contact::Piece(i) => {
                let p = &f.pieces[i];
                // SG7b line objects retain their exemption after being moved.
                let [x, y, _] = p.init_pos_m;
                let radius = p.half_len_m.hypot(p.radius_m);
                if shared([x, y], radius) {
                    return;
                }
                let [x, y, _] = p.pos_m;
                if side(team, [x, y]) < 0. && !shared([x, y], radius) {
                    self.located(
                        f,
                        "SG7e",
                        Violation,
                        "Contact with an opposing-side scoring object.",
                        || line("Opposing object contact"),
                    );
                } else if shared([x, y], radius) {
                    self.located(
                        f,
                        "SG7b",
                        Review,
                        "Check which side of the line the object occupied at contact.",
                        || line("Object on autonomous line"),
                    );
                }
                return;
            }
        };
        if side(team, pos) < 0. && !shared(pos, 0.) {
            self.located(
                f,
                "SG7",
                Violation,
                "Contact with the opposing floor, perimeter or field element during autonomous.",
                || line("Autonomous line contact"),
            );
        }
    }
}
