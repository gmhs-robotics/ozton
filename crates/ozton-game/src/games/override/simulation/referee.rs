//! Per-run findings and period boundaries. The single simulated robot cannot
//! supply evidence of opponent intent, match impact or a physical inspection.
mod actions {
    //! Manual and behavior-driven releases share the same physical loaders.
    use super::*;

    impl Referee for Judge {
        fn observe_frame(&mut self, frame: &Frame<'_>) {
            crate::Referee::observe(self, frame);
        }
        fn score_frame(&self, f: &Frame<'_>) -> crate::simulation::field::ScoreRecord {
            let mut score = Self::score(f, f.phase == Phase::Autonomous);
            crate::Referee::adjudicate(self, f, &mut score);
            score.into()
        }
        fn slides(&self, field: &FieldSpec) -> Vec<SlideSpec> {
            loaders::slides(field)
        }
        fn slide_target(&self, index: usize) -> f64 {
            self.stock.target(index)
        }
        fn action(
            &mut self,
            id: &str,
            f: &Frame,
        ) -> Result<Option<Release>, crate::simulation::GameError> {
            let result = self.stock.command(id, f);
            if let Err(e) = &result {
                self.stock.last = Some(e.to_string());
            }
            result
        }
        fn behavior(
            &mut self,
            item: &serde_json::Value,
            velocity: Option<[f64; 3]>,
            f: &Frame<'_>,
        ) -> Result<Release, crate::simulation::GameError> {
            self.stock.behavior(item, velocity, f)
        }
        fn pending(&self, f: &Frame) -> Option<Release> {
            self.stock.pending(f)
        }
        fn released(&mut self, r: &Release, time: f64, result: Result<(), &dyn std::error::Error>) {
            self.stock.released(r.source, time, result);
        }
    }
}
use super::{loaders::Stock, *};
use crate::simulation::field::judging::*;

#[derive(Default)]
pub struct Judge {
    pub findings: Vec<Finding>,
    stock: Stock,
    phase: Phase,
    started: bool,
    skills_mode: Option<MatchMode>,
    auton: Option<ScoreBreakdown>,
    stopped: Option<f64>,
    settled: Option<ScoreBreakdown>,
    pub(super) last_goals: Vec<Option<usize>>,
    pub(super) next_check: f64,
}

impl Judge {
    pub(super) fn on_robot(
        &mut self,
        f: &Frame,
        rule: &str,
        decision: Decision,
        label: &str,
        message: &str,
    ) {
        self.located(f, rule, decision, message, || {
            f.robot
                .bounds
                .map(|bounds| Mark::contact(bounds.top()).labeled(label))
        });
    }
    pub(super) fn located(
        &mut self,
        f: &Frame,
        rule: &str,
        decision: Decision,
        message: &str,
        mark: impl FnOnce() -> Option<Mark>,
    ) {
        if !self
            .findings
            .iter()
            .any(|r| r.rule == rule && r.phase == f.phase && r.decision == decision)
        {
            self.findings.push(Finding {
                mark: mark(),
                rule: rule.into(),
                decision,
                message: message.into(),
                time_s: f.time_s,
                phase: f.phase,
            });
        }
    }

    fn score(f: &Frame, auton: bool) -> ScoreBreakdown {
        OverrideCompetitionField.score(Snapshot {
            field: f.field,
            pieces: f.pieces,
            toggles: f.toggles,
            robots: std::slice::from_ref(f.robot),
            auton_phase: auton,
        })
    }

    fn neutral_toggle_notes(&mut self, f: &Frame, phase: Phase) {
        for (index, toggle) in f.toggles.iter().enumerate() {
            let Some(reason) = scoring::neutral_reason(toggle) else {
                continue;
            };
            let point = if toggle.touched_by_robot {
                f.robot.contacts.iter().find_map(|(contact, point)| {
                    matches!(contact, Contact::Toggle(i) if *i == index).then_some(*point)
                })
            } else {
                None
            }
            .unwrap_or_else(|| toggle_center(f.field, index, toggle));
            self.findings.push(Finding {
                rule: "SC4".into(),
                decision: Decision::Info,
                message: format!(
                    "{} scored neutral because {}.",
                    toggle.quadrant, reason.description
                ),
                time_s: f.time_s,
                phase,
                mark: Some(Mark::contact(point).labeled(format!("Neutral · {}", reason.label))),
            });
        }
    }

    fn apply_faults(&self, score: &mut ScoreBreakdown, team: Alliance) {
        let mut fault = false;
        let mut award = false;
        for row in &self.findings {
            if row.phase == Phase::Autonomous && row.decision == Decision::Violation {
                fault = true;
                award |= row.rule == "SG7e";
            }
        }
        if fault {
            let red = team == Alliance::Blue;
            let bonus = crate::catalog::scoring::AUTON_BONUS_POINTS as i32;
            (score.red_auton_bonus, score.blue_auton_bonus) =
                if red { (bonus, 0) } else { (0, bonus) };
            (score.red_awp, score.blue_awp) = (red && award, !red && award);
        }
    }
}

impl crate::Referee<Frame<'_>, ScoreBreakdown> for Judge {
    fn observe(&mut self, f: &Frame) {
        self.stock.observe(f);
        let skills = is_skills(f.field.mode);
        if self.phase != f.phase {
            if skills {
                self.skills_mode = match f.phase {
                    Phase::Autonomous => Some(MatchMode::CodingSkills),
                    Phase::Driver => Some(MatchMode::DriverSkills),
                    Phase::Disabled => self.skills_mode,
                };
            }
            if self.phase == Phase::Autonomous && !skills && self.auton.is_none() {
                self.neutral_toggle_notes(f, self.phase);
                let mut score = Self::score(f, true);
                self.apply_faults(&mut score, f.robot.alliance);
                self.auton = Some(score);
            }
            if f.phase == Phase::Disabled {
                if skills || self.phase == Phase::Driver {
                    self.stopped = Some(f.time_s);
                }
            } else {
                self.stopped = None;
                self.settled = None;
                if !self.started {
                    self.start(f);
                    self.started = true;
                }
            }
            self.phase = f.phase;
        }
        if f.phase == Phase::Disabled {
            if let Some(end) = self.stopped
                && self.settled.is_none()
            {
                let moving_toggle = f.toggles.iter().enumerate().find(|(_, t)| {
                    t.angular_speed_radps.abs() >= 0.01 || t.axle_speed_mps >= 0.001
                });
                let moving_piece = f.pieces.iter().find(|p| {
                    p.active
                        && (p.vel_mps.iter().any(|v| v.abs() >= 0.001)
                            || p.angvel_radps.iter().any(|v| v.abs() >= 0.01))
                });
                let at_rest =
                    !Self::moving(f.robot) && moving_toggle.is_none() && moving_piece.is_none();
                if at_rest || f.time_s - end >= 5. {
                    if !at_rest {
                        self.located(
                            f,
                            "SC1",
                            Decision::Review,
                            "Motion at five seconds. Resolve uncertain states conservatively.",
                            || {
                                if Self::moving(f.robot)
                                    && let Some(bounds) = f.robot.bounds
                                {
                                    Some(Mark::contact(bounds.top()).labeled("Robot still moving"))
                                } else if let Some((i, toggle)) = moving_toggle {
                                    Some(
                                        Mark::contact(toggle_center(f.field, i, toggle))
                                            .labeled("Toggle still moving"),
                                    )
                                } else {
                                    moving_piece.map(|p| {
                                        Mark::contact(p.pos_m).labeled("Object still moving")
                                    })
                                }
                            },
                        );
                    }
                    self.neutral_toggle_notes(f, Phase::Disabled);
                    self.settled = Some(Self::score(f, false));
                }
            }
            return;
        }
        self.placements(f);
        self.live(f);
    }

    fn adjudicate(&self, f: &Frame, score: &mut ScoreBreakdown) {
        if let Some(final_score) = &self.settled {
            *score = final_score.clone();
        }
        if !is_skills(f.field.mode) {
            if let Some(a) = &self.auton {
                score.red_auton_bonus = a.red_auton_bonus;
                score.blue_auton_bonus = a.blue_auton_bonus;
                score.red_awp = a.red_awp;
                score.blue_awp = a.blue_awp;
                if f.phase != Phase::Autonomous {
                    score.red_score += a.red_auton_bonus;
                    score.blue_score += a.blue_auton_bonus;
                }
            } else if f.phase == Phase::Autonomous {
                self.apply_faults(score, f.robot.alliance);
            }
        }
        if let Some(mode) = self.skills_mode {
            score.mode = mode;
        }
        score.loaders = Some(self.stock.status(f));
        score.referee = Report {
            manual: "V5RC Override v2.2".into(),
            score_detail: Some(score.override_score_detail()),
            provisional: self.settled.is_none() || self.findings.iter().any(|r| r.rule == "SC1"),
            findings: self.findings.clone(),
            actions: self.stock.actions(f),
            zones: f
                .robot
                .projections
                .iter()
                .map(|z| z.id.to_string())
                .collect(),
            last_action: self.stock.last.clone(),
        };
    }
}

fn toggle_center(field: &FieldSpec, index: usize, toggle: &DynamicToggleState) -> [f64; 3] {
    std::array::from_fn(|axis| field.toggles[index].center_m[axis] + toggle.axle_offset_m[axis])
}
