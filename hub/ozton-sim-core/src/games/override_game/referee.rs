//! Per-run findings and period boundaries. The single simulated robot cannot
//! supply evidence of opponent intent, match impact or a physical inspection.
use super::{loaders::Stock, *};
use crate::field::judging::*;

#[derive(Default)]
pub(super) struct Judge {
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
    pub(super) fn record(&mut self, f: &Frame, rule: &str, decision: Decision, message: &str) {
        self.located(f, rule, decision, message, || None)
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
        scoring::score(
            f.field,
            f.pieces,
            f.toggles,
            std::slice::from_ref(f.robot),
            auton,
        )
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
            (score.red_auton_bonus, score.blue_auton_bonus) = if red { (12, 0) } else { (0, 12) };
            (score.red_awp, score.blue_awp) = (red && award, !red && award);
        }
    }
}

impl Referee for Judge {
    fn inspect(&mut self, r: &crate::SimRobotSpec, p: &RobotScorePose) {
        inspection::inspect(self, r, p)
    }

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
            if self.phase == Phase::Autonomous && !skills {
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
                let at_rest = !f.robot.moving
                    && f.toggles.iter().all(|t| t.angular_speed_radps.abs() < 0.01)
                    && f.pieces.iter().filter(|p| p.active).all(|p| {
                        p.vel_mps.iter().all(|v| v.abs() < 0.001)
                            && p.angvel_radps.iter().all(|v| v.abs() < 0.01)
                    });
                if at_rest || f.time_s - end >= 5. {
                    if !at_rest {
                        self.record(
                            f,
                            "SC1",
                            Decision::Review,
                            "Motion at five seconds. Resolve uncertain states conservatively.",
                        );
                    }
                    self.settled = Some(Self::score(f, false));
                }
            }
            return;
        }
        if !skills {
            self.placements(f);
        }
        self.live(f);
    }

    fn adjudicate(&self, f: &Frame, score: &mut ScoreBreakdown) {
        if let Some(final_score) = &self.settled {
            *score = final_score.clone();
        }
        if !is_skills(f.field.mode) {
            if f.phase == Phase::Autonomous {
                self.apply_faults(score, f.robot.alliance);
            } else if let Some(a) = &self.auton {
                score.red_auton_bonus = a.red_auton_bonus;
                score.blue_auton_bonus = a.blue_auton_bonus;
                score.red_awp = a.red_awp;
                score.blue_awp = a.blue_awp;
                score.red_score += a.red_auton_bonus;
                score.blue_score += a.blue_auton_bonus;
            }
        }
        if let Some(mode) = self.skills_mode {
            score.mode = mode;
        }
        score.loaders = Some(self.stock.status(f));
        score.referee = Report {
            manual: "V5RC Override v2.2".into(),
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

    fn slides(&self, field: &FieldSpec) -> Vec<SlideSpec> {
        loaders::slides(field)
    }
    fn slide_target(&self, index: usize) -> f64 {
        self.stock.target(index)
    }
    fn action(&mut self, id: &str, f: &Frame) -> Result<Option<Release>, String> {
        let result = self.stock.command(id, f);
        if let Err(e) = &result {
            self.stock.last = Some(e.clone());
        }
        result
    }
    fn behavior(
        &mut self,
        item: &serde_json::Value,
        velocity: Option<[f64; 3]>,
        stress: bool,
        f: &Frame<'_>,
    ) -> Result<Release, String> {
        self.stock.behavior(item, velocity, stress, f)
    }
    fn pending(&self, f: &Frame) -> Option<Release> {
        self.stock.pending(f)
    }
    fn released(&mut self, r: &Release, time: f64, result: Result<(), &str>) {
        self.stock.released(r.source, time, result);
    }
}
