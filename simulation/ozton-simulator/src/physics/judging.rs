mod behavior;
mod fixtures;
mod geometry;
mod measurement;
mod release;
use std::sync::Arc;

use rapier3d_f64::{
    geometry::BoundingVolume,
    math::{Pose, Rotation, Vector},
    parry::query,
    prelude::SharedShape,
};

use super::{PhysicsWorld, RobotScorePose, ScoreRecord, contact_materials::tag, world};
use crate::{
    competition::{CompetitionMode, Snapshot},
    field::judging::*,
};

#[derive(Default)]
pub(super) struct Judging {
    slides: Vec<fixtures::Slide>,
    slide_m: Vec<f64>,
    referee: Option<Box<dyn Referee>>,
    projection_height: f64,
    zones: Vec<(Arc<str>, SharedShape, rapier3d_f64::prelude::Aabb)>,
    colliders: Vec<geometry::ScoringCollider>,
    robot: RobotScorePose,
    previous_links: Vec<Pose>,
    last_motion_s: f64,
    competition: Option<Snapshot>,
}

impl PhysicsWorld {
    pub(super) fn reset_judging(&mut self) {
        self.judging = Judging::default();

        // A prism taller than the largest link, recentered on each collider,
        // gives an unbounded vertical projection without clipping raised arms.
        let h = self
            .robot_physics
            .links
            .values()
            .flat_map(|&b| self.engine.sim.bodies[b].colliders())
            .map(|&c| {
                self.engine.sim.colliders[c]
                    .shape()
                    .compute_local_bounding_sphere()
                    .radius
            })
            .fold(0.0, f64::max)
            .max(1.);
        self.judging.projection_height = h;
        for zone in &self.field_spec.zones {
            let points: Vec<_> = zone
                .polygon_xy_m
                .iter()
                .flat_map(|&[x, y]| [-h, h].map(|z| Vector::new(x, y, z)))
                .collect();
            if let Some(s) = SharedShape::convex_hull(&points) {
                self.judging.zones.push((
                    Arc::from(zone.id.as_str()),
                    s.clone(),
                    s.compute_local_aabb(),
                ));
            }
        }
        self.refresh_judging_robot();
        let Some(referee) = self.field_impl.referee() else {
            return;
        };
        self.install_slides(referee.slides(&self.field_spec));
        self.judging.referee = Some(referee);
    }

    pub(super) fn refresh_judging_robot(&mut self) {
        self.judging.colliders = self.scoring_colliders();
        self.judging.previous_links.clear();
        self.measure_robot();
    }

    fn frame(&self) -> Frame<'_> {
        Frame {
            field: &self.field_spec,
            pieces: &self.pieces,
            toggles: &self.toggles,
            robot: &self.judging.robot,
            time_s: self.sim_time_s,
            phase: self.behavior_phase(),
            remaining_ms: self
                .competition()
                .clock
                .and_then(|clock| clock.remaining_ms),
            slide_m: &self.judging.slide_m,
        }
    }
    pub fn competition(&self) -> Snapshot {
        self.judging.competition.unwrap_or_default()
    }

    /// Standalone physics can run without a field switch. An attached switch
    /// can inhibit actuation independently of the caller's stop request.
    pub(super) fn field_disabled(&self) -> bool {
        self.judging
            .competition
            .is_some_and(|state| !state.enabled())
    }

    pub fn set_competition(&mut self, state: Snapshot) {
        let old = self.competition();
        self.judging.competition = Some(state);
        if old.mode() != state.mode() {
            self.observe_game();
        }
    }

    pub(super) fn observe_game(&mut self) {
        let Some(mut judge) = self.judging.referee.take() else {
            return;
        };
        self.measure_robot();
        self.read_slides();
        judge.observe_frame(&self.frame());
        self.drive_slides(judge.as_ref());
        if let Some(release) = judge.pending(&self.frame()) {
            let _ = self.release(judge.as_mut(), release);
        }
        self.judging.referee = Some(judge);
    }

    pub fn evaluate_score(&self) -> Option<ScoreRecord> {
        if let Some(judge) = &self.judging.referee {
            return Some(judge.score_frame(&self.frame()));
        }
        let mut robot = RobotScorePose::default();
        self.measure_into(&mut robot);
        self.field_impl.evaluate_score(
            &self.field_spec,
            &self.pieces,
            &self.toggles,
            std::slice::from_ref(&robot),
            self.competition().mode() == CompetitionMode::Autonomous,
        )
    }
}
