mod behavior;
mod fixtures;
mod measurement;
mod projection;
mod release;
use std::sync::Arc;

use rapier3d_f64::{
    geometry::BoundingVolume,
    math::{Pose, Rotation, Vector},
    parry::query,
    prelude::SharedShape,
};

use super::{PhysicsWorld, RobotScorePose, ScoreBreakdown, contact_materials::tag, world};
use crate::{
    field::judging::*,
    protocol::{COMP_AUTONOMOUS, COMP_DISABLED},
};

#[derive(Default)]
pub(super) struct Judging {
    slides: Vec<fixtures::Slide>,
    slide_m: Vec<f64>,
    referee: Option<Box<dyn Referee>>,
    projection_height: f64,
    zones: Vec<(Arc<str>, SharedShape, rapier3d_f64::prelude::Aabb)>,
    robot: RobotScorePose,
    phase: Phase,
    remaining_ms: Option<u64>,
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
        let Some(mut referee) = self.field_impl.referee() else {
            return;
        };
        self.install_slides(referee.slides(&self.field_spec));
        self.measure_robot();
        referee.inspect(&self.robot, &self.judging.robot);
        self.judging.referee = Some(referee);
    }

    fn frame(&self) -> Frame<'_> {
        Frame {
            field: &self.field_spec,
            pieces: &self.pieces,
            toggles: &self.toggles,
            robot: &self.judging.robot,
            time_s: self.sim_time_s,
            phase: self.judging.phase,
            remaining_ms: self.judging.remaining_ms,
            slide_m: &self.judging.slide_m,
        }
    }
    pub fn set_competition(&mut self, flags: u32, remaining_ms: Option<u64>) {
        self.judging.remaining_ms = remaining_ms;
        let phase = if flags & COMP_DISABLED != 0 {
            Phase::Disabled
        } else if flags & COMP_AUTONOMOUS != 0 {
            Phase::Autonomous
        } else {
            Phase::Driver
        };
        if self.judging.phase != phase {
            self.judging.phase = phase;
            self.observe_game();
        }
    }

    pub(super) fn observe_game(&mut self) {
        let Some(mut judge) = self.judging.referee.take() else {
            return;
        };
        self.measure_robot();
        self.read_slides();
        judge.observe(&self.frame());
        self.drive_slides(judge.as_ref());
        if let Some(release) = judge.pending(&self.frame()) {
            let _ = self.release(judge.as_mut(), release);
        }
        self.judging.referee = Some(judge);
    }

    pub fn evaluate_score(&self, auton_phase: bool) -> Option<ScoreBreakdown> {
        // Scoring without a live referee only needs measurements on demand.
        let mut snapshot;
        let robot = if self.judging.referee.is_some() {
            &self.judging.robot
        } else {
            snapshot = RobotScorePose::default();
            self.measure_into(&mut snapshot);
            &snapshot
        };
        let mut score = self.field_impl.evaluate_score(
            &self.field_spec,
            &self.pieces,
            &self.toggles,
            std::slice::from_ref(robot),
            auton_phase,
        )?;
        if let Some(judge) = &self.judging.referee {
            judge.adjudicate(&self.frame(), &mut score);
        }
        Some(score)
    }
}
