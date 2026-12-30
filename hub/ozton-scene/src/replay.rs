//! Read-only cursor over a decoded recording. Sampling is independent of wall time,
//! playback state, rendering and transport. Missing tracks remain absent.
use std::collections::BTreeMap;

use ozton_analysis::{log::Session, mechanism_playback};
use ozton_log::JointPosition;
use ozton_simulator::protocol::BodyPose;

use crate::{field::Piece, poses, simulation};

#[derive(Clone, Copy)]
pub struct Frame<'a> {
    session: &'a Session,
    pub seconds: f64,
    pub policy: crate::resolution::Policy,
}
impl<'a> Frame<'a> {
    pub fn at(session: &'a Session, seconds: f64) -> Self {
        Self {
            session,
            seconds,
            policy: Default::default(),
        }
    }
    pub fn with_policy(mut self, policy: crate::resolution::Policy) -> Self {
        self.policy = policy;
        self
    }
    pub fn query(self) -> crate::resolution::Query<'a> {
        crate::resolution::Query {
            session: Some(self.session),
            seconds: self.seconds,
            policy: self.policy,
            ..Default::default()
        }
    }
    pub fn session(self) -> &'a Session {
        self.session
    }
    pub fn estimate(self) -> Option<poses::Pose> {
        self.query().estimate().ok().map(|p| p.value)
    }
    pub fn truth(self) -> Option<simulation::SessionTruth> {
        self.query().truth().ok().map(|p| p.value)
    }
    pub fn pieces(self) -> Option<Vec<Piece>> {
        self.query()
            .batch(simulation::FIELD_OBJECTS, simulation::sim_pieces_at)
            .ok()
            .map(|v| v.value)
    }
    pub fn joints(self) -> impl Iterator<Item = JointPosition<'a>> {
        self.joint_samples().map(|sample| sample.value)
    }
    pub fn joint_samples(
        self,
    ) -> impl Iterator<Item = crate::resolution::Sample<JointPosition<'a>>> {
        use crate::resolution::{Evidence, Origin, Record, Sample, Window};
        const PREFIX: &str = "JOINT_POSITION [";
        self.session
            .streams
            .range(PREFIX.to_owned()..)
            .take_while(|(stream, _)| stream.starts_with(PREFIX))
            .filter_map(move |(key, _)| {
                let window = Window::at(self.session, key, self.seconds, self.policy).ok()?;
                let mut evidence =
                    Evidence::recorded("JOINT_POSITION", window.before, self.seconds);
                if evidence.age_s > mechanism_playback::MAX_GAP_S {
                    return None;
                }
                let mut value = mechanism_playback::read_joint(window.before)?;
                if let Some(row) = window.next
                    && let Some(next) = mechanism_playback::read_joint(row)
                    && next.unit == value.unit
                    && next.source == value.source
                    && row.time? - window.before.time? <= mechanism_playback::MAX_GAP_S
                {
                    let span = row.time? - window.before.time?;
                    let u = evidence.age_s / span;
                    let interpolate = |a, b| a * (1. - u) + b * u;
                    value.position = interpolate(value.position, next.position);
                    value.velocity = value
                        .velocity
                        .zip(next.velocity)
                        .map(|(a, b)| interpolate(a, b));
                    evidence.origin = Origin::Interpolated;
                    evidence.records.push(Record::from_row(row));
                }
                Some(Sample { value, evidence })
            })
    }
    pub fn bodies(self) -> Option<BTreeMap<String, BodyPose>> {
        self.query()
            .batch(simulation::BODY_POSES, simulation::sim_bodies_at)
            .ok()
            .map(|v| v.value)
    }
    /// Hold the chassis at the body snapshot timestamp when rendering robot-relative motion.
    pub fn robot_relative(self) -> Option<(simulation::TruthPose3D, BTreeMap<String, BodyPose>)> {
        let sample = self.query().motion().ok()?;
        let at = sample.evidence.records.first()?.seconds;
        let chassis = Self::at(self.session, at)
            .with_policy(self.policy)
            .truth()?
            .pose;
        Some((chassis, sample.value.bodies.into_owned()))
    }
}

#[cfg(test)]
mod tests;
