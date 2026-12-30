//! Resolve a single associated entity in an immutable session. A caller with
//! multiple clock domains supplies one aligned Session per association.
mod cache;
pub use cache::{Cache, SnapshotId};
mod evidence;
pub(crate) use evidence::Window;
mod motion;
pub(crate) mod pose;
mod sampling;
pub use evidence::{Evidence, Missing, Origin, Record, Sample, Value};
pub use motion::Motion;
use ozton_analysis::log::Session;
use ozton_simulator::{
    ScoreRecord,
    protocol::{LiveScene, ScreenPlane},
};
pub use pose::PredictionBounds;

use crate::{
    field::Piece,
    poses::{Pose, Source},
    reconstruction::Reconstruction,
    simulation::{self, SessionTruth},
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Policy {
    Observed,
    #[default]
    Reconstructed,
    Predicted,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Primary {
    #[default]
    Auto,
    Truth,
    Firmware,
    Camera,
    Fusion,
}

/// Revisions are supplied by the session/asset owner, not inferred from names.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Revisions {
    pub observations: u64,
    pub association: u64,
    pub alignment: u64,
    pub model: Option<u64>,
    pub recorded_model: Option<u64>,
    pub field: Option<u64>,
    pub recorded_field: Option<u64>,
}

#[derive(Clone, Copy, Default)]
pub struct Query<'a> {
    pub entity: u64,
    pub session: Option<&'a Session>,
    pub seconds: f64,
    pub latest: Option<&'a LiveScene>,
    pub primary: Primary,
    pub policy: Policy,
    pub revisions: Revisions,
    pub model: Option<&'a Reconstruction>,
    pub clockwise: bool,
    pub bounds: Option<PredictionBounds>,
}

pub struct Scene<'a> {
    pub recording: Option<crate::replay::Frame<'a>>,
    pub entity: u64,
    pub revisions: Revisions,
    pub seconds: f64,
    pub primary: Value<Pose>,
    pub truth: Value<SessionTruth>,
    pub estimate: Value<Pose>,
    pub prediction: Value<Pose>,
    /// Registration is a reference only. It never replaces missing telemetry.
    pub reference: Value<Pose>,
    pub motion: Value<Motion<'a>>,
    pub pieces: Value<Vec<Piece>>,
    pub score: Value<ScoreRecord>,
    pub screen: Option<ScreenPlane>,
}

impl<'a> Query<'a> {
    pub fn resolve(self) -> Scene<'a> {
        let seconds = self.time();
        let truth = self.truth();
        let estimate = self.estimate();
        let prediction = self.prediction(&estimate);
        let primary = self.select(&truth, &estimate, &prediction);
        let field = self
            .revisions
            .recorded_field
            .is_none_or(|v| Some(v) == self.revisions.field);
        let pieces = if !field {
            Err(Missing::IncompatibleField)
        } else if let Some(live) = self.latest {
            Ok(Sample {
                value: simulation::pieces_from_wire(&live.pieces),
                evidence: Evidence::live(simulation::FIELD_OBJECTS),
            })
        } else {
            self.batch(simulation::FIELD_OBJECTS, simulation::sim_pieces_at)
        };
        let score = if field {
            self.batch(simulation::FIELD_SCORE, simulation::sim_score_at)
        } else {
            Err(Missing::IncompatibleField)
        };
        let screen = match self.latest {
            Some(live) => live.truth.screen_plane,
            None => self
                .session
                .filter(|_| truth.is_ok())
                .and_then(|s| simulation::screen_plane_at(s, seconds)),
        };
        let recording = self
            .session
            .filter(|_| {
                self.latest.is_none()
                    && self
                        .revisions
                        .recorded_model
                        .is_none_or(|m| self.revisions.model == Some(m))
            })
            .map(|s| crate::replay::Frame::at(s, seconds).with_policy(self.policy));
        Scene {
            recording,
            entity: self.entity,
            revisions: self.revisions,
            seconds,
            truth,
            estimate,
            prediction,
            primary,
            reference: self.reference(),
            motion: self.motion(),
            pieces,
            score,
            screen,
        }
    }
}

impl Scene<'_> {
    pub fn chassis(&self, clockwise: bool) -> Option<glam::Mat4> {
        let p = self.primary.as_ref().ok()?;
        if p.evidence.channel == simulation::TRUTH_POSE_STREAM {
            return Some(self.truth.as_ref().ok()?.value.pose.world_transform());
        }
        Some(p.value.transform(clockwise))
    }
}
