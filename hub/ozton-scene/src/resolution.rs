//! Resolve a single associated entity in an immutable session. A caller with
//! multiple clock domains supplies one aligned Session per association.
mod cache {
    //! Bounded per-consumer caching. Replacing the immutable snapshot invalidates
    //! the entry, including same-length corrections and changes to clock alignment.
    use std::sync::{Arc, Weak};

    use super::*;

    #[derive(Clone)]
    pub struct SnapshotId(Weak<Session>);

    impl From<&Arc<Session>> for SnapshotId {
        fn from(session: &Arc<Session>) -> Self {
            Self(Arc::downgrade(session))
        }
    }

    impl PartialEq for SnapshotId {
        fn eq(&self, other: &Self) -> bool {
            self.0.ptr_eq(&other.0)
        }
    }

    #[derive(Default)]
    pub struct Cache<'a> {
        entry: Option<(Query<'a>, Scene<'a>)>,
    }

    impl<'a> Cache<'a> {
        /// Hold at most one result. Borrowing the inputs prevents identity reuse
        /// for as long as the cache can still return the corresponding scene.
        pub fn resolve(&mut self, query: Query<'a>) -> &Scene<'a> {
            if self
                .entry
                .as_ref()
                .is_none_or(|(old, _)| !same(old, &query))
            {
                self.entry = Some((query, query.resolve()));
            }
            &self.entry.as_ref().unwrap().1
        }
    }

    fn same(a: &Query<'_>, b: &Query<'_>) -> bool {
        a.entity == b.entity
            && a.revisions == b.revisions
            && a.time() == b.time()
            && a.primary == b.primary
            && a.policy == b.policy
            && a.bounds == b.bounds
            && a.session.map(std::ptr::from_ref) == b.session.map(std::ptr::from_ref)
            && a.latest.map(std::ptr::from_ref) == b.latest.map(std::ptr::from_ref)
            && a.model.map(std::ptr::from_ref) == b.model.map(std::ptr::from_ref)
    }
}
pub use cache::{Cache, SnapshotId};
mod evidence;
pub(crate) use evidence::Window;
mod motion {
    use std::{borrow::Cow, collections::BTreeMap};

    use glam::Mat4;
    use ozton_simulator::protocol::BodyPose;

    use super::*;
    use crate::reconstruction;

    /// Matrix from the sampled body frame to the chassis, in render coordinates.
    /// Apply the displayed chassis transform once, even on an interpolated frame.
    pub struct Motion<'a> {
        pub to_chassis: Mat4,
        pub bodies: Cow<'a, BTreeMap<String, BodyPose>>,
        pub axes: BTreeMap<String, reconstruction::Origin>,
    }

    impl<'a> Query<'a> {
        pub fn motion(&self) -> Value<Motion<'a>> {
            if self
                .revisions
                .recorded_model
                .is_some_and(|v| Some(v) != self.revisions.model)
            {
                return Err(Missing::IncompatibleModel);
            }
            if let Some(live) = self.latest {
                let pose = simulation::TruthPose3D::from(live.truth);
                return Ok(Sample {
                    value: Motion {
                        to_chassis: pose.world_transform().inverse(),
                        bodies: Cow::Borrowed(&live.bodies),
                        axes: BTreeMap::new(),
                    },
                    evidence: Evidence::live(simulation::BODY_POSES),
                });
            }
            let s = self.session()?;
            let recorded = self
                .batch(simulation::BODY_POSES, simulation::sim_bodies_at)
                .and_then(|sample| {
                    let mut evidence = sample.evidence;
                    let at = evidence.records[0].seconds;
                    let chassis =
                        pose::truth(s, at, self.policy).map_err(|_| Missing::Discontinuity)?;
                    if chassis.evidence.age_s > 0.
                        && chassis.evidence.origin != Origin::Interpolated
                    {
                        return Err(Missing::Discontinuity);
                    }
                    evidence.records.extend(chassis.evidence.records);
                    Ok(Sample {
                        value: Motion {
                            to_chassis: chassis.value.pose.world_transform().inverse(),
                            bodies: Cow::Owned(sample.value),
                            axes: BTreeMap::new(),
                        },
                        evidence,
                    })
                });
            if recorded.is_ok() || self.policy == Policy::Observed {
                return recorded;
            }
            let Some(model) = self.model else {
                return recorded.map_err(|e| {
                    if e == Missing::NoRecord {
                        Missing::NoModel
                    } else {
                        e
                    }
                });
            };
            let Some(frame) = model
                .kinematics(crate::replay::Frame::at(s, self.seconds).with_policy(self.policy))
                .map_err(|_| Missing::Invalid)?
            else {
                return recorded;
            };
            let mut evidence = Evidence::live("CAD");
            evidence.origin = Origin::Kinematics;
            evidence.records = frame.records;
            evidence.age_s = evidence
                .records
                .iter()
                .map(|r| self.seconds - r.seconds)
                .fold(0., f64::max);
            Ok(Sample {
                value: Motion {
                    to_chassis: Mat4::IDENTITY,
                    bodies: Cow::Owned(frame.bodies),
                    axes: frame.sources,
                },
                evidence,
            })
        }
    }
}
pub(crate) mod pose;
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
    /// A piece track can be present even when it has no sample at the cursor.
    pub supplies_pieces: bool,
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
        let supplies_pieces = self.latest.is_some()
            || self
                .session
                .is_some_and(|session| session.streams.contains_key(simulation::FIELD_OBJECTS));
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
            supplies_pieces,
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

impl Query<'_> {
    pub fn time(&self) -> f64 {
        self.latest
            .map_or(self.seconds, |v| v.truth.time_us as f64 * 1e-6)
    }

    fn session(&self) -> Result<&Session, Missing> {
        self.session.ok_or(Missing::NoRecord)
    }

    pub fn estimate(&self) -> Value<Pose> {
        let s = self.session()?;
        let read = |src| pose::estimate(s, self.time(), self.policy, src);
        match self.primary {
            Primary::Camera => read(Some(Source::Camera)),
            Primary::Fusion => read(Some(Source::Fusion)),
            Primary::Firmware => read(None),
            _ if s.latest("LOCALIZATION_REGISTER", self.time()).is_some() => read(None),
            _ => read(Some(Source::Camera)).or_else(|reason| {
                read(Some(Source::Fusion))
                    .map_err(|e| if e == Missing::NoRecord { reason } else { e })
            }),
        }
    }

    /// Metadata consumers need no mesh, body, score or piece decoding.
    pub fn primary_pose(&self) -> Value<Pose> {
        let truth = self.truth();
        let estimate = self.estimate();
        self.select(&truth, &estimate, &self.prediction(&estimate))
    }

    fn prediction(&self, estimate: &Value<Pose>) -> Value<Pose> {
        if self.policy != Policy::Predicted {
            return Err(Missing::Policy);
        }
        let sample = estimate.as_ref().map_err(|e| *e)?;
        pose::predict(self.session()?, self.time(), sample, self.bounds)
    }

    fn select(
        &self,
        truth: &Value<SessionTruth>,
        estimate: &Value<Pose>,
        prediction: &Value<Pose>,
    ) -> Value<Pose> {
        if self.primary == Primary::Truth || self.primary == Primary::Auto && truth.is_ok() {
            let t = truth.as_ref().map_err(|e| *e)?;
            let p = t.value.pose;
            return Ok(Sample {
                value: Pose {
                    x: p.x,
                    y: p.y,
                    h: p.heading,
                },
                evidence: t.evidence.clone(),
            });
        }
        prediction.clone().or_else(|_| estimate.clone())
    }

    pub fn truth(&self) -> Value<SessionTruth> {
        if let Some(live) = self.latest {
            let p = live.truth;
            return Ok(Sample {
                value: SessionTruth {
                    pose: p.into(),
                    colliding: p.colliding,
                    v_right_mps: p.vx_mps as f32,
                    v_fwd_mps: p.vy_mps as f32,
                    omega_radps: p.omega_radps as f32,
                    slip_left_mps: p.slip_left_mps as f32,
                    slip_right_mps: p.slip_right_mps as f32,
                },
                evidence: Evidence::live(simulation::TRUTH_POSE_STREAM),
            });
        }
        pose::truth(self.session()?, self.time(), self.policy)
    }

    fn reference(&self) -> Value<Pose> {
        let key = "LOCALIZATION_REGISTER";
        let row = self
            .session()?
            .latest(key, self.time())
            .ok_or(Missing::NoRecord)?;
        Ok(Sample {
            value: Pose::read_start(row).ok_or(Missing::Invalid)?,
            evidence: Evidence::recorded(key, row, self.time()),
        })
    }

    pub(crate) fn batch<T>(
        &self,
        key: &'static str,
        read: fn(&Session, f64) -> Option<T>,
    ) -> Value<T> {
        let s = self.session()?;
        let t = self.time();
        let row = evidence::Window::at(s, key, t, Policy::Observed)?.before;
        let value = read(s, t).ok_or(Missing::Invalid)?;
        let mut evidence = Evidence::recorded(key, row, t);
        let count = row.num("chunks").ok_or(Missing::Invalid)? as usize;
        if count > 1 {
            let indices = &s.streams[key];
            let end = indices.partition_point(|&i| s.rows[i].time.is_some_and(|v| v <= t));
            evidence.records = indices[end - count..end]
                .iter()
                .map(|&i| Record::from_row(&s.rows[i]))
                .collect();
        }
        Ok(Sample { value, evidence })
    }
}
