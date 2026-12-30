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
                if chassis.evidence.age_s > 0. && chassis.evidence.origin != Origin::Interpolated {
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
