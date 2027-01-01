//! Minimal projection of the Hub's effective joints and gear assignments.
use std::collections::BTreeMap;

use serde::{Deserialize, Deserializer};

use super::{DescriptionError, invalid};
use crate::shafts::ShaftGraph;

#[derive(Deserialize, Default)]
#[serde(default)]
pub(in crate::assembly) struct Mechanism {
    joints: Vec<Joint>,
    gear_relations: Vec<Relation>,
    motors: Vec<MountedPart>,
    sensors: Vec<MountedPart>,
}

#[derive(Deserialize)]
struct Joint {
    id: String,
    child_body: String,
}

#[derive(Deserialize)]
struct Relation {
    id: String,
    joint_a: String,
    joint_b: String,
    ratio_b_per_a: f64,
    reverse_direction: bool,
}

#[derive(Deserialize)]
struct MountedPart {
    id: String,
    auto_revolute_joint_id: Option<String>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
pub(in crate::assembly) struct Assignments {
    motor_assignments: BTreeMap<String, Assignment>,
    sensor_overrides: BTreeMap<String, Assignment>,
    gear_relations: BTreeMap<String, RatioOverride>,
    components: Components,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Components {
    chains: BTreeMap<String, serde::de::IgnoredAny>,
}

#[derive(Deserialize)]
struct Assignment {
    #[serde(default, deserialize_with = "explicit_joint")]
    joint_id: Option<Option<String>>,
}

// A missing field follows CAD. A JSON null explicitly detaches the part.
fn explicit_joint<'de, D: Deserializer<'de>>(d: D) -> Result<Option<Option<String>>, D::Error> {
    Option::deserialize(d).map(Some)
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct RatioOverride {
    ratio_b_per_a: Option<f64>,
    reverse_direction: Option<bool>,
    disabled: bool,
}

#[derive(Clone, Copy)]
pub(super) struct Shaft {
    pub group: usize,
    pub ratio: f64,
}

pub(super) struct Transmission<'a> {
    mechanism: &'a Mechanism,
    assignments: &'a Assignments,
    shafts: BTreeMap<&'a str, Shaft>,
}

impl<'a> Transmission<'a> {
    pub fn new(m: &'a Mechanism, a: &'a Assignments) -> Result<Self, DescriptionError> {
        let mut graph = ShaftGraph::new(m.joints.len());
        let indices: BTreeMap<_, _> = m
            .joints
            .iter()
            .enumerate()
            .map(|(i, j)| (j.id.as_str(), i))
            .collect();
        if indices.len() != m.joints.len() {
            return Err(invalid("duplicate CAD joint"));
        }
        for r in &m.gear_relations {
            let change = a.gear_relations.get(&r.id);
            if change.is_some_and(|c| c.disabled) {
                continue;
            }
            let speed = change
                .and_then(|c| c.ratio_b_per_a)
                .unwrap_or(r.ratio_b_per_a);
            let same = a.components.chains.contains_key(&r.id)
                || change
                    .and_then(|c| c.reverse_direction)
                    .unwrap_or(r.reverse_direction);
            let [Some(&i), Some(&j)] = [&r.joint_a, &r.joint_b].map(|id| indices.get(id.as_str()))
            else {
                return Err(invalid(format!("unknown joint on gear relation {}", r.id)));
            };
            let ratio = crate::shafts::signed_ratio(speed, same)
                .ok_or_else(|| invalid(format!("invalid ratio on gear relation {}", r.id)))?;
            graph.connect(i, j, ratio, 1.);
        }
        let mut shafts = BTreeMap::new();
        for (group, members) in graph
            .groups()
            .ok_or_else(|| invalid("inconsistent gear ratios in CAD"))?
            .into_iter()
            .enumerate()
        {
            for member in members {
                shafts.insert(
                    m.joints[member.index].id.as_str(),
                    Shaft {
                        group,
                        ratio: member.ratio,
                    },
                );
            }
        }
        Ok(Self {
            mechanism: m,
            assignments: a,
            shafts,
        })
    }

    pub fn wheel(&self, body: &str) -> Option<Shaft> {
        let mut joints = self
            .mechanism
            .joints
            .iter()
            .filter(|j| j.child_body == body);
        let joint = joints.next()?;
        if joints.next().is_some() {
            return None;
        }
        self.shafts.get(joint.id.as_str()).copied()
    }

    pub fn part(
        &self,
        id: &str,
        motor: bool,
        attachment: &super::Attachment,
    ) -> Result<Option<Shaft>, DescriptionError> {
        let (overrides, parts) = if motor {
            (&self.assignments.motor_assignments, &self.mechanism.motors)
        } else {
            (&self.assignments.sensor_overrides, &self.mechanism.sensors)
        };
        let joint = match attachment {
            super::Attachment::Unmodeled => None,
            super::Attachment::Surveyed { joint, .. } => joint.as_deref(),
            super::Attachment::Cad => match overrides.get(id).and_then(|a| a.joint_id.as_ref()) {
                Some(joint) => joint.as_deref(),
                None => parts
                    .iter()
                    .find(|p| p.id == id)
                    .and_then(|p| p.auto_revolute_joint_id.as_deref()),
            },
        };
        joint
            .map(|j| {
                self.shafts
                    .get(j)
                    .copied()
                    .ok_or_else(|| invalid(format!("missing joint {j} for {id}")))
            })
            .transpose()
    }
}
