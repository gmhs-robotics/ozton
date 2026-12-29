//! Forward kinematics in the unmodified CAD reference frame.
use std::collections::BTreeMap;

use ozton_rigid_body::pose;
use rapier3d_f64::prelude::{Pose, Rotation, Vector};

use crate::{
    JointKind, ModelError, SimRobotSpec,
    components::mechanical::cable::route::{connector, position},
};

impl SimRobotSpec {
    pub fn slide_limits(&self, id: &str) -> Result<[f64; 2], ModelError> {
        let slide = self
            .components
            .slides
            .get(id)
            .ok_or_else(|| format!("Missing guide {id}"))?;
        slide.validate(self)?;
        let at = |s: &str| connector(self, s).map(|c| position(self, c));
        let base = at(&slide.lower)?;
        let axis = at(&slide.upper)? - base;
        let travel = (at(&slide.carriage)? - base).dot(axis.normalize());
        Ok([-travel, axis.length() - travel])
    }

    /// Resolve a joint edit through the rigid gear train, in CAD-relative radians.
    pub fn joint_edit(&self, id: &str, angle: f64) -> Result<BTreeMap<String, f64>, ModelError> {
        let seed = self
            .joints
            .iter()
            .position(|j| j.id == id)
            .ok_or("Missing joint")?;
        let mut graph = super::shafts::ShaftGraph::new(self.joints.len());
        for c in &self.connections {
            if !matches!(c.kind, crate::ConnectionKind::GearRelation { .. }) {
                continue;
            }
            let [Some(a), Some(b)] =
                [&c.joint_a, &c.joint_b].map(|id| self.joints.iter().position(|j| j.id == *id))
            else {
                continue;
            };
            if let Some(ratio) = c.kind.signed_ratio_b_per_a() {
                graph.connect(a, b, ratio, c.efficiency);
            }
        }
        let members = graph.relative_to(seed).ok_or("Conflicting gear ratios")?;
        Ok(members
            .into_iter()
            .map(|m| (self.joints[m.index].id.clone(), angle * m.ratio))
            .collect())
    }

    /// Transform each moving subtree about its joint anchor. The imported body
    /// frames remain the source of mesh bindings, hinge zeroes and collision fits.
    pub fn starting_poses(&self) -> Result<BTreeMap<String, Pose>, ModelError> {
        let profiles = &self.components;
        if profiles.start_joints_rad.is_empty()
            && profiles.start_slides_m.is_empty()
            && profiles.start_free_bodies.is_empty()
        {
            return Ok(BTreeMap::new());
        }
        self.poses_for(profiles)
    }

    /// Evaluate CAD-relative coordinates, including nested slides and free roots.
    /// The mechanical topology always belongs to the compiled robot.
    pub fn poses_for(
        &self,
        profiles: &crate::components::ComponentProfiles,
    ) -> Result<BTreeMap<String, Pose>, ModelError> {
        let rest: BTreeMap<_, _> = self
            .bodies
            .iter()
            .map(|b| {
                (
                    b.id.as_str(),
                    pose(b.initial_pos_local_m, b.initial_quat_xyzw),
                )
            })
            .collect();
        let mut edges = vec![];
        for id in profiles.start_joints_rad.keys() {
            if !self.joints.iter().any(|j| j.id == *id) {
                return Err(format!("Missing starting joint {id}").into());
            }
        }
        for j in &self.joints {
            let JointKind::Revolute { axis, limits_rad } = j.kind;
            let angle = profiles.start_joints_rad.get(&j.id).copied().unwrap_or(0.);
            if !angle.is_finite() || limits_rad.is_some_and(|[a, b]| angle < a || angle > b) {
                return Err(format!("{} is outside its travel", j.name).into());
            }
            let parent = rest
                .get(j.parent_body.as_str())
                .ok_or("Missing joint parent")?;
            let pivot = parent.transform_point(j.parent_anchor_m.into());
            let q =
                Rotation::from_axis_angle(parent.rotation * Vector::from(axis).normalize(), angle);
            edges.push((
                j.parent_body.as_str(),
                j.child_body.as_str(),
                Pose::from_parts(pivot - q * pivot, q),
            ));
        }
        for id in profiles.start_slides_m.keys() {
            self.slide_limits(id)?;
        }
        for (id, slide) in &self.components.slides {
            let [a, b] = self.slide_limits(id)?;
            let d = profiles.start_slides_m.get(id).copied().unwrap_or(0.);
            if !d.is_finite() || d < a - 1e-9 || d > b + 1e-9 {
                return Err(format!("{id} is outside its travel").into());
            }
            let start = connector(self, &slide.lower)?;
            let axis = position(self, connector(self, &slide.upper)?) - position(self, start);
            edges.push((
                start.body_id.as_str(),
                connector(self, &slide.carriage)?.body_id.as_str(),
                Pose::from_parts(axis.normalize() * d, Rotation::IDENTITY),
            ));
        }
        let mut transforms: BTreeMap<_, _> = rest
            .keys()
            .filter(|id| !edges.iter().any(|(_, child, _)| child == *id))
            .map(|id| (*id, Pose::IDENTITY))
            .collect();
        for (id, p) in &profiles.start_free_bodies {
            let key = id.as_str();
            if !transforms.contains_key(key)
                || self.bodies.iter().any(|b| b.id == *id && b.is_chassis)
                || !Vector::from(p.position_m).is_finite()
                || !Rotation::from_array(p.rotation_xyzw).is_normalized()
            {
                return Err(format!("Invalid starting position for free body {id}").into());
            }
            transforms.insert(
                key,
                pose(p.position_m, p.rotation_xyzw) * rest[key].inverse(),
            );
        }
        while !edges.is_empty() {
            let n = edges.len();
            let mut pending = Vec::new();
            for (parent, child, delta) in edges {
                if let Some(&p) = transforms.get(parent) {
                    if transforms.insert(child, p * delta).is_some() {
                        return Err("Starting pose requires one parent per joint".into());
                    }
                } else {
                    pending.push((parent, child, delta));
                }
            }
            if pending.len() == n {
                return Err("Starting pose contains a closed joint loop".into());
            }
            edges = pending;
        }
        Ok(rest
            .into_iter()
            .map(|(id, p)| (id.to_owned(), transforms[id] * p))
            .collect())
    }
}
