//! Validation for [`SimRobotSpec`], enforcing mandatory Brain + Battery and explicit constraints.

use std::collections::BTreeSet;

use super::{
    ConnectionKind, JointKind, SIM_SPEC_SCHEMA_VERSION, SensorKind, SimRobotSpec, SpecError,
};

impl SimRobotSpec {
    pub fn validate(&self) -> Result<(), SpecError> {
        self.validate_with_hulls(&mut ozton_rigid_body::HullCache::default())
    }
    pub fn validate_with_hulls(
        &self,
        hulls: &mut ozton_rigid_body::HullCache,
    ) -> Result<(), SpecError> {
        if self.schema_version != SIM_SPEC_SCHEMA_VERSION {
            return Err(SpecError::Validation(format!(
                "unsupported schema_version {} (expected {SIM_SPEC_SCHEMA_VERSION})",
                self.schema_version
            )));
        }
        for body in &self.bodies {
            for (index, c) in body.colliders.iter().enumerate() {
                if matches!(c.shape, super::ColliderShape::ConvexPoints { .. })
                    && hulls
                        .builder(&c.shape, rapier3d_f64::prelude::Pose::IDENTITY)
                        .is_none()
                {
                    return Err(SpecError::Validation(format!(
                        "invalid convex hull on body '{}' collider {index} occurrence {:?}",
                        body.id, c.occurrence
                    )));
                }
            }
        }
        self.components.validate(self)?;
        if self.name.trim().is_empty() {
            return Err(SpecError::Validation("robot name must not be empty".into()));
        }
        if !self.physics.mass_kg.is_finite() || self.physics.mass_kg <= 0.0 {
            return Err(SpecError::Validation(
                "physics.mass_kg must be positive".into(),
            ));
        }

        let brain = self.brain.as_ref().ok_or_else(|| {
            SpecError::Validation(
                "robot requires a V5 Brain/Cortex (add one in Onshape CAD or enable Brain in overrides)"
                    .into(),
            )
        })?;
        let battery = self.battery.as_ref().ok_or_else(|| {
            SpecError::Validation(
                "robot requires a V5 Battery (add one in Onshape CAD or enable Battery in overrides)"
                    .into(),
            )
        })?;
        battery.model().validate()?;

        if let Some(screen) = brain.screen() {
            let dot =
                |a: [f64; 3], b: [f64; 3]| a.into_iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
            let [rx, ry, rz] = screen.right_axis;
            let [dx, dy, dz] = screen.down_axis;
            let opposite_normal = [ry * dz - rz * dy, rz * dx - rx * dz, rx * dy - ry * dx];
            if !self.bodies.iter().any(|body| body.id == screen.body_id)
                || !screen.center_m.into_iter().all(f64::is_finite)
                || ![screen.width_m, screen.height_m]
                    .into_iter()
                    .all(|v| v.is_finite() && v > 0.0)
                || ![screen.right_axis, screen.down_axis, screen.normal_axis]
                    .into_iter()
                    .all(|axis| (dot(axis, axis) - 1.0).abs() < 1e-3)
                || (dot(opposite_normal, screen.normal_axis) + 1.0).abs() >= 1e-3
            {
                return Err(SpecError::Validation(
                    "invalid Brain screen body, dimensions, or frame".into(),
                ));
            }
        }

        let body_ids: BTreeSet<&str> = self.bodies.iter().map(|b| b.id.as_str()).collect();
        let joint_ids: BTreeSet<&str> = self.joints.iter().map(|j| j.id.as_str()).collect();

        if body_ids.len() != self.bodies.len() || joint_ids.len() != self.joints.len() {
            return Err(SpecError::Validation("duplicate body or joint ID".into()));
        }
        for (id, path) in [
            (&brain.body_id, &brain.occurrence),
            (&battery.body_id, &battery.occurrence),
        ] {
            if id
                .as_ref()
                .is_some_and(|id| !body_ids.contains(id.as_str()))
                || (!path.is_empty() && id.is_none())
            {
                return Err(SpecError::Validation(
                    "missing body for installed power device".into(),
                ));
            }
        }
        for j in &self.joints {
            if !body_ids.contains(j.parent_body.as_str())
                || !body_ids.contains(j.child_body.as_str())
            {
                return Err(SpecError::Validation(format!(
                    "joint '{}' references missing rigid body",
                    j.id
                )));
            }
            let JointKind::Revolute { axis, .. } = j.kind;
            let n2 = axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2];
            if !n2.is_finite() || n2 < 1e-6 {
                return Err(SpecError::Validation(format!(
                    "revolute joint '{}' has invalid axis",
                    j.id
                )));
            }
        }

        let mut assigned_ports = [false; 21];
        for m in &self.motors {
            if !(1..=21).contains(&m.port) {
                return Err(SpecError::Validation(format!(
                    "motor '{}' references invalid smart port {}",
                    m.id, m.port
                )));
            }
            if std::mem::replace(&mut assigned_ports[usize::from(m.port - 1)], true) {
                return Err(SpecError::Validation(format!(
                    "multiple devices assigned to smart port {}",
                    m.port
                )));
            }
            if let Some(jid) = &m.joint_id
                && !joint_ids.contains(jid.as_str())
            {
                return Err(SpecError::Validation(format!(
                    "motor '{}' references missing revolute joint '{jid}'",
                    m.id
                )));
            }
        }

        for s in &self.sensors {
            if !body_ids.contains(s.body_id.as_str()) {
                return Err(SpecError::Validation(format!(
                    "sensor {} has no body {}",
                    s.id, s.body_id
                )));
            }
            if !(1..=21).contains(&s.port) {
                return Err(SpecError::Validation(format!(
                    "sensor '{}' references invalid smart port {}",
                    s.id, s.port
                )));
            }
            if std::mem::replace(&mut assigned_ports[usize::from(s.port - 1)], true) {
                return Err(SpecError::Validation(format!(
                    "multiple devices assigned to smart port {}",
                    s.port
                )));
            }
            if let SensorKind::Rotation { joint_id, .. } = &s.kind
                && !joint_id.is_empty()
                && !joint_ids.contains(joint_id.as_str())
            {
                return Err(SpecError::Validation(format!(
                    "rotation sensor '{}' references missing revolute joint '{joint_id}'",
                    s.id
                )));
            }
        }

        let mut ids = BTreeSet::new();
        for c in &self.connections {
            if !ids.insert(&c.id)
                || matches!(c.kind,ConnectionKind::Chain{slack_rad,..} if !slack_rad.is_finite() || slack_rad<0.0)
            {
                return Err(SpecError::Validation(format!(
                    "duplicate connection or invalid slack on {}",
                    c.id
                )));
            }
            if !joint_ids.contains(c.joint_a.as_str()) || !joint_ids.contains(c.joint_b.as_str()) {
                return Err(SpecError::Validation(format!(
                    "gear relation '{}' references missing revolute joint",
                    c.id
                )));
            }
            if c.joint_a == c.joint_b {
                return Err(SpecError::Validation(format!(
                    "gear relation '{}' cannot relate a joint to itself",
                    c.id
                )));
            }
            if !c.efficiency.is_finite() || c.efficiency <= 0.0 || c.efficiency > 1.0 {
                return Err(SpecError::Validation(format!(
                    "gear relation '{}' has invalid efficiency {}",
                    c.id, c.efficiency
                )));
            }
            match c.kind {
                ConnectionKind::GearRelation { ratio_b_per_a, .. }
                | ConnectionKind::Chain { ratio_b_per_a, .. }
                    if !ratio_b_per_a.is_finite() || ratio_b_per_a.abs() < 1e-9 =>
                {
                    return Err(SpecError::Validation(format!(
                        "relation '{}' has invalid ratio",
                        c.id
                    )));
                }
                _ => {}
            }
        }

        if self.transmission().0.groups().is_none() {
            return Err(SpecError::Validation(
                "conflicting rigid gear ratios".into(),
            ));
        }
        Ok(())
    }
}
