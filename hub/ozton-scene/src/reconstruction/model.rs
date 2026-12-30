use std::collections::BTreeMap;

use ozton_robot_model::{
    JointKind, SimRobotSpec, components::ComponentProfiles, spec::shafts::Member,
};
use ozton_simulator::protocol::BodyPose;

use super::{Origin, input::Inputs, track::Point};

pub(super) struct Model {
    pub robot: SimRobotSpec,
    groups: Vec<Vec<Member>>,
    home: Vec<f64>,
    pub passive: bool,
}

pub(super) struct State {
    pub axes: Vec<Option<Point>>,
    pub constraints: Vec<(usize, f64)>,
}

fn offer(slot: &mut Option<Point>, p: Point) {
    if slot.is_none_or(|old| {
        p.origin > old.origin || old.origin == Origin::Unknown && p.time > old.time
    }) {
        *slot = Some(p);
    }
}

impl Model {
    pub fn new(robot: &SimRobotSpec) -> Result<Self, String> {
        let (rigid, gears, chains) = robot.transmission();
        let groups = rigid.groups().ok_or("Conflicting transmission ratios")?;
        let home = robot
            .joints
            .iter()
            .map(|j| {
                robot
                    .components
                    .start_joints_rad
                    .get(&j.id)
                    .copied()
                    .unwrap_or_default()
            })
            .collect();
        let c = &robot.components;
        let passive = !c.cables.is_empty()
            || !c.slides.is_empty()
            || !c.springs.is_empty()
            || !c.rubber_bands.is_empty()
            || !gears.is_empty()
            || !chains.is_empty();
        Ok(Self {
            robot: robot.clone(),
            groups,
            home,
            passive,
        })
    }

    pub fn state(&self, input: &Inputs, time: f64) -> State {
        let mut axes: Vec<_> = input.direct.iter().map(|track| track.at(time)).collect();
        let mut priority = axes
            .iter()
            .map(|p| (p.is_some_and(|p| p.origin == Origin::Measured), false))
            .collect::<Vec<_>>();
        let mut driven = vec![false; axes.len()];
        for port in &input.ports {
            if !port.sensor && port.encoder.drive(time).is_some() {
                driven[port.joint] = true;
            }
            if let Some(mut p) = port.encoder.at(time) {
                if port.sensor && p.origin == Origin::Measured {
                    priority[port.joint].1 = true;
                }
                p.position += self.home[port.joint];
                offer(&mut axes[port.joint], p);
            }
        }
        // A command can spin wheels against a wall. Rolling without slip is
        // only useful when the entire train lacks better observations.
        for (index, mut p) in input.wheels.at(time) {
            p.position += self.home[index];
            offer(&mut axes[index], p);
        }
        let mut constraints = Vec::new();
        for group in &self.groups {
            // One independent velocity constraint per rigid train. The simulator
            // owns all backlash, slack, and other non-rigid connections.
            if group.iter().any(|m| driven[m.index]) {
                for m in group {
                    if axes[m.index].is_some_and(|p| p.origin == Origin::Predicted) {
                        axes[m.index] = None;
                    }
                }
            }
            let Some((seed, mut value)) = group
                .iter()
                .filter_map(|m| Some((m, axes[m.index]?)))
                .max_by_key(|(m, p)| (p.origin, priority[m.index]))
            else {
                continue;
            };
            value.position = self.limited(seed.index, value.position);
            if value.origin >= Origin::Derived {
                constraints.push((seed.index, value.position));
            }
            let travel = (value.position - self.home[seed.index]) / seed.ratio;
            for m in group {
                // Never replace a second independent measurement with a
                // gear-ratio estimate from another shaft.
                if let Some(observed) = &mut axes[m.index]
                    && observed.origin == Origin::Measured
                {
                    observed.position = self.limited(m.index, observed.position);
                    continue;
                }
                let mut p = value;
                p.position = self.limited(m.index, self.home[m.index] + travel * m.ratio);
                if m.index != seed.index {
                    p.origin = p.origin.min(Origin::Derived);
                }
                axes[m.index] = Some(p);
            }
        }
        State { axes, constraints }
    }

    fn limited(&self, index: usize, angle: f64) -> f64 {
        let JointKind::Revolute { limits_rad, .. } = self.robot.joints[index].kind;
        limits_rad.map_or(angle, |[a, b]| angle.clamp(a, b))
    }

    pub fn resolve(
        &self,
        input: &Inputs,
        time: f64,
        prediction: Option<&ComponentProfiles>,
        allow_prediction: bool,
    ) -> Result<super::Frame, String> {
        let mut coords = prediction.cloned().unwrap_or_else(|| ComponentProfiles {
            start_joints_rad: self.robot.components.start_joints_rad.clone(),
            start_free_bodies: self.robot.components.start_free_bodies.clone(),
            start_slides_m: self.robot.components.start_slides_m.clone(),
            ..Default::default()
        });
        let mut sources = BTreeMap::new();
        let mut records = vec![];
        let state = self.state(input, time);
        let fallback = if prediction.is_some() {
            Origin::Predicted
        } else {
            Origin::Unknown
        };
        for (joint, point) in self.robot.joints.iter().zip(state.axes) {
            let mut origin = fallback;
            if let Some(p) = point
                && (p.origin >= Origin::Derived
                    || allow_prediction && (p.origin != Origin::Unknown || prediction.is_none()))
            {
                records.extend(p.records.into_iter().flatten());
                origin = p.origin;
                coords.start_joints_rad.insert(joint.id.clone(), p.position);
            }
            sources.insert(joint.id.clone(), origin);
        }
        for (id, track) in &input.slides {
            let mut origin = fallback;
            if let Some(p) = track.at(time)
                && (p.origin >= Origin::Derived
                    || allow_prediction && (p.origin != Origin::Unknown || prediction.is_none()))
            {
                let [lo, hi] = self.robot.slide_limits(id).map_err(|e| e.to_string())?;
                coords
                    .start_slides_m
                    .insert(id.clone(), p.position.clamp(lo, hi));
                records.extend(p.records.into_iter().flatten());
                origin = p.origin;
            }
            sources.insert(id.clone(), origin);
        }
        let poses = self.robot.poses_for(&coords).map_err(|e| e.to_string())?;
        let bodies = poses
            .into_iter()
            .map(|(id, p)| {
                (
                    id,
                    BodyPose {
                        position_m: p.translation.to_array().map(|x| x as f32),
                        rotation_xyzw: p.rotation.to_array().map(|x| x as f32),
                        cable_segments: Default::default(),
                        tread_patches: vec![],
                        rubber_band_loops: Default::default(),
                    },
                )
            })
            .collect();
        records.sort_unstable_by_key(|r| r.line);
        records.dedup();
        Ok(super::Frame {
            records,
            bodies,
            sources,
            issue: None,
        })
    }
}
