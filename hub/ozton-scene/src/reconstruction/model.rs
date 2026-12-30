use std::collections::BTreeMap;

use ozton_log::{JointSource, JointUnit};
use ozton_robot_model::{
    JointKind, SimRobotSpec, components::ComponentProfiles, spec::shafts::Member,
};
use ozton_simulator::protocol::BodyPose;

use super::{Origin, input::Inputs, track::Point};

pub(super) struct Model {
    pub robot: SimRobotSpec,
    groups: Vec<Vec<Member>>,
    home: Vec<f64>,
}

pub(super) struct State {
    pub axes: Vec<Option<Point>>,
    pub slides: BTreeMap<String, Point>,
    priority: Vec<(bool, bool)>,
}

impl Model {
    pub fn new(robot: &SimRobotSpec) -> Result<Self, String> {
        let (rigid, _, _) = robot.transmission();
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
        Ok(Self {
            robot: robot.clone(),
            groups,
            home,
        })
    }

    fn empty_state(&self) -> State {
        State {
            axes: vec![None; self.robot.joints.len()],
            priority: vec![(false, false); self.robot.joints.len()],
            slides: BTreeMap::new(),
        }
    }

    fn joint_index(&self, name: &str) -> Option<usize> {
        let joints = &self.robot.joints;
        joints
            .iter()
            .position(|joint| joint.id == name)
            .or_else(|| {
                let mut matches = joints
                    .iter()
                    .enumerate()
                    .filter(|(_, joint)| joint.name == name);
                let (index, _) = matches.next()?;
                matches.next().is_none().then_some(index)
            })
    }

    pub fn observations(&self, input: &Inputs, frame: crate::replay::Frame<'_>) -> State {
        let mut state = self.empty_state();
        // Robot and reference observations can share an axis name. Prefer the
        // robot measurement regardless of the session's stream ordering.
        for sample in frame.joint_samples() {
            let joint = sample.value;
            let point = Point {
                time: frame.seconds,
                position: joint.position,
                origin: Origin::Measured,
                segment: 0,
                records: [
                    sample.evidence.records.first().copied(),
                    sample.evidence.records.get(1).copied(),
                ],
            };
            match joint.unit {
                JointUnit::Radians => {
                    if let Some(index) = self.joint_index(joint.name)
                        && (joint.source == JointSource::Robot || state.axes[index].is_none())
                    {
                        state.axes[index] = Some(point);
                        state.priority[index].0 = true;
                    }
                }
                JointUnit::Metres => {
                    if self.robot.components.slides.contains_key(joint.name)
                        && (joint.source == JointSource::Robot
                            || !state.slides.contains_key(joint.name))
                    {
                        state.slides.insert(joint.name.to_owned(), point);
                    }
                }
            }
        }
        for port in &input.ports {
            if let Some(mut point) = port.encoder.at(frame.seconds)
                && point.origin >= Origin::Derived
            {
                if port.sensor && point.origin == Origin::Measured {
                    state.priority[port.joint].1 = true;
                }
                let axis = &mut state.axes[port.joint];
                if axis.is_none_or(|old| point.origin > old.origin) {
                    point.position += self.home[port.joint];
                    *axis = Some(point);
                }
            }
        }
        state
    }

    pub fn rolling(&self, wheels: &super::wheels::Wheels) -> State {
        let mut state = self.empty_state();
        for (index, position) in wheels.angles() {
            state.axes[index] = Some(Point {
                position: self.home[index] + position,
                origin: Origin::Predicted,
                records: [None; 2],
                time: 0.,
                segment: 0,
            });
        }
        state
    }

    fn apply_transmission(&self, state: &mut State) {
        let State { axes, priority, .. } = state;
        for group in &self.groups {
            let Some((seed, mut value)) = group
                .iter()
                .filter_map(|m| Some((m, axes[m.index]?)))
                .max_by_key(|(m, p)| (p.origin, priority[m.index]))
            else {
                continue;
            };
            value.position = self.limited(seed.index, value.position);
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
    }

    fn limited(&self, index: usize, angle: f64) -> f64 {
        let JointKind::Revolute { limits_rad, .. } = self.robot.joints[index].kind;
        limits_rad.map_or(angle, |[a, b]| angle.clamp(a, b))
    }

    pub fn resolve(&self, mut state: State) -> Result<super::Frame, String> {
        self.apply_transmission(&mut state);
        let mut coords = ComponentProfiles {
            start_joints_rad: self.robot.components.start_joints_rad.clone(),
            start_free_bodies: self.robot.components.start_free_bodies.clone(),
            start_slides_m: self.robot.components.start_slides_m.clone(),
            ..Default::default()
        };
        let mut sources = BTreeMap::new();
        let mut records = vec![];
        for (joint, point) in self.robot.joints.iter().zip(state.axes) {
            sources.insert(
                joint.id.clone(),
                point.map_or(Origin::Unknown, |p| p.origin),
            );
            if let Some(point) = point {
                records.extend(point.records.into_iter().flatten());
                coords
                    .start_joints_rad
                    .insert(joint.id.clone(), point.position);
            }
        }
        for id in self.robot.components.slides.keys() {
            let point = state.slides.get(id);
            sources.insert(id.clone(), point.map_or(Origin::Unknown, |p| p.origin));
            if let Some(point) = point {
                let [lo, hi] = self.robot.slide_limits(id).map_err(|e| e.to_string())?;
                coords
                    .start_slides_m
                    .insert(id.clone(), point.position.clamp(lo, hi));
                records.extend(point.records.into_iter().flatten());
            }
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
        })
    }
}
