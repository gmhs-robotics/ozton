//! Resolve Smart Ports once through the same wiring used to build the world.
use ozton_analysis::{
    log::{Row, Session},
    mechanism_playback,
};
use ozton_log::{JointUnit, shaft};
use ozton_robot_model::SimRobotSpec;

use super::{
    Origin,
    port::{self, Port},
    track::{Drive, Point, Track},
    wheels::Wheels,
};

pub fn relevant(stream: &str) -> bool {
    matches!(
        stream.split(' ').next(),
        Some(
            "SHAFTS"
                | "MOTOR"
                | "ROTATION"
                | "JOINT_POSITION"
                | "ROBOT_POSE"
                | "MOTION_STEP"
                | "PATH_TICK"
                | "LOCALIZATION_REGISTER"
                | "TELEMETRY_GAP"
        )
    )
}

pub(super) struct Inputs {
    pub ports: Vec<Port>,
    pub wheels: Wheels,
    pub direct: Vec<Track>,
    pub slides: std::collections::BTreeMap<String, Track>,
    pub start: Option<f64>,
    pub needs_drive: bool,
    pose: Option<String>,
}

impl Inputs {
    pub fn new(robot: &SimRobotSpec, session: &Session) -> Self {
        let pose = [
            "ROBOT_POSE [source=truth]",
            "ROBOT_POSE [source=robot]",
            "MOTION_STEP",
            "PATH_TICK",
            "ROBOT_POSE [source=fusion]",
            "ROBOT_POSE [source=camera]",
        ]
        .into_iter()
        .find(|s| session.streams.contains_key(*s));
        Self {
            ports: port::bindings(robot),
            wheels: Wheels::new(robot),
            direct: robot.joints.iter().map(|_| Track::default()).collect(),
            slides: robot
                .components
                .slides
                .keys()
                .map(|id| (id.clone(), Track::default()))
                .collect(),
            start: None,
            needs_drive: false,
            pose: pose.map(String::from),
        }
    }

    pub fn append(&mut self, robot: &SimRobotSpec, row: &Row, clockwise: bool) {
        let Some(time) = row.time else { return };
        match row.kind.as_str() {
            "LOCALIZATION_REGISTER" => self.wheels.reset(),
            "TELEMETRY_GAP" => {
                self.wheels.reset();
                for track in self.direct.iter_mut().chain(self.slides.values_mut()) {
                    track.invalidate(time);
                }
                for port in &mut self.ports {
                    port.encoder.invalidate(time);
                    port.packed_at = None;
                }
            }
            "ROBOT_POSE" | "MOTION_STEP" | "PATH_TICK" => {
                if self.pose.is_none() {
                    self.pose = Some(row.identity());
                }
                if self.pose.as_deref() == Some(&row.identity()) {
                    self.wheels
                        .observe(row, time, clockwise && row.pose_role() != Some("truth"));
                }
            }
            shaft::KIND => {
                for s in shaft::samples(row.bytes(shaft::FIELD).unwrap_or_default()) {
                    let Some(port) = self
                        .ports
                        .iter_mut()
                        .find(|p| p.number == s.port && p.sensor == s.rotation_sensor)
                    else {
                        continue;
                    };
                    self.start.get_or_insert(time);
                    port.packed_at = Some(time);
                    port.encoder.legacy = false;
                    port.observe(time, s.position.into(), s.velocity.into(), s.reversed);
                    port.encoder.mark(row);
                    if s.voltage.is_finite() && !s.rotation_sensor {
                        self.needs_drive |= !s.position.is_finite() && !s.velocity.is_finite();
                        port.encoder
                            .command(time, Drive::Voltage(s.voltage.into()), s.reversed);
                    }
                }
            }
            "MOTOR" | "ROTATION" => {
                if let Some(port) = self.ports.iter_mut().find(|p| {
                    Some(f64::from(p.number)) == row.num("port")
                        && p.sensor == (row.kind == "ROTATION")
                }) {
                    if port
                        .packed_at
                        .is_some_and(|last| time - last <= mechanism_playback::MAX_GAP_S)
                    {
                        return;
                    }
                    self.start.get_or_insert(time);
                    port.legacy(time, row);
                    port.encoder.mark(row);
                    self.needs_drive |= port.encoder.drive(time).is_some()
                        && port
                            .encoder
                            .at(time)
                            .is_none_or(|p| p.origin == Origin::Unknown);
                }
            }
            "JOINT_POSITION" => {
                let Some(j) = mechanism_playback::read_joint(row) else {
                    return;
                };
                let track = match j.unit {
                    JointUnit::Radians => robot
                        .joints
                        .iter()
                        .position(|x| x.id == j.name)
                        .or_else(|| {
                            robot.joints.iter().position(|x| {
                                x.name == j.name
                                    && robot.joints.iter().filter(|y| y.name == j.name).count() == 1
                            })
                        })
                        .map(|i| &mut self.direct[i]),
                    JointUnit::Metres => self.slides.get_mut(j.name),
                };
                if let Some(track) = track {
                    self.start.get_or_insert(time);
                    track.push(Point {
                        time,
                        position: j.position,
                        origin: Origin::Measured,
                        segment: 0,
                        records: [Some(crate::resolution::Record::from_row(row)), None],
                    });
                }
            }
            _ => {}
        }
    }
}
