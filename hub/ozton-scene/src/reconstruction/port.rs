use std::f64::consts::TAU;

use ozton_analysis::log::Row;
use ozton_robot_model::{MotorState, SensorKind, SimRobotSpec};

use super::track::{Drive, Encoder};
pub(super) struct Port {
    pub joint: usize,
    pub number: u8,
    pub sensor: bool,
    reversed: bool,
    mount: bool,
    scale: f64,
    max_speed: f64,
    pub packed_at: Option<f64>,
    pub encoder: Encoder,
}

impl Port {
    pub fn observe(&mut self, time: f64, position: f64, velocity: f64, reverse: bool) {
        let factor = self.scale * MotorState::shaft_direction(reverse, self.mount);
        self.encoder.observe(
            time,
            position * factor,
            velocity * factor,
            reverse,
            self.max_speed,
        );
    }

    pub fn legacy(&mut self, time: f64, row: &Row) {
        self.encoder.legacy = true;
        let num = |name| row.num(name).filter(|n| n.is_finite());
        if self.sensor {
            self.observe(
                time,
                num("raw_position_deg").unwrap_or(f64::NAN).to_radians(),
                num("raw_velocity_dps").unwrap_or(f64::NAN).to_radians(),
                self.reversed,
            );
            return;
        }
        self.observe(
            time,
            num("position_deg").unwrap_or(f64::NAN).to_radians(),
            num("rpm").unwrap_or(f64::NAN) * TAU / 60.,
            self.reversed,
        );
        let drive =
            num("measured_v")
                .map(Drive::Voltage)
                .or_else(|| match row.text("command_mode") {
                    "voltage" => Some(Drive::Voltage(num("request_v")?)),
                    "velocity" => Some(Drive::Velocity(num("request_rpm")?)),
                    "position" => Some(Drive::Position(
                        num("request_deg")? / 360.,
                        num("request_rpm")?,
                    )),
                    "brake" => Some(Drive::Brake),
                    _ => None,
                });
        if let Some(drive) = drive {
            self.encoder.command(time, drive, self.reversed);
        }
    }
}

pub(super) fn bindings(robot: &SimRobotSpec) -> Vec<Port> {
    let joint = |id: &str| robot.joints.iter().position(|j| j.id == id);
    let motors = robot.motors.iter().filter_map(|m| {
        Some(Port {
            joint: joint(m.joint_id.as_ref()?)?,
            number: m.port,
            sensor: false,
            reversed: m.firmware_reversed,
            mount: m.reversed,
            scale: 1.,
            max_speed: m.gearset.max_rpm() * TAU / 60.,
            packed_at: None,
            encoder: Encoder::default(),
        })
    });
    let sensors = robot.sensors.iter().filter_map(|s| {
        let SensorKind::Rotation {
            joint_id,
            revs_per_rad,
        } = &s.kind
        else {
            return None;
        };
        if !revs_per_rad.is_finite() || *revs_per_rad == 0. {
            return None;
        }
        Some(Port {
            joint: joint(joint_id)?,
            number: s.port,
            sensor: true,
            // The mount sets raw polarity. Only packed samples carry an
            // independent SDK reversal flag. Legacy ROTATION rows are raw.
            reversed: false,
            mount: s.reversed,
            scale: 1. / (TAU * revs_per_rad),
            max_speed: 0.,
            packed_at: None,
            encoder: Encoder::default(),
        })
    });

    sensors.chain(motors).collect()
}
