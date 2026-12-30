//! Resolve Smart Ports once through the same wiring used to build the world.
use ozton_analysis::{log::Row, mechanism_playback};
use ozton_log::shaft;
use ozton_robot_model::SimRobotSpec;

use super::port::{self, Port};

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
}

impl Inputs {
    pub fn new(robot: &SimRobotSpec) -> Self {
        Self {
            ports: port::bindings(robot),
        }
    }

    pub fn append(&mut self, row: &Row) {
        let Some(time) = row.time else { return };
        match row.kind.as_str() {
            "TELEMETRY_GAP" => {
                for port in &mut self.ports {
                    port.encoder.invalidate(time);
                    port.packed_at = None;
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
                    port.packed_at = Some(time);
                    port.encoder.legacy = false;
                    port.observe(time, s.position.into(), s.velocity.into(), s.reversed);
                    port.encoder.mark(row);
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
                    port.legacy(time, row);
                    port.encoder.mark(row);
                }
            }
            _ => {}
        }
    }
}
