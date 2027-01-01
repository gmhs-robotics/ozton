use std::collections::BTreeMap;

use nalgebra::DVector;
use ozton_log::shaft;
use ozton_simulator::{MotorBrakeMode, MotorControlMode, MotorState, PhysicsWorld, SimRobotSpec};

use super::{run::wrap, Run};
use crate::log::Row;

#[derive(Clone, Copy)]
struct Reading {
    mode: MotorControlMode,
    brake: MotorBrakeMode,
    demand: i32,
    rpm: f64,
    position_rev: Option<f64>,
    volts: Option<f64>,
}

impl Reading {
    fn read(row: &Row) -> Option<Self> {
        if ["over_temp", "current_limited"]
            .iter()
            .any(|key| row.flag(key) == Some(true))
        {
            return None;
        }
        let (mode, demand) = match (row.text("command_mode"), row.num("sdk_mode")) {
            ("velocity", _) | ("sdk", Some(5.)) => {
                (MotorControlMode::Velocity, row.num("request_rpm")?)
            }
            ("voltage", _) => (MotorControlMode::Voltage, row.num("request_v")? * 1000.),
            ("brake", _) | ("sdk", Some(1. | 2.)) => (MotorControlMode::Voltage, 0.),
            ("sdk", Some(0.)) => (MotorControlMode::Off, 0.),
            // A measured terminal voltage is not a voltage request. Position
            // targets also require a known encoder tare at the slice boundary.
            _ => return None,
        };
        if !demand.is_finite() {
            return None;
        }
        let brake = match row.text("brake_mode") {
            "sdk_0" | "Some(Coast)" | "Coast" => MotorBrakeMode::Coast,
            "sdk_1" | "Some(Brake)" | "Brake" => MotorBrakeMode::Brake,
            "sdk_2" | "Some(Hold)" | "Hold" => MotorBrakeMode::Hold,
            _ if demand != 0. || mode == MotorControlMode::Off => MotorBrakeMode::Coast,
            _ => return None,
        };
        Some(Self {
            mode,
            brake,
            demand: demand.round() as i32,
            rpm: row.num("rpm")?,
            volts: row.num("measured_v"),
            position_rev: row.num("position_deg").map(|degrees| degrees / 360.),
        })
    }

    fn command(self, motor: &mut MotorState) {
        if self.brake != motor.brake_mode
            || (self.demand == 0
                && (motor.mode != self.mode
                    || motor.target_voltage_mv != 0
                    || motor.target_velocity_rpm != 0))
        {
            motor.hold_position_rev = motor.position_rev;
        }
        motor.mode = self.mode;
        motor.brake_mode = self.brake;
        motor.target_velocity_rpm = if self.mode == MotorControlMode::Velocity {
            self.demand
        } else {
            0
        };
        motor.target_voltage_mv = if self.mode == MotorControlMode::Voltage {
            self.demand
        } else {
            0
        };
    }
}

struct Frame {
    time: f64,
    motors: BTreeMap<u8, Reading>,
    turn: Option<f64>,
    displacement: Option<[f64; 2]>,
}

struct Slice {
    origin: [f64; 3],
    frames: Vec<Frame>,
}

pub(super) struct Replay {
    field: &'static str,
    slices: Vec<Slice>,
    pub missing_poses: usize,
}

impl Replay {
    pub fn collect(runs: &[&Run], spec: &SimRobotSpec, field: &'static str) -> Self {
        let mut replay = Self {
            field,
            slices: Vec::new(),
            missing_poses: 0,
        };
        for run in runs {
            let headings: Vec<_> = run
                .samples("TRACKING_INPUT", None)
                .filter_map(|row| Some((row.time?, row.num("imu_rad").filter(|v| v.is_finite())?)))
                .collect();
            let rows: Vec<_> = run
                .rows
                .iter()
                .filter(|row| matches!(row.kind.as_str(), "MOTOR" | shaft::KIND))
                .collect();
            let mut slice: Vec<Frame> = Vec::new();
            let mut last_command = None;
            let mut initial_heading = None;
            for rows in rows.chunk_by(|a, b| a.time == b.time) {
                let Some(time) = rows.first().and_then(|row| row.time) else {
                    replay.finish(run, &mut slice);
                    continue;
                };
                if last_command.is_some_and(|last| time - last > 0.15)
                    || slice.last().is_some_and(|last| time <= last.time)
                    || slice
                        .first()
                        .is_some_and(|first| time - first.time > 0.8 + 1e-6)
                {
                    replay.finish(run, &mut slice);
                }
                let mut motors = BTreeMap::new();
                let clean = if rows.iter().any(|r| r.kind == "MOTOR") {
                    last_command = Some(time);
                    rows.iter().filter(|r| r.kind == "MOTOR").all(|row| {
                        let (Some(port), Some(reading)) = (row.num("port"), Reading::read(row))
                        else {
                            return false;
                        };
                        port == f64::from(port as u8)
                            && motors.insert(port as u8, reading).is_none()
                    })
                } else {
                    // Shaft feedback is sampled between hardware command snapshots.
                    // Hold the last request only through one normal reporting period.
                    let Some(last) = slice.last() else { continue };
                    rows.iter()
                        .filter_map(|row| row.bytes(shaft::FIELD))
                        .flat_map(shaft::samples)
                        .filter(|s| !s.rotation_sensor)
                        .all(|sample| {
                            let Some(&command) = last.motors.get(&sample.port) else {
                                return false;
                            };
                            let reading = Reading {
                                rpm: f64::from(sample.velocity) * 60. / std::f64::consts::TAU,
                                position_rev: sample
                                    .position
                                    .is_finite()
                                    .then_some(f64::from(sample.position) / std::f64::consts::TAU),
                                volts: sample
                                    .voltage
                                    .is_finite()
                                    .then_some(f64::from(sample.voltage)),
                                ..command
                            };
                            reading.rpm.is_finite()
                                && spec.motors.iter().any(|motor| {
                                    motor.port == sample.port
                                        && motor.firmware_reversed == sample.reversed
                                })
                                && motors.insert(sample.port, reading).is_none()
                        })
                } && motors.len() == spec.motors.len()
                    && spec.motors.iter().all(|m| motors.contains_key(&m.port));
                if !clean {
                    replay.finish(run, &mut slice);
                    continue;
                }
                // A fresh world has no momentum or controller history. Only
                // start on a measured takeoff, never in the middle of a turn.
                if slice.is_empty()
                    && (motors.values().any(|m| m.rpm.abs() > 3.)
                        || motors.values().all(|m| m.demand == 0))
                {
                    continue;
                }
                let index = headings.partition_point(|(t, _)| *t < time);
                let heading = [
                    headings.get(index),
                    index.checked_sub(1).and_then(|i| headings.get(i)),
                ]
                .into_iter()
                .flatten()
                .min_by(|a, b| (a.0 - time).abs().total_cmp(&(b.0 - time).abs()))
                .filter(|(t, _)| (t - time).abs() <= 0.01)
                .map(|(_, h)| *h);
                if slice.is_empty() {
                    initial_heading = heading;
                }
                let motion = slice
                    .first()
                    .and_then(|frame| run.observed_motion(frame.time, time));
                let turn = motion
                    .map(|[_, _, angle]| angle)
                    .or_else(|| Some(wrap(heading? - initial_heading?)));
                let stopped = motors.values().all(|m| m.demand == 0 && m.rpm.abs() <= 3.);
                slice.push(Frame {
                    time,
                    motors,
                    turn,
                    displacement: motion.map(|[right, forward, _]| [right, forward]),
                });
                if stopped {
                    replay.finish(run, &mut slice);
                }
            }
            replay.finish(run, &mut slice);
        }
        replay
    }

    fn finish(&mut self, run: &Run, slice: &mut Vec<Frame>) {
        if slice.len() < 5
            || !slice
                .iter()
                .any(|frame| frame.motors.values().any(|reading| reading.rpm.abs() > 3.))
        {
            slice.clear();
            return;
        }
        let frames = std::mem::take(slice);
        let Some(first) = frames.first() else { return };
        let origin = run.observed_pose(first.time).or_else(|| {
            run.samples("ROBOT_POSE", None)
                .filter(|row| {
                    row.pose_role() == Some("robot")
                        && row.value("registered") == Some(ozton_log::Value::Bool(true))
                })
                .filter_map(|row| Some(((row.time? - first.time).abs(), row.robot_pose()?)))
                .filter(|(gap, _)| *gap <= super::MAX_GAP_S)
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, pose)| [pose.x_m, pose.y_m, pose.heading_rad])
        });
        if let Some(origin) = origin {
            self.slices.push(Slice { origin, frames });
        } else {
            self.missing_poses += 1;
        }
    }

    pub fn count(&self) -> usize {
        self.slices.len()
    }

    pub fn excited(&self, ports: &[u8], velocity: bool) -> bool {
        self.slices.iter().any(|slice| {
            slice.frames.windows(2).any(|pair| {
                ports.iter().any(|port| {
                    let reading = &pair[0].motors[port];
                    if velocity {
                        reading.mode == MotorControlMode::Velocity
                            && reading.demand != 0
                            && pair[1].time - pair[0].time <= 0.05
                    } else {
                        reading.rpm.abs() > 3.
                    }
                })
            })
        })
    }

    pub fn coasting(&self) -> bool {
        self.slices.iter().any(|slice| {
            slice.frames.windows(2).any(|interval| {
                interval.iter().all(|frame| {
                    frame.motors.values().all(|reading| {
                        reading.demand == 0
                            && reading.brake == MotorBrakeMode::Coast
                            && reading.mode != MotorControlMode::Velocity
                    }) && frame.motors.values().any(|reading| reading.rpm.abs() > 3.)
                })
            })
        })
    }

    pub fn turning(&self) -> bool {
        self.slices
            .iter()
            .flat_map(|slice| &slice.frames)
            .any(|frame| frame.turn.is_some_and(|angle| angle.abs() > 0.05))
    }

    pub fn chassis_motion(&self) -> bool {
        self.turning()
            || self
                .slices
                .iter()
                .flat_map(|slice| &slice.frames)
                .any(|frame| {
                    frame
                        .displacement
                        .is_some_and(|[right, forward]| right.hypot(forward) > 0.05)
                })
    }

    pub fn residuals(&self, spec: &SimRobotSpec) -> Result<DVector<f64>, String> {
        let mut errors = Vec::new();
        for slice in &self.slices {
            let [x, y, heading] = slice.origin;
            let (sin, cos) = heading.sin_cos();
            let mut world = PhysicsWorld::new(spec.clone(), self.field, (x, y, heading), 0)
                .map_err(|error| error.to_string())?;
            for pair in slice.frames.windows(2) {
                let [from, to] = pair else { continue };
                for (&port, reading) in &from.motors {
                    reading.command(&mut world.motors[usize::from(port - 1)]);
                }
                let elapsed = ((to.time - from.time) * 1e6).round() / 1e6;
                world.step(elapsed, false);
                if world.chassis.touching_perimeter || !world.brain.is_powered {
                    return Err(
                        "Replay hit the perimeter or lost power. Use shorter, unloaded starts."
                            .into(),
                    );
                }
                for (&port, reading) in &to.motors {
                    let motor = &world.motors[usize::from(port - 1)];
                    let sample = world
                        .sensors
                        .encoders
                        .get(&port)
                        .copied()
                        .unwrap_or_default();
                    let initial = slice
                        .frames
                        .first()
                        .and_then(|frame| frame.motors.get(&port)?.position_rev);
                    if let (Some(initial), Some(position)) = (initial, reading.position_rev) {
                        // Normalize by free travel over one 100 ms command interval.
                        errors.push(
                            (motor.encoder_position(sample) - (position - initial)) * 600.
                                / motor.gearset.max_rpm(),
                        );
                    } else {
                        errors.push(
                            (motor.encoder_rpm(sample) - reading.rpm) / motor.gearset.max_rpm(),
                        );
                    }
                    if let Some(volts) = reading.volts {
                        errors.push(
                            (motor.applied_voltage_v - volts) / motor.gearset.nominal_voltage_v(),
                        );
                    }
                }
                if let Some(turn) = to.turn {
                    errors.push(wrap(world.chassis.heading_rad - heading - turn) / 0.2);
                }
                if let Some([right, forward]) = to.displacement {
                    let dx = world.chassis.x_m - x;
                    let dy = world.chassis.y_m - y;
                    errors.push((cos * dx + sin * dy - right) / 0.1);
                    errors.push((cos * dy - sin * dx - forward) / 0.1);
                }
            }
        }
        if errors.iter().any(|value| !value.is_finite()) {
            return Err("Non-finite simulation response.".into());
        }
        Ok(DVector::from_vec(errors))
    }
}

#[test]
fn nonfinite_optional_telemetry_falls_back_to_velocity() {
    use ozton_log::{encode, Packet, Value};
    let mut frame = Vec::new();
    encode(
        &mut frame,
        "MOTOR",
        None,
        [
            ("command_mode", Value::Text("velocity")),
            ("request_rpm", Value::Number(50.)),
            ("rpm", Value::Number(45.)),
            ("measured_v", Value::Number(f64::INFINITY)),
            ("position_deg", Value::Number(f64::NAN)),
        ],
    )
    .unwrap();
    let row = Row::from_packet(&Packet::from_frame(&frame).unwrap(), 1);
    let reading = Reading::read(&row).unwrap();
    assert_eq!(reading.rpm, 45.);
    assert_eq!(reading.volts, None);
    assert_eq!(reading.position_rev, None);
}
