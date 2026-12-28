use std::{path::Path, time::Duration};

use ozton_log::{encode, PoseMethod, RobotPose, Source, Value};

use crate::log::RecordingFile;

pub(super) fn fixture(path: &Path, source: Source, x: f64, width: f64, route: &str) {
    let mut frame = Vec::new();
    source.encode(&mut frame, 0).unwrap();
    let mut file = RecordingFile::compact(path, &frame).unwrap();
    let event = |msg: &str| {
        let mut packet = Vec::new();
        let time = if msg.starts_with("Starting") {
            Duration::ZERO
        } else {
            Duration::from_secs(3)
        };
        encode(
            &mut packet,
            "EVENT",
            Some(time),
            [
                ("source", Value::Text("autonomous")),
                ("message", Value::Text(msg)),
            ],
        )
        .unwrap();
        packet
    };
    file.append(&event(&format!(
        "Starting route {route:?}, alliance=Blue, side=Left"
    )))
    .unwrap();
    let mut speed: f64 = 0.;
    let mut last_voltage: f64 = 0.;
    for i in 0..100 {
        let t = Duration::from_millis(i * 20);
        let straight = route == "Straight";
        let angle = if straight { 0. } else { i as f64 * 0.04 };
        let travel = if straight { i as f64 * 0.012 } else { 0. };
        encode(
            &mut frame,
            "DRIVE",
            Some(t),
            [("wheel_dia_m", Value::Number(0.07))],
        )
        .unwrap();
        file.append(&frame).unwrap();
        if source == Source::Simulation {
            RobotPose::new(PoseMethod::Truth, [x, travel, angle])
                .encode(&mut frame, t, [])
                .unwrap();
            file.append(&frame).unwrap();
        }
        RobotPose::new(PoseMethod::Estimated, [x, travel, angle])
            .encode(&mut frame, t, [("registered", Value::Bool(true))])
            .unwrap();
        file.append(&frame).unwrap();
        encode(
            &mut frame,
            "TRACKING_INPUT",
            Some(t),
            [
                ("left_m", Value::Number(travel - angle * width / 2.)),
                ("right_m", Value::Number(travel + angle * width / 2.)),
                ("imu_rad", Value::Number(super::run::wrap(angle))),
            ],
        )
        .unwrap();
        file.append(&frame).unwrap();
        encode(
            &mut frame,
            "TRACKING_WHEEL",
            Some(t),
            [
                ("index", Value::Unsigned(0)),
                ("travel_m", Value::Number(-angle * width / 10.)),
            ],
        )
        .unwrap();
        file.append(&frame).unwrap();
        // Trapezoidal integration of a second, reversible axis with a constant load.
        let sign = if i < 50 { 1. } else { -1. };
        let omega = sign * (6. + (i as f64 * 0.25).sin());
        let demand =
            width * sign + 0.4 * omega.midpoint(speed) + 0.02 * (omega - speed) / 0.02 + 0.12;
        let v = if i % 50 == 0 {
            width * sign + 0.4 * omega + 0.12
        } else {
            2. * demand - last_voltage
        };
        speed = omega;
        last_voltage = v;
        encode(
            &mut frame,
            "MOTOR",
            Some(t),
            [
                ("port", Value::Unsigned(5)),
                ("rpm", Value::Number(omega * 60. / std::f64::consts::TAU)),
                ("measured_v", Value::Number(v)),
            ],
        )
        .unwrap();
        file.append(&frame).unwrap();
        let amps = (i % 5) as f64 + 1.;
        encode(
            &mut frame,
            "BATTERY",
            Some(t),
            [
                ("volts", Value::Number(12.8 - width / 4. * amps)),
                ("current_a", Value::Number(amps)),
            ],
        )
        .unwrap();
        file.append(&frame).unwrap();
        let rpm = 50. + 10. * (i as f64 * 0.2).sin();
        let volts = (0.06 + width / 100.) * rpm + 4. * amps / 5.;
        encode(
            &mut frame,
            "MOTOR",
            Some(t),
            [
                ("port", Value::Unsigned(4)),
                ("rpm", Value::Number(rpm)),
                ("current_a", Value::Number(amps / 5.)),
                ("measured_v", Value::Number(volts)),
            ],
        )
        .unwrap();
        file.append(&frame).unwrap();
    }
    if route == "Left" {
        // Stationary readings with repeatable quantization and distinct noise levels.
        let noise = if source == Source::Simulation { 1. } else { 2. };
        for i in 0..40 {
            let t = Duration::from_millis(2000 + i * 20);
            let jitter = [-1., 1., 0., -2., 2., 0.][i as usize % 6] * noise;
            encode(
                &mut frame,
                "TRACKING_INPUT",
                Some(t),
                [
                    ("left_m", Value::Number(-1.98 * width)),
                    ("right_m", Value::Number(1.98 * width)),
                    ("imu_rad", Value::Number(super::run::wrap(3.96))),
                    ("raw_forward_mps", Value::Number(0.)),
                    ("raw_yaw_radps", Value::Number(jitter * 0.001)),
                ],
            )
            .unwrap();
            file.append(&frame).unwrap();
            encode(
                &mut frame,
                "DISTANCE",
                Some(t),
                [
                    ("port", Value::Unsigned(6)),
                    ("raw_mm", Value::Number(1000. + jitter)),
                ],
            )
            .unwrap();
            file.append(&frame).unwrap();
        }
    }
    file.append(&event(&format!("Completed route {route:?}")))
        .unwrap();
    file.sync().unwrap();
}
