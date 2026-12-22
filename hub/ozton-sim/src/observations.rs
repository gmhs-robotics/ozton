//! Map optional application observations into the same recording as SDK telemetry.
use std::time::Duration;

use ozton_diagnostics::wire::{self, Value};
use v5_sim::Observation;

use crate::sim::world;

#[unsafe(no_mangle)]
pub extern "C" fn v5_sim_report_v1(obs: Observation) {
    let Ok(mut w) = world().lock() else { return };
    let us = w.elapsed_us();
    let time = Some(Duration::from_micros(us));
    let mut packet = Vec::new();
    let p = obs.pose;
    if ![p.x_m, p.y_m, p.heading_rad]
        .into_iter()
        .all(f64::is_finite)
    {
        return;
    }
    let x = ("x_m", Value::Number(p.x_m));
    let y = ("y_m", Value::Number(p.y_m));
    let h = ("heading_rad", Value::Number(p.heading_rad));
    if obs.kind == 2 && obs.index == 0 {
        if wire::encode(
            &mut packet,
            "PATH_PLAN",
            time,
            [("path_id", Value::Unsigned(obs.path))],
        )
        .is_err()
        {
            return;
        }
        let mut bytes = Vec::new();
        wire::transport::wrap(&packet, &mut bytes);
        w.ipc.push_serial_slice(&bytes);
    }
    let result = match obs.kind {
        1 => wire::encode(
            &mut packet,
            "ROBOT_POSE",
            time,
            [
                ("seq", Value::Unsigned(us)),
                ("source", Value::Text("robot")),
                x,
                y,
                h,
                ("registered", Value::Bool(true)),
                ("trusted", Value::Bool(true)),
            ],
        ),
        2 => wire::encode(
            &mut packet,
            "PATH_SAMPLE",
            time,
            [
                ("path_id", Value::Unsigned(obs.path)),
                ("sample_index", Value::Unsigned(obs.index)),
                x,
                y,
                h,
            ],
        ),
        3 | 4 => wire::encode(
            &mut packet,
            "EVENT",
            time,
            [(
                "message",
                Value::Text(if obs.kind == 3 {
                    "Starting route (v5-sim)"
                } else {
                    "Completed route (v5-sim)"
                }),
            )],
        ),
        _ => return,
    };
    if result.is_ok() {
        let mut bytes = Vec::new();
        wire::transport::wrap(&packet, &mut bytes);
        w.ipc.push_serial_slice(&bytes);
        w.ipc.flush_serial();
    }
}
