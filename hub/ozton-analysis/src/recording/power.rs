//! Persist physical quantities only. Process and solver diagnostics stay on IPC.
use std::{io, time::Duration};

use ozton_log::{encode_in, Value};
use ozton_simulator::SimHardwareStats;

use super::PHYSICS_STREAM;

pub fn encode_hardware(out: &mut Vec<u8>, stats: &SimHardwareStats) -> io::Result<()> {
    let at = Some(Duration::from_micros(stats.time_us));
    encode_in(
        out,
        PHYSICS_STREAM,
        "POWER_STATE",
        at,
        [
            ("energy_wh", Value::Number(stats.battery_energy_wh)),
            ("depleted", Value::Bool(stats.battery_dead)),
            ("brain_powered", Value::Bool(stats.brain_powered)),
        ],
    )?;
    let mut packet = Vec::new();
    for (name, cable) in &stats.cables {
        let derailed = serde_json::to_string(&cable.derailed)?;
        encode_in(
            &mut packet,
            PHYSICS_STREAM,
            "CABLE_STATE",
            at,
            [
                ("name", Value::Text(name)),
                ("path_m", Value::Number(cable.path_m)),
                ("slack_m", Value::Number(cable.slack_m)),
                ("tension_n", Value::Number(cable.tension_n)),
                ("broken", Value::Bool(cable.broken)),
                ("derailed", Value::Text(&derailed)),
            ],
        )?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}
