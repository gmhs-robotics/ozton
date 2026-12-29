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
        let measurements = (!cable.unresolved).then_some([
            ("path_m", Value::Number(cable.path_m)),
            ("slack_m", Value::Number(cable.slack_m)),
            ("tension_n", Value::Number(cable.tension_n)),
        ]);
        encode_in(
            &mut packet,
            PHYSICS_STREAM,
            "CABLE_STATE",
            at,
            [
                ("name", Value::Text(name)),
                ("broken", Value::Bool(cable.broken)),
                ("unresolved", Value::Bool(cable.unresolved)),
                ("derailed", Value::Text(&derailed)),
            ]
            .into_iter()
            .chain(measurements.into_iter().flatten()),
        )?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}

#[test]
fn unresolved_samples_do_not_record_stale_measurements() {
    use ozton_simulator::protocol::{decode_stats, encode_stats};

    let mut stats = SimHardwareStats::default();
    let cable = stats.cables.entry("lift".into()).or_default();
    cable.path_m = 0.5;
    cable.unresolved = true;
    let stats = decode_stats(&encode_stats(&stats)).unwrap();
    let mut bytes = Vec::new();
    encode_hardware(&mut bytes, &stats).unwrap();
    let mut decoder = ozton_log::Decoder::default();
    decoder.push(&bytes);
    let sample = decoder.find(|p| p.kind() == "CABLE_STATE").unwrap();
    let fields: std::collections::BTreeMap<_, _> = sample.fields().collect();
    assert_eq!(fields["unresolved"], Value::Bool(true));
    assert_eq!(fields["broken"], Value::Bool(false));
    for key in ["path_m", "slack_m", "tension_n"] {
        assert!(!fields.contains_key(key));
    }
}
