//! Persist simulated power and cable state.
use std::{io, time::Duration};

use ozton_log::{Value, encode_in};

use super::PHYSICS_STREAM;
use crate::SimHardwareStats;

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
    use crate::protocol::{decode_stats, encode_stats};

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

pub(super) fn decode(
    packets: &[ozton_log::Packet],
    fidelity: Option<crate::SimFidelity>,
) -> Option<SimHardwareStats> {
    use super::receive::field;
    let (power, rest) = packets.split_first()?;
    let mut stats = SimHardwareStats {
        time_us: power.micros()?,
        ..Default::default()
    };
    let Value::Bool(dead) = field(power, "depleted")? else {
        return None;
    };
    let Value::Bool(powered) = field(power, "brain_powered")? else {
        return None;
    };
    stats.battery_dead = dead;
    stats.brain_powered = powered;
    stats.battery_energy_wh = field(power, "energy_wh")?.as_number()?;
    let mut settings = fidelity;
    let mut performance = false;
    for p in rest {
        let number = |name| field(p, name)?.as_number();
        match p.kind() {
            "CABLE_STATE" => {
                let Value::Text(name) = field(p, "name")? else {
                    return None;
                };
                let Value::Bool(unresolved) = field(p, "unresolved")? else {
                    return None;
                };
                let Value::Bool(broken) = field(p, "broken")? else {
                    return None;
                };
                let Value::Text(derailed) = field(p, "derailed")? else {
                    return None;
                };
                let cable = stats.cables.entry(name.to_owned()).or_default();
                cable.broken = broken;
                cable.unresolved = unresolved;
                cable.derailed = serde_json::from_str(derailed).ok()?;
                if !unresolved {
                    cable.path_m = number("path_m")?;
                    cable.slack_m = number("slack_m")?;
                    cable.tension_n = number("tension_n")?;
                }
            }
            "SIM_PERFORMANCE" => {
                let Value::Unsigned(memory) = field(p, "memory_rss_kib")? else {
                    return None;
                };
                stats.memory_rss_kib = memory;
                stats.cpu_usage_pct = number("cpu_usage_pct")? as f32;
                stats.sim_step_us = number("sim_step_us")? as f32;
                stats.realtime_ratio = number("realtime_ratio")? as f32;
                performance = true;
            }
            "SIM_SETTINGS" => {
                let Value::Text(json) = field(p, "fidelity")? else {
                    return None;
                };
                settings = Some(serde_json::from_str(json).ok()?);
            }
            _ => {}
        }
    }
    stats.fidelity = settings?;
    performance.then_some(stats)
}
