use ozton_diagnostics::wire::{SIMULATION_CLOCK, TRACKING_CLOCK};

use super::Row;

pub(super) fn simulated_tracking_clock(rows: &[Row]) -> Option<&str> {
    let mut tracking_declared = false;
    let mut clock_id = None;
    for row in rows.iter().filter(|row| row.kind == "RECORDING_SOURCE") {
        match row.text("source") {
            "robot" => {
                if row.text("clock") != TRACKING_CLOCK || row.value("clock_id").is_some() {
                    return None;
                }
                tracking_declared = true;
            }
            "simulation" => {
                let id = row.text("clock_id");
                if row.text("clock") != SIMULATION_CLOCK
                    || row.text("firmware_clock") != TRACKING_CLOCK
                    || id.is_empty()
                    || clock_id.is_some_and(|first| first != id)
                {
                    return None;
                }
                clock_id = Some(id);
            }
            _ => {}
        }
    }
    clock_id.filter(|_| tracking_declared)
}

pub(super) fn infer_tracking_offset(rows: &[Row]) -> Option<f64> {
    // Physical tracking snapshots can have a different clock origin from log
    // events. TRACKING_UPDATE reports both clocks on the same row.
    let mut offsets: Vec<_> = rows
        .iter()
        .filter(|row| row.kind == "TRACKING_UPDATE")
        .filter_map(|row| Some(row.time? - row.num("snapshot_ms")?))
        .filter(|v| v.is_finite())
        .collect();
    if offsets.len() < 2 {
        return None;
    }
    let middle = offsets.len() / 2;
    let (_, median, _) = offsets.select_nth_unstable_by(middle, f64::total_cmp);
    let median = *median;
    (offsets
        .iter()
        .filter(|&&v| (v - median).abs() <= 5.0)
        .count()
        * 4
        >= offsets.len() * 3)
        .then_some(median)
}
