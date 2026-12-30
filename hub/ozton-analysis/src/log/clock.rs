use ozton_log::{ELAPSED_CLOCK, TRACKING_CLOCK};

use super::Row;

// Rows have already been demultiplexed and use the producer's local IDs.
// A legacy firmware declaration on zero only applies within this input.
pub(super) fn shared_tracking_clock<'a>(rows: impl Iterator<Item = &'a Row>) -> Option<&'a str> {
    let mut tracking_declared = false;
    let mut clock_id = None;
    for row in rows.filter(|row| row.kind == "STREAM_CONTEXT") {
        match row.text("clock") {
            TRACKING_CLOCK if row.stream_id == 0 => {
                tracking_declared = row.value("clock_id").is_none();
            }
            ELAPSED_CLOCK => {
                let id = row.text("clock_id");
                if row.text("firmware_clock") != TRACKING_CLOCK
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

pub(super) fn infer_tracking_offset<'a>(
    rows: impl Iterator<Item = &'a Row> + Clone,
) -> Option<f64> {
    if shared_tracking_clock(rows.clone()).is_some() {
        return Some(0.0);
    }
    // Physical tracking snapshots can have a different clock origin from log
    // events. TRACKING_UPDATE reports both clocks on the same row.
    let mut offsets: Vec<_> = rows
        .filter(|row| row.kind == "TRACKING_UPDATE")
        .filter_map(|row| Some(row.timestamp_us? as f64 / 1000.0 - row.num("snapshot_ms")?))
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
