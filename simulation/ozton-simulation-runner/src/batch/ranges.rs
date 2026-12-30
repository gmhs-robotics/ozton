use ozton_analysis::log::Row;

use crate::RangeMetrics;

impl RangeMetrics {
    pub(super) fn observe(&mut self, row: &Row) {
        match row.kind.as_str() {
            "DISTANCE" => {
                self.raw_reads += 1;
                if row
                    .num("raw_mm")
                    .is_some_and(|v| (20.0..=2000.0).contains(&v))
                {
                    self.raw_in_range += 1;
                }
            }
            "LOCALIZATION_RANGE" => match row.text("status") {
                "accepted" => {
                    self.accepted += 1;
                    if let Some(res) = row.num("residual_m") {
                        let mm = res.abs() * 1000.;
                        self.max_accepted_residual_mm =
                            Some(self.max_accepted_residual_mm.map_or(mm, |old| old.max(mm)));
                    }
                }
                "rejected" => self.rejected += 1,
                "inactive" => self.inactive += 1,
                _ => self.other += 1,
            },
            "DSR" => {
                *self
                    .reset_statuses
                    .entry(row.label("status").unwrap_or("unknown").to_owned())
                    .or_default() += 1
            }
            _ => {}
        }
    }
}

#[test]
fn observations_and_resets_are_independent() {
    use ozton_log::{Decoder, Value::*};
    let mut metrics = RangeMetrics::default();
    let packet = |kind: &str, status: &str, res: f64| {
        let mut bytes = Vec::new();
        ozton_log::encode(
            &mut bytes,
            kind,
            None,
            [
                ("status", Text(status)),
                ("raw_mm", Unsigned(100)),
                ("residual_m", Number(res)),
            ],
        )
        .unwrap();
        let mut decoder = Decoder::default();
        decoder.push(&bytes);
        Row::from_packet(&decoder.next().unwrap(), 0)
    };
    metrics.observe(&packet("DISTANCE", "", 0.));
    metrics.observe(&packet("LOCALIZATION_RANGE", "rejected", 0.2));
    assert_eq!(metrics.max_accepted_residual_mm, None);
    metrics.observe(&packet("LOCALIZATION_RANGE", "accepted", 0.));
    metrics.observe(&packet("LOCALIZATION_RANGE", "accepted", -0.125));
    assert_eq!(metrics.raw_in_range, 1);
    assert_eq!(metrics.accepted, 2);
    assert_eq!(metrics.max_accepted_residual_mm, Some(125.));
    assert!(metrics.reset_statuses.is_empty());
    metrics.observe(&packet("DSR", "applied", 0.));
    assert_eq!(metrics.reset_statuses["applied"], 1);
}
