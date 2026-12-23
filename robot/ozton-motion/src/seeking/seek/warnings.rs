use super::*;

#[derive(Default)]
pub(super) struct MotionWarnings {
    cross_track_reported: bool,
    pub(super) progress_reported: bool,
}

impl MotionWarnings {
    pub(super) fn cross_track(&mut self, error: f64, maximum: f64, clear_fraction: f64) {
        if error > maximum {
            if !self.cross_track_reported {
                self.cross_track_reported = true;
                log_event!(
                    Warn,
                    "motion",
                    "Cross-track error {:.3} m exceeds {:.3} m",
                    error,
                    maximum
                );
            }
        } else if error <= maximum * clear_fraction {
            self.cross_track_reported = false;
        }
    }

    pub(super) fn progress(&mut self) {
        if !self.progress_reported {
            self.progress_reported = true;
            log_event!(Warn, "motion", "Motion progress stalled");
        }
    }
}
