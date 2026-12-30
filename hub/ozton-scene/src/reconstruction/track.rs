//! Cumulative coordinates are indexed once, independent of playback direction.
use ozton_analysis::mechanism_playback::MAX_GAP_S;

use super::Origin;

#[derive(Clone, Copy)]
pub(super) struct Point {
    pub time: f64,
    pub position: f64,
    pub origin: Origin,
    pub segment: usize,
    pub records: [Option<crate::resolution::Record>; 2],
}

#[derive(Default)]
pub(super) struct Track(Vec<Point>);

impl Track {
    pub fn clear(&mut self) {
        self.0.clear();
    }
    pub fn push(&mut self, point: Point) {
        if !point.position.is_finite() {
            return;
        }
        if self.0.last().is_some_and(|p| p.time == point.time) {
            self.0.pop();
        }
        self.0.push(point);
    }

    pub fn invalidate(&mut self, time: f64) {
        if let Some(p) = self.0.last().copied() {
            self.push(Point {
                time,
                origin: Origin::Unknown,
                records: [None; 2],
                ..p
            });
        }
    }
    pub fn at(&self, time: f64) -> Option<Point> {
        self.sample(time, MAX_GAP_S)
    }

    fn sample(&self, time: f64, max_gap: f64) -> Option<Point> {
        let end = self.0.partition_point(|p| p.time <= time);
        let mut p = *self.0.get(end.checked_sub(1)?)?;
        if time - p.time > max_gap {
            p.origin = Origin::Unknown;
        } else if let Some(next) = self.0.get(end)
            && next.origin != Origin::Unknown
            && p.origin != Origin::Unknown
            && next.segment == p.segment
            && p.records[0]
                .zip(next.records[0])
                .is_none_or(|(a, b)| a.stream == b.stream)
            && next.time - p.time <= max_gap
        {
            if time > p.time {
                p.records[1] = next.records[0];
                p.origin = p.origin.min(next.origin);
            }
            p.position += (next.position - p.position) * ((time - p.time) / (next.time - p.time));
        }
        Some(p)
    }
}

#[derive(Clone, Copy)]
pub(super) enum Drive {
    Voltage(f64),
    Velocity(f64),
    Position(f64, f64),
    Brake,
}

#[derive(Default)]
pub(super) struct Encoder {
    track: Track,
    pub legacy: bool,
    previous: Option<(f64, f64, f64, bool)>,
    angle: f64,
    segment: usize,
    drives: Vec<(f64, Option<(Drive, bool)>)>,
}

impl Encoder {
    // Legacy health reports were scheduled every 250 ms plus scheduler
    // jitter. Permit one missed report without allowing unbounded extrapolation.
    fn max_gap(&self) -> f64 {
        if self.legacy {
            crate::poses::MAX_AGE_S
        } else {
            MAX_GAP_S
        }
    }
    pub fn at(&self, time: f64) -> Option<Point> {
        self.track.sample(time, self.max_gap())
    }
    pub fn invalidate(&mut self, time: f64) {
        self.segment += 1;
        self.track.invalidate(time);
        self.drives.push((time, None));
        self.previous = None;
    }
    pub fn mark(&mut self, row: &ozton_analysis::log::Row) {
        if let Some(p) = self.track.0.last_mut()
            && Some(p.time) == row.time
            && p.records[0].is_none()
        {
            p.records[0] = Some(crate::resolution::Record::from_row(row));
        }
    }
    pub fn command(&mut self, time: f64, drive: Drive, reversed: bool) {
        self.drives.push((time, Some((drive, reversed))));
    }

    pub fn drive(&self, time: f64) -> Option<(Drive, bool)> {
        let end = self.drives.partition_point(|d| d.0 <= time);
        let &(at, drive) = self.drives.get(end.checked_sub(1)?)?;
        drive.filter(|_| time - at <= self.max_gap())
    }

    /// A run starts at the configured mechanical reference. Software taring
    /// changes the encoder origin but must never rotate a physical shaft.
    pub fn observe(
        &mut self,
        time: f64,
        position: f64,
        velocity: f64,
        reversed: bool,
        max_speed: f64,
    ) {
        if !position.is_finite() && !velocity.is_finite() {
            return;
        }
        let mut origin = Origin::Measured;
        if let Some((last, old, rate, reverse)) = self.previous {
            let dt = time - last;
            let delta = position - old;
            let speed = max_speed.max(rate.abs()).max(velocity.abs());
            let discontinuity = reversed != reverse
                || (delta.is_finite() && delta.abs() > speed * dt && position == 0. && old != 0.);
            if dt > self.max_gap() || discontinuity {
                self.segment += 1;
            }
            if discontinuity {
                origin = Origin::Derived;
            } else if delta.is_finite() {
                self.angle += delta;
            } else if dt <= self.max_gap() && rate.is_finite() && velocity.is_finite() {
                self.angle += (rate + velocity) * 0.5 * dt;
                origin = Origin::Derived;
            }
        } else if position.is_finite() {
            self.angle = position;
        }
        self.previous = Some((time, position, velocity, reversed));
        if !position.is_finite() {
            origin = Origin::Derived;
        }
        self.track.push(Point {
            time,
            position: self.angle,
            origin,
            segment: self.segment,
            records: [None; 2],
        });
    }
}

#[test]
fn legacy_rate_survives_health_report_jitter_but_stops_at_a_gap() {
    let mut e = Encoder {
        legacy: true,
        ..Default::default()
    };
    for t in [0., 0.26, 0.52, 2.] {
        e.observe(t, f64::NAN, 10., false, 20.);
    }
    assert!((e.at(0.39).unwrap().position - 3.9).abs() < 1e-9);
    assert_eq!(e.at(1.5).unwrap().origin, Origin::Unknown);
    assert_eq!(e.at(2.).unwrap().position, 5.2);
}

#[test]
fn tare_and_direction_changes_preserve_shaft_continuity() {
    let mut e = Encoder::default();
    for (t, a, rev) in [
        (0., 10., false),
        (0.02, 0., false),
        (0.04, 0.1, false),
        (0.06, -0.1, true),
    ] {
        e.observe(t, a, 0., rev, 10.);
    }
    assert_eq!(e.at(0.01).unwrap().position, 10.);
    assert_eq!(e.at(0.06).unwrap().position, 10.1);
}
