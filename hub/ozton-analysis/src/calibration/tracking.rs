use std::collections::BTreeMap;

use super::{fit::Sample, run::wrap, Run, MAX_GAP_S};

#[derive(Default)]
pub(super) struct Tracking {
    pub turns: Vec<Sample<1>>,
    pub wheels: BTreeMap<u8, Vec<Sample<1>>>,
    pub gyro: Vec<f64>,
}

#[derive(Clone, Copy)]
struct Frame {
    time: f64,
    yaw: f64,
    left: f64,
    right: f64,
}

impl Tracking {
    pub fn collect(runs: &[&Run], diameter: Option<f64>) -> Self {
        let mut data = Self::default();
        for run in runs {
            let scale = diameter
                .and_then(|d| Some(d / run.diameter()?))
                .unwrap_or(1.);
            data.add(run, scale);
        }
        data
    }

    fn add(&mut self, run: &Run, scale: f64) {
        let mut previous: Option<Frame> = None;
        let mut start: Option<Frame> = None;
        let mut pods = BTreeMap::new();
        let mut stationary_since = None;
        let mut yaw = 0.;
        let mut last_heading = 0.;
        for row in &run.rows {
            let Some(time) = row.time else { continue };
            if row.kind == "TRACKING_WHEEL" {
                let (Some(index), Some(travel), Some(frame)) = (
                    row.unsigned("index").and_then(|v| u8::try_from(v).ok()),
                    row.num("travel_m"),
                    previous,
                ) else {
                    continue;
                };
                if time == frame.time && travel.is_finite() {
                    self.add_wheel(&mut pods, index, frame, travel);
                }
                continue;
            }
            if row.kind != "TRACKING_INPUT" {
                continue;
            }
            let (Some(left), Some(right)) = (row.num("left_m"), row.num("right_m")) else {
                continue;
            };
            let (left, right) = (left * scale, right * scale);
            let heading = match run.references.first() {
                Some(_) => {
                    if let Some(prev) = previous {
                        if let Some(delta) = run.observed_turn(prev.time, time) {
                            yaw += delta;
                        } else {
                            previous = None;
                        }
                    }
                    0.
                }
                None => {
                    let Some(h) = row.num("imu_rad") else {
                        continue;
                    };
                    h
                }
            };
            if ![left, right, heading].iter().all(|x| x.is_finite()) {
                continue;
            }
            if let Some(prev) = previous.filter(|p| time > p.time && time - p.time <= MAX_GAP_S) {
                yaw += wrap(heading - last_heading);
                if (left - prev.left).abs() < 1e-6 && (right - prev.right).abs() < 1e-6 {
                    let since = *stationary_since.get_or_insert(prev.time);
                    if time - since >= 0.1 {
                        if let Some(rate) = row.num("raw_yaw_radps").filter(|v| v.is_finite()) {
                            self.gyro.push(rate);
                        }
                    }
                } else {
                    stationary_since = None;
                }
            } else {
                stationary_since = None;
                start = None;
                pods.clear();
            }
            let frame = Frame {
                time,
                yaw,
                left,
                right,
            };
            previous = Some(frame);
            last_heading = heading;
            let first = *start.get_or_insert(frame);
            let angle = yaw - first.yaw;
            // Independent turn intervals keep encoder quantization small relative
            // to the differential travel. Reset the baseline after straights.
            if angle.abs() >= MIN_TURN_RAD {
                self.turns
                    .push(([angle], (right - first.right) - (left - first.left)));
                start = Some(frame);
            } else if time - first.time > 0.5 {
                start = Some(frame);
            }
        }
    }

    fn add_wheel(
        &mut self,
        pods: &mut BTreeMap<u8, (Frame, f64)>,
        index: u8,
        frame: Frame,
        travel: f64,
    ) {
        let (first, initial) = *pods.entry(index).or_insert((frame, travel));
        let angle = frame.yaw - first.yaw;
        if angle.abs() < MIN_TURN_RAD && frame.time - first.time <= 0.5 {
            return;
        }
        pods.insert(index, (frame, travel));
        let left = frame.left - first.left;
        let right = frame.right - first.right;
        // Only an in-place turn isolates the wheel's rotational projection.
        if angle.abs() >= MIN_TURN_RAD
            && left * right < 0.
            && (left + right).abs() <= 0.05 * (left - right).abs()
        {
            self.wheels
                .entry(index)
                .or_default()
                .push(([angle], travel - initial));
        }
    }
}

const MIN_TURN_RAD: f64 = 10_f64.to_radians();
