//! Unified playback transport, live tail follow (`◉ LIVE`), event markers, and pinned plots
//! shared identically across USB, Replay, and Simulation modes.
use super::Replay;
use crate::{log::Session, Form};

pub(crate) const PLAYBACK_SPEEDS: [f64; 5] = [0.25, 0.5, 1.0, 2.0, 4.0];

impl Replay {
    pub(crate) fn seek_by(&mut self, delta: f64, duration: f64) {
        self.jump_to(self.t + delta, duration);
    }

    pub(crate) fn jump_to(&mut self, time: f64, duration: f64) {
        self.t = time.clamp(0.0, duration.max(0.0));
        self.follow_live = false;
    }

    /// Steps to the adjacent distinct logged timestamp and pauses playback.
    pub(crate) fn step_sample(&mut self, forward: bool, session: &Session) {
        const EPS: f64 = 1e-6;
        let next = if forward {
            session
                .rows
                .iter()
                .filter_map(|row| row.time)
                .filter(|&t| t > self.t + EPS)
                .min_by(f64::total_cmp)
        } else {
            session
                .rows
                .iter()
                .filter_map(|row| row.time)
                .filter(|&t| t < self.t - EPS)
                .max_by(f64::total_cmp)
        };
        if let Some(time) = next {
            self.seek(time.clamp(0.0, session.duration.max(0.0)));
        } else {
            self.seek(if forward {
                session.duration.max(0.0)
            } else {
                0.0
            });
        }
    }

    pub(crate) fn step_speed(&mut self, faster: bool) {
        let idx = PLAYBACK_SPEEDS
            .iter()
            .position(|&s| (s - self.speed).abs() < 0.01)
            .unwrap_or(2);
        let next = if faster {
            (idx + 1).min(PLAYBACK_SPEEDS.len() - 1)
        } else {
            idx.saturating_sub(1)
        };
        self.speed = PLAYBACK_SPEEDS[next];
    }

    pub(crate) fn cycle_speed(&mut self) {
        let idx = PLAYBACK_SPEEDS
            .iter()
            .position(|&s| (s - self.speed).abs() < 0.01)
            .map_or(0, |i| (i + 1) % PLAYBACK_SPEEDS.len());
        self.speed = PLAYBACK_SPEEDS[idx];
    }

    pub fn advance(&mut self, duration: f64, is_streaming: bool, dt: f64) {
        if is_streaming && self.follow_live {
            self.t = duration;
            self.play = false;
        } else if self.t > duration {
            self.t = duration;
        }

        if self.play {
            self.t = (self.t + dt * self.speed).min(duration);
            if self.t >= duration {
                self.play = false;
                if is_streaming {
                    self.follow_live = true;
                }
            }
        }
    }

    pub(crate) fn initialize_channels(&mut self, s: &Session) {
        if !self.init && !s.series.is_empty() {
            self.init = true;
            self.pinned = [
                "ROBOT_POSE [source=robot].x_m",
                "ROBOT_POSE [source=robot].y_m",
                "LOCALIZATION.forward_mps",
                "PATH_TICK.cross_m",
                "PATH_TICK.forward_mps",
                "ROBOT_POSE [source=simulation].vy_mps",
            ]
            .into_iter()
            .filter(|k| s.series.contains_key(*k))
            .map(str::to_owned)
            .collect();
        }
    }

    pub(crate) fn plots(&mut self, ui: &mut Form, s: &Session) {
        let p = ui.p;
        let cache_key = (s.rows.len(), s.duration.to_bits());
        if self.plot_cache_key != cache_key {
            self.plot_cache.clear();
            self.plot_cache_key = cache_key;
        }
        ui.stack(|ui| {
            for (index, name) in self.pinned.iter().enumerate() {
                let Some(points) = s.series.get(name) else {
                    continue;
                };
                ui.label(name);
                let reduced = self.plot_cache.entry(name.clone()).or_insert_with(|| {
                    let chunk = (points.len() / 1500).max(1);
                    let mut out = Vec::with_capacity((points.len() / chunk + 1) * 2);
                    for group in points.chunks(chunk) {
                        if let (Some(min), Some(max)) = (
                            group.iter().min_by(|a, b| a[1].total_cmp(&b[1])),
                            group.iter().max_by(|a, b| a[1].total_cmp(&b[1])),
                        ) {
                            if min[0] <= max[0] {
                                out.push([min[0], min[1]]);
                                out.push([max[0], max[1]]);
                            } else {
                                out.push([max[0], max[1]]);
                                out.push([min[0], min[1]]);
                            }
                        }
                    }
                    out
                });
                ui.plot(
                    vec![(
                        reduced.clone(),
                        [p.accent, p.blue, p.green, p.red][index % 4],
                    )],
                    Some(self.t),
                );
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_log::{self as wire, Value, FILE_HEADER};

    use super::*;

    fn session_at(times_ms: &[u64]) -> Session {
        let mut bytes = FILE_HEADER.to_vec();
        let mut frame = Vec::new();
        for &ms in times_ms {
            wire::encode(
                &mut frame,
                "TEST",
                Some(Duration::from_millis(ms)),
                [("v", Value::Number(0.0))],
            )
            .unwrap();
            bytes.extend_from_slice(&frame);
        }
        crate::log::parse(bytes.as_slice()).unwrap().remove(0)
    }

    #[test]
    fn seek_by_and_jump_to_clamp_and_preserve_play_state() {
        let mut replay = Replay::default();
        replay.play(10.0);
        replay.follow_live = true;
        replay.seek_by(3.5, 10.0);
        assert_eq!(replay.t, 3.5);
        assert!(replay.is_playing());
        assert!(!replay.follow_live);

        replay.seek_by(-10.0, 10.0);
        assert_eq!(replay.t, 0.0);
        assert!(replay.is_playing());

        replay.jump_to(15.0, 10.0);
        assert_eq!(replay.t, 10.0);
        assert!(replay.is_playing());
    }

    #[test]
    fn step_sample_navigates_distinct_timestamps_and_pauses() {
        let session = session_at(&[100, 100, 250, 400]);
        let mut replay = Replay::default();
        replay.play(session.duration);
        replay.step_sample(true, &session);
        assert!((replay.t - 0.15).abs() < 1e-9);
        assert!(!replay.is_playing());

        replay.step_sample(true, &session);
        assert!((replay.t - 0.30).abs() < 1e-9);

        replay.step_sample(false, &session);
        assert!((replay.t - 0.15).abs() < 1e-9);

        replay.step_sample(false, &session);
        assert_eq!(replay.t, 0.0);
    }

    #[test]
    fn step_speed_clamps_and_cycle_speed_wraps() {
        let mut replay = Replay::default();
        replay.step_speed(false);
        assert_eq!(replay.speed, 0.5);
        replay.step_speed(false);
        replay.step_speed(false);
        assert_eq!(replay.speed, 0.25);

        for expected in [0.5, 1.0, 2.0, 4.0] {
            replay.step_speed(true);
            assert_eq!(replay.speed, expected);
        }
        replay.step_speed(true);
        assert_eq!(replay.speed, 4.0);

        replay.cycle_speed();
        assert_eq!(replay.speed, 0.25);
    }
}
