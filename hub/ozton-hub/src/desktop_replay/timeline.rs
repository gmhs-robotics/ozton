//! Unified playback transport, live tail follow (`◉ LIVE`), event markers, and pinned plots
//! shared identically across USB, Replay, and Simulation modes.
use super::Replay;
use crate::{log::Session, Form};

impl Replay {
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
