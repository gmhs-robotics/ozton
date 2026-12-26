use super::{ground, overlays, path_color, Pose, Row, Session};
use crate::{log::PoseSample, render3d::Color};

const TRAIL_SECONDS: f64 = 30.0;
const MAX_GAP_S: f64 = 0.5;
const SIM_POINT_SPACING_M: f32 = 0.012;

#[derive(Clone, Copy)]
pub(crate) struct Trail {
    pub(super) cursor: f64,
    start: f64,
    end: f64,
}

impl Trail {
    pub(crate) fn new(cursor: f64, full: bool, future: bool) -> Self {
        Self {
            cursor,
            start: if full { 0.0 } else { cursor - TRAIL_SECONDS },
            end: match (future, full) {
                (false, _) => cursor,
                (true, false) => cursor + TRAIL_SECONDS,
                (true, true) => f64::INFINITY,
            },
        }
    }

    pub(super) fn rows<'a>(
        self,
        session: &'a Session,
        stream: &str,
    ) -> impl Iterator<Item = (f64, &'a Row)> + use<'a> {
        session
            .rows_between(stream, self.start, self.end)
            .filter_map(|row| Some((row.time?, row)))
    }

    pub(super) fn color(self, time: f64, mut color: Color) -> Color {
        if time > self.cursor {
            color.a = 0.25;
        }
        color
    }

    fn positions<'a>(
        self,
        session: &'a Session,
        stream: &str,
    ) -> impl Iterator<Item = PoseSample> + use<'a> {
        let indexed = session.pose_samples(stream, self.start, self.end);
        // Motion and path streams also carry poses but use a different schema.
        let fallback = indexed.is_none().then(|| self.rows(session, stream));
        indexed
            .into_iter()
            .flatten()
            .copied()
            .chain(
                fallback
                    .into_iter()
                    .flatten()
                    .map(|(time, row)| PoseSample {
                        time,
                        line: row.line,
                        position: Pose::read(row).map(|p| [p.x, p.y]),
                    }),
            )
    }

    pub(super) fn draw_registered(
        self,
        session: &Session,
        stream: &str,
        layer: usize,
        registration: &Row,
        next_registration_line: usize,
    ) {
        let height = 0.01 + layer as f32 * 0.003;
        let color = path_color(layer);
        let mut previous: Option<(f64, [f32; 2])> = None;
        for PoseSample {
            time,
            line,
            position,
        } in self.positions(session, stream)
        {
            if line <= registration.line
                || line >= next_registration_line
                || time < registration.time.unwrap_or(0.0)
            {
                continue;
            }
            if let Some(pose) = position {
                if let Some((prior_time, prior)) = previous {
                    if time - prior_time < MAX_GAP_S {
                        let is_future = time > self.cursor;
                        let width = if is_future {
                            1.4
                        } else if layer == 0 {
                            2.5
                        } else {
                            1.7
                        };
                        overlays::stroke(
                            ground(prior[0], prior[1], height),
                            ground(pose[0], pose[1], height),
                            width,
                            self.color(time, color),
                            !is_future,
                        );
                    }
                }
                previous = Some((time, pose));
            }
        }
    }

    pub(super) fn draw_simulation(self, session: &Session, color: Color) {
        let mut previous_sample = None;
        let mut previous_point: Option<[f32; 2]> = None;
        for PoseSample { time, position, .. } in
            self.positions(session, ozton_sim_opt::recording::TRUTH_POSE_STREAM)
        {
            let Some(pose) = position else {
                previous_point = None;
                continue;
            };
            if previous_sample.is_some_and(|prior_time| time - prior_time >= MAX_GAP_S) {
                previous_point = None;
            }
            previous_sample = Some(time);
            if let Some(prior) = previous_point {
                if (pose[0] - prior[0]).hypot(pose[1] - prior[1]) < SIM_POINT_SPACING_M {
                    continue;
                }
                let is_future = time > self.cursor;
                overlays::stroke(
                    ground(prior[0], prior[1], 0.022),
                    ground(pose[0], pose[1], 0.022),
                    if is_future { 1.5 } else { 2.6 },
                    self.color(time, color),
                    !is_future,
                );
            }
            previous_point = Some(pose);
        }
    }
}

#[test]
fn simulation_trail_clips_history_and_fades_future_without_crossing_gaps() {
    use std::time::Duration;

    use ozton_log as wire;

    use crate::render3d::{self, Camera3D};

    let mut recording = wire::FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    let times_ms = [
        0, 100, 31_000, 31_100, 31_200, 32_000, 32_100, 62_000, 62_100,
    ];
    for time_ms in times_ms {
        wire::RobotPose::new(wire::PoseMethod::Truth, [time_ms as f64 / 1000.0, 0.0, 0.0])
            .encode(&mut frame, Duration::from_millis(time_ms), [])
            .unwrap();
        recording.extend_from_slice(&frame);
    }

    let sessions = crate::log::parse(recording.as_slice()).unwrap();
    let render = |trail: Trail| {
        render3d::set_camera(&Camera3D::default(), Default::default());
        trail.draw_simulation(&sessions[0], Color::new(1.0, 1.0, 1.0, 1.0));
        render3d::take_scene_pass().unwrap().lines
    };
    let recent = render(Trail::new(31.1, false, false));
    assert_eq!(recent.len(), 1);
    assert_eq!(recent[0].a[0], 31.0);
    let preview = render(Trail::new(31.1, false, true));
    assert_eq!(preview.len(), 3);
    assert_eq!(preview[0].color_b[3], 1.0);
    assert_eq!(preview[1].color_a[3], 0.25);
    assert_eq!(preview[2].a[0], 32.0);
    let full = render(Trail::new(31.1, true, true));
    assert_eq!(full.len(), 5);
}

#[cfg(test)]
mod benchmark;
