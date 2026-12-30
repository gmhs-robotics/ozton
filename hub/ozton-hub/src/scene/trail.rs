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
        history: &Session,
        session: &Session,
        stream: &str,
        layer: usize,
        registration: &Row,
        next_registration_line: usize,
    ) {
        let height = 0.01 + layer as f32 * 0.003;
        let color = path_color(layer);
        let mut previous: Option<(f64, [f32; 2])> = None;
        // A live USB window overlaps the recording. Draw its unpublished tail
        // once, keeping the full trail without copying history on every frame.
        let tail = (!std::ptr::eq(history, session)).then_some(session);
        let positions = self.positions(history, stream).chain(
            tail.into_iter()
                .flat_map(|s| self.positions(s, stream))
                .filter(|p| p.time > history.duration),
        );
        for PoseSample {
            time,
            line,
            position,
        } in positions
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
            self.positions(session, ozton_analysis::recording::TRUTH_POSE_STREAM)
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
