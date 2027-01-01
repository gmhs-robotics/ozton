//! A pull-driven HTTP body keeps one render in flight and skips missed ticks.
//! Each packet starts with two big-endian u32 lengths, then JSON and an optional binary payload.
use std::{convert::Infallible, time::Duration};

use axum::{
    body::Body,
    extract::State,
    http::header,
    response::{IntoResponse, Response},
};
use futures_util::stream::{self, Stream};
use tokio::time::{interval, Interval, MissedTickBehavior};

mod motion;
mod sample {
    use std::sync::Arc;

    use ozton_simulation_runner::batch::jobs;
    use ozton_simulator::protocol::LiveScene;
    use serde_json::json;

    use crate::companion::{
        http::Connection,
        robot::{Rendered, RobotView, ViewRequest},
        FieldSnapshot,
    };

    pub(super) struct Sample {
        pub(super) model: RobotView,
        pub(super) live: Option<Arc<LiveScene>>,
        pub(super) recording: Option<Arc<crate::log::Session>>,
        pub(super) frame: FieldSnapshot,
    }

    pub(super) fn sample(state: &Connection, revision: u64, view: &ViewRequest) -> Option<Sample> {
        let data = state.data.lock().ok()?;
        let model = data
            .robot
            .as_ref()
            .filter(|v| v.revision == revision)?
            .clone();
        let (live, recording, mut frame) = if let Some(id) = view.session {
            let session = data.sessions.iter().find(|s| s.id == id)?;
            (
                session.viewport.as_ref().and_then(|v| v.sample()),
                session.recording.clone(),
                session.frame?,
            )
        } else {
            let root = data.project_root.as_ref()?.to_owned();
            drop(data);
            (
                Some(jobs::watch(&root, view.job.as_deref()?, view.worker?)?),
                None,
                FieldSnapshot {
                    entity: 0,
                    policy: Default::default(),
                    clockwise: false,
                    layout: crate::scene::FieldLayout::Match,
                    seconds: 0.,
                    duration: 0.,
                    pose: None,
                    source: Some("Simulation"),
                },
            )
        };
        if let Some(scene) = &live {
            let query = ozton_scene::resolution::Query {
                latest: Some(scene),
                ..Default::default()
            };
            frame.seconds = query.time();
            let p = query.truth().ok()?.value.pose;
            frame.pose = Some([p.x, p.y, p.heading]);
        }
        Some(Sample {
            model,
            live,
            recording,
            frame,
        })
    }

    impl Sample {
        pub(super) fn jpeg(
            self,
            mut camera: ViewRequest,
            sequence: u64,
            stream: &str,
            wire: &mut super::wire::Wire,
        ) -> Option<Vec<u8>> {
            let frame = self.frame;
            camera.pose = frame.pose;
            let recording = Some((self.recording.as_deref(), frame));
            // Keep high-resolution stills for picking. Live views have a smaller network budget.
            const LIVE_SIZE: u32 = 512;
            let Rendered::Frame { projection, jpeg } = camera
                .render_frame(self.model, self.live, recording, LIVE_SIZE)
                .ok()?
            else {
                return None;
            };
            let info = serde_json::to_vec(&json!({
                "projection": projection, "frame": frame, "sequence": sequence, "stream": stream,
            }))
            .ok()?;
            wire.send(&info, &[&jpeg]).ok()
        }
    }
}
mod subscription;
mod wire;

use super::{
    http::{snapshot, Connection},
    robot::ViewRequest,
};

const HEARTBEAT: Duration = Duration::from_secs(1);
const STATUS_INTERVAL: Duration = Duration::from_millis(150);

fn clock(period: Duration) -> Interval {
    let mut timer = interval(period);
    timer.set_missed_tick_behavior(MissedTickBehavior::Skip);
    timer
}

fn response(stream: impl Stream<Item = Result<Vec<u8>, Infallible>> + Send + 'static) -> Response {
    (
        [
            (header::CONTENT_TYPE, "application/vnd.ozton.stream"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        Body::from_stream(stream),
    )
        .into_response()
}

pub(super) async fn events(
    State(state): State<Connection>,
    headers: axum::http::HeaderMap,
) -> Response {
    if headers
        .get("ozton-subscription")
        .is_some_and(|value| value == "presence")
    {
        return response(stream::unfold(clock(HEARTBEAT), |mut timer| async move {
            timer.tick().await;
            Some((Ok(wire::Wire::event(b"{}").ok()?), timer))
        }));
    }
    response(stream::unfold(
        (state, clock(STATUS_INTERVAL), Vec::new()),
        |(state, mut timer, previous)| async move {
            // Heartbeats bound disconnect detection even with an idle workspace.
            let start = tokio::time::Instant::now();
            loop {
                timer.tick().await;
                let bytes = serde_json::to_vec(&snapshot(&state)).ok()?;
                if bytes != previous || start.elapsed() >= HEARTBEAT {
                    let event = wire::Wire::event(&bytes).ok()?;
                    return Some((Ok(event), (state, timer, bytes)));
                }
            }
        },
    ))
}

mod feedback {
    //! Cumulative acknowledgments bound queued frames across HTTP and TCP.
    use std::{
        collections::HashMap,
        sync::{Arc, Mutex, Weak},
    };

    use axum::{extract::State, http::StatusCode, Json};

    use super::{Connection, ViewRequest};

    pub(in crate::companion) type Viewers = Arc<Mutex<HashMap<String, Weak<Mutex<Viewer>>>>>;

    pub(in crate::companion) struct Viewer {
        pub(super) _session: Option<Arc<()>>,
        pub(super) view: ViewRequest,
        pub(super) sent: u64,
        pub(super) displayed: u64,
        pub(super) installing: u64,
    }

    #[derive(serde::Deserialize)]
    pub(in crate::companion) struct Feedback {
        stream: String,
        sequence: u64,
        view: ViewRequest,
    }

    pub(in crate::companion) async fn feedback(
        State(state): State<Connection>,
        Json(input): Json<Feedback>,
    ) -> Result<StatusCode, StatusCode> {
        let viewer = state
            .viewers
            .lock()
            .unwrap()
            .get(&input.stream)
            .and_then(Weak::upgrade)
            .ok_or(StatusCode::NOT_FOUND)?;
        let mut active = viewer.lock().unwrap();
        let v = input.view;
        if !v.valid()
            || v.pick.is_some()
            || v.motion != active.view.motion
            || v.job != active.view.job
            || v.worker != active.view.worker
            || v.session != active.view.session
            || input.sequence > active.sent
        {
            return Err(StatusCode::BAD_REQUEST);
        }
        if input.sequence >= active.displayed {
            active.displayed = input.sequence;
            // Local camera gestures need no new server-side rendering. Keep the
            // encoding negotiated on the first request for the whole stream.
            if !v.motion {
                active.view = v;
            }
        }
        Ok(StatusCode::NO_CONTENT)
    }

    impl Viewer {
        pub(super) fn blocked(&self) -> Option<std::time::Duration> {
            use std::time::Duration;
            // Wait for installation before sending any replaceable poses.
            if self.installing > self.displayed {
                return Some(Duration::from_secs(60));
            }
            // Allow 200 ms of small updates on high-RTT links, fewer large JPEGs.
            let limit = if self.view.motion { 12 } else { 3 };
            (self.sent - self.displayed >= limit).then_some(Duration::from_secs(3))
        }
    }
}

pub(super) use feedback::{feedback, Viewers};

mod live;
pub(super) use live::live;

#[cfg(test)]
pub(super) mod tests;

#[cfg(test)]
mod motion_tests;
