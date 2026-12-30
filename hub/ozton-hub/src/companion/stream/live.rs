//! A single live source with independent image and motion encoding budgets.
use std::{
    sync::{Arc, Mutex},
    time::Duration,
};

use axum::{
    extract::{Path, State},
    http::{header, HeaderMap, StatusCode},
    response::Response,
    Json,
};
use futures_util::stream;
use tokio::time::Interval;

use super::{
    clock, feedback::Viewer, motion, response, sample::sample, subscription::Subscription, wire,
    Connection, ViewRequest, HEARTBEAT,
};

const VIEW_INTERVAL: Duration = Duration::from_millis(40);

pub(in crate::companion) async fn live(
    State(state): State<Connection>,
    Path(revision): Path<u64>,
    headers: HeaderMap,
    Json(view): Json<ViewRequest>,
) -> Result<Response, StatusCode> {
    if !view.valid() || view.pick.is_some() || view.job.is_some() == view.session.is_some() {
        return Err(StatusCode::BAD_REQUEST);
    }
    let subscription = Subscription::select(&headers, view.motion)?;
    let session = subscription.session(&state, &view)?;
    let mut nonce = [0; 16];
    getrandom::fill(&mut nonce).map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
    let stream_id = hex::encode(nonce);
    let viewer = Arc::new(Mutex::new(Viewer {
        _session: session,
        view,
        sent: 0,
        displayed: 0,
        installing: 0,
    }));
    {
        let mut viewers = state.viewers.lock().unwrap();
        viewers.retain(|_, v| v.strong_count() > 0);
        viewers.insert(stream_id.clone(), Arc::downgrade(&viewer));
    }
    let period = if subscription.motion() {
        Duration::from_secs_f64(1. / 60.)
    } else {
        VIEW_INTERVAL
    };
    let gzip = subscription.motion() && wire::accepts_gzip(&headers);
    let feed = Live {
        state,
        viewer,
        stream_id,
        revision,
        subscription,
        timer: clock(period),
        previous: None,
        mesh: motion::MeshCache::default(),
        wire: wire::Wire::new(gzip),
    };
    let mut reply = response(stream::unfold(Some(feed), |feed| async {
        let mut feed = feed?;
        if let Some(bytes) = feed.next().await {
            Some((Ok(bytes), Some(feed)))
        } else {
            feed.wire.finish().map(|tail| (Ok(tail), None))
        }
    }));
    let fields = reply.headers_mut();
    subscription.confirm(fields);
    fields.insert(
        header::VARY,
        header::HeaderValue::from_static("Accept-Encoding, Ozton-Subscription"),
    );
    if gzip {
        fields.insert(
            header::CONTENT_ENCODING,
            header::HeaderValue::from_static("gzip"),
        );
    }
    Ok(reply)
}

struct Live {
    state: Connection,
    viewer: Arc<Mutex<Viewer>>,
    stream_id: String,
    revision: u64,
    subscription: Subscription,
    timer: Interval,
    previous: Option<(crate::companion::FieldSnapshot, ViewRequest)>,
    mesh: motion::MeshCache,
    wire: wire::Wire,
}

impl Live {
    async fn next(&mut self) -> Option<Vec<u8>> {
        let start = tokio::time::Instant::now();
        let subscription = self.subscription;
        loop {
            self.timer.tick().await;
            if subscription.motion() && !self.state.data.lock().ok()?.motion {
                return None;
            }
            let view = {
                let active = self.viewer.lock().ok()?;
                if let Some(timeout) = active.blocked() {
                    if start.elapsed() >= timeout {
                        return None;
                    }
                    continue;
                }
                active.view.clone()
            };
            let Some(sample) = sample(&self.state, self.revision, &view)
                .filter(|sample| subscription != Subscription::Telemetry || sample.live.is_some())
            else {
                if start.elapsed() >= HEARTBEAT {
                    return None;
                }
                continue;
            };
            let frame = sample.frame;
            if self
                .previous
                .as_ref()
                .is_some_and(|(last, camera)| *last == frame && *camera == view)
                && start.elapsed() < HEARTBEAT
            {
                continue;
            }
            let sequence = self.viewer.lock().ok()?.sent + 1;
            let id = self.stream_id.clone();
            let camera = view.clone();
            let slots = if subscription.motion() {
                &self.state.motion
            } else {
                &self.state.renders
            };
            let permit = slots.clone().acquire_owned().await.ok()?;
            let mut mesh = std::mem::take(&mut self.mesh);
            let mut wire = std::mem::take(&mut self.wire);
            let (bytes, next, encoder, install) = tokio::task::spawn_blocking(move || {
                let _permit = permit;
                let (bytes, install) = match subscription {
                    Subscription::Render(format) => {
                        mesh.encode(sample, &id, sequence, &camera, format, &mut wire)?
                    }
                    Subscription::Telemetry => (
                        wire.telemetry(sample.live.as_deref()?, &id, sequence)
                            .ok()?,
                        false,
                    ),
                    Subscription::Jpeg => (sample.jpeg(camera, sequence, &id, &mut wire)?, false),
                };
                Some((bytes, mesh, wire, install))
            })
            .await
            .ok()??;
            if subscription.motion() && !self.state.data.lock().ok()?.motion {
                return None;
            }
            let mut active = self.viewer.lock().ok()?;
            active.sent = sequence;
            if install {
                active.installing = sequence;
            }
            self.mesh = next;
            self.wire = encoder;
            self.previous = Some((frame, view));
            return Some(bytes);
        }
    }
}
