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
mod sample;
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

mod feedback;

pub(super) use feedback::{feedback, Viewers};

mod live;
pub(super) use live::live;

#[cfg(test)]
pub(super) mod tests;

#[cfg(test)]
mod motion_tests;
