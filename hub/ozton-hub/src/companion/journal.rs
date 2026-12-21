//! Bounded, authenticated iPhone events in the desktop Hub journal.
use std::time::{Duration, Instant};

use axum::{
    extract::{Path, Request, State},
    http::StatusCode,
};
use serde::Deserialize;

use super::http::{Connection, body, validate_id};

#[derive(Deserialize)]
struct Batch {
    events: Vec<Event>,
}

#[derive(Deserialize)]
struct Event {
    time_unix_ms: u64,
    level: Level,
    component: Component,
    message: String,
}

#[derive(Deserialize)]
#[serde(rename_all = "UPPERCASE")]
enum Level {
    Info,
    Warn,
    Error,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum Component {
    Scanner,
    Connection,
    Capture,
}

pub(super) async fn ingest(
    State(state): State<Connection>,
    Path(id): Path<String>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    validate_id(&id)?;
    let bytes = body(request, "application/json", 8 * 1024).await?;
    let batch: Batch = serde_json::from_slice(&bytes).map_err(|_| StatusCode::BAD_REQUEST)?;
    if !(1..=16).contains(&batch.events.len())
        || batch.events.iter().any(|event| {
            event.time_unix_ms == 0
                || event.message.is_empty()
                || event.message.chars().count() > 256
                || event.message.chars().any(char::is_control)
        })
    {
        return Err(StatusCode::BAD_REQUEST);
    }

    {
        let mut data = state.data.lock().expect("companion data lock poisoned");
        if data
            .last_diagnostic_batch
            .is_some_and(|last| last.elapsed() < Duration::from_millis(100))
        {
            return Err(StatusCode::TOO_MANY_REQUESTS);
        }
        data.last_diagnostic_batch = Some(Instant::now());
    }
    tokio::task::spawn_blocking(move || {
        let messages: Vec<_> = batch
            .events
            .into_iter()
            .map(|event| {
                let level = match event.level {
                    Level::Info => "INFO",
                    Level::Warn => "WARN",
                    Level::Error => "ERROR",
                };
                let component = match event.component {
                    Component::Scanner => "scanner",
                    Component::Connection => "connection",
                    Component::Capture => "capture",
                };
                (
                    level,
                    format!(
                        "{id} {component} captured_at_ms={} {}",
                        event.time_unix_ms, event.message
                    ),
                )
            })
            .collect();
        let events: Vec<_> = messages
            .iter()
            .map(|(level, message)| ozton_analysis::journal::Event {
                level,
                source: "iPhone",
                message,
            })
            .collect();
        crate::desktop_journal::receive(&events).map_err(|error| {
            eprintln!("iPhone diagnostic batch could not be saved: {error}");
            StatusCode::SERVICE_UNAVAILABLE
        })
    })
    .await
    .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)??;
    Ok(StatusCode::NO_CONTENT)
}
