//! Restricted to replay transport and cancellation of this project's simulation jobs.
use std::time::Duration;

use axum::{
    extract::{Request, State},
    http::StatusCode,
};
use serde::Deserialize;
use tokio::sync::oneshot;

use super::{http, identity::Pairing, Listener};

#[derive(Deserialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum Control {
    Cancel { job: String },
    Play { session: u64 },
    Pause { session: u64 },
    Seek { session: u64, seconds: f64 },
    Step { session: u64, forward: bool },
}

pub(crate) struct Pending {
    pub command: Control,
    pub reply: oneshot::Sender<bool>,
}

impl Listener {
    pub fn motion_enabled(&self) -> bool {
        self.data.lock().unwrap().motion
    }

    pub fn set_motion(&self, enabled: bool) -> Result<(), crate::HubError> {
        if self.certificate_fingerprint.is_none() {
            return Err("Pair over private HTTPS first".into());
        }
        Pairing::update(&self.token, |p| p.images_only = !enabled)?;
        self.data.lock().unwrap().motion = enabled;
        Ok(())
    }

    pub fn controls_enabled(&self) -> bool {
        self.data.lock().unwrap().controls
    }

    pub fn set_controls(&self, enabled: bool) -> Result<(), crate::HubError> {
        if self.certificate_fingerprint.is_none() {
            return Err("Pair over private HTTPS first".into());
        }
        Pairing::update(&self.token, |p| p.controls = enabled)?;
        let mut data = self.data.lock().unwrap();
        data.controls = enabled;
        data.commands.clear();
        Ok(())
    }

    pub fn next_control(&self) -> Option<Pending> {
        self.data.lock().unwrap().commands.pop_front()
    }
}

pub(super) async fn submit(
    State(state): State<http::Connection>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    let body = http::body(request, "application/json", 512).await?;
    let command: Control = serde_json::from_slice(&body).map_err(|_| StatusCode::BAD_REQUEST)?;
    let (reply, result) = oneshot::channel();
    {
        let mut data = state.data.lock().unwrap();
        if !data.controls {
            return Err(StatusCode::FORBIDDEN);
        }
        if let Control::Cancel { job } = command {
            let root = data
                .runs_dir
                .as_deref()
                .and_then(std::path::Path::parent)
                .ok_or(StatusCode::NOT_FOUND)?;
            return ozton_simulation_runner::batch::jobs::cancel_scoped(&job, Some(root))
                .map(|_| StatusCode::NO_CONTENT)
                .ok_or(StatusCode::NOT_FOUND);
        }
        if data.commands.len() >= 8 {
            return Err(StatusCode::TOO_MANY_REQUESTS);
        }
        data.commands.push_back(Pending { command, reply });
    }
    match tokio::time::timeout(Duration::from_secs(2), result).await {
        Ok(Ok(true)) => Ok(StatusCode::NO_CONTENT),
        _ => Err(StatusCode::CONFLICT),
    }
}
