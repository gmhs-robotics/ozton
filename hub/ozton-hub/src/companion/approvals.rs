//! A paired phone and the desktop answer the same connection request.
use axum::{
    extract::{Request, State},
    http::StatusCode,
};
use ozton_workspace::instance::Agent;
use serde::Deserialize;
use serde_json::{json, Value};

use super::{http, identity::Pairing, Listener};

#[derive(Default)]
pub(super) struct Requests(Vec<(String, Agent)>);

impl Requests {
    fn sync(&mut self, agents: &[Agent]) {
        self.0.retain(|(_, agent)| agent.pending());
        for agent in agents.iter().filter(|agent| agent.pending()) {
            if self.0.iter().any(|(_, a)| a.id == agent.id) {
                continue;
            }
            // Process-local numeric IDs can be reused after a restart. A new
            // listener or a renewed opt-in must also invalidate old buttons.
            let mut nonce = [0; 16];
            if getrandom::fill(&mut nonce).is_ok() {
                self.0.push((hex::encode(nonce), agent.clone()));
            }
        }
    }

    pub(super) fn status(&self) -> Value {
        self.0
            .iter()
            .filter(|(_, agent)| agent.pending())
            .map(|(id, agent)| json!({"id":id,"client":agent.name,"read_only":agent.read_only}))
            .collect::<Vec<_>>()
            .into()
    }
}

impl Listener {
    pub(crate) fn approvals_enabled(&self) -> bool {
        self.data.lock().is_ok_and(|data| data.approvals.is_some())
    }

    pub(crate) fn set_approvals(&self, enabled: bool) -> Result<(), crate::HubError> {
        if self.certificate_fingerprint.is_none() {
            return Err("Connect a private HTTPS listener first".into());
        }
        Pairing::update(&self.token, |p| p.mcp_approvals = enabled)?;
        let mut data = self.data.lock().expect("companion data lock poisoned");
        data.approvals = enabled.then(Requests::default);
        data.agents.clear();
        Ok(())
    }

    pub(crate) fn publish_approvals(&self, agents: &[Agent]) {
        // Skip a busy frame instead of blocking the UI during a status poll.
        if let Ok(mut data) = self.data.try_lock() {
            if let Some(requests) = &mut data.approvals {
                requests.sync(agents);
                data.agents.clear();
                data.agents.extend_from_slice(agents);
            }
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Decision {
    id: String,
    allow: bool,
}

pub(super) async fn decide(
    State(state): State<http::Connection>,
    request: Request,
) -> Result<StatusCode, StatusCode> {
    let body = http::body(request, "application/json", 256).await?;
    let decision: Decision = serde_json::from_slice(&body).map_err(|_| StatusCode::BAD_REQUEST)?;
    let data = state
        .data
        .lock()
        .map_err(|_| StatusCode::INTERNAL_SERVER_ERROR)?;
    let requests = data.approvals.as_ref().ok_or(StatusCode::FORBIDDEN)?;
    let (_, agent) = requests
        .0
        .iter()
        .find(|(id, _)| id == &decision.id)
        .ok_or(StatusCode::CONFLICT)?;
    agent
        .decide(decision.allow)
        .then_some(StatusCode::NO_CONTENT)
        .ok_or(StatusCode::CONFLICT)
}

#[cfg(test)]
mod tests;
