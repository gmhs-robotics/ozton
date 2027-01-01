//! One approved Hub connection per MCP session. An embedded server must
//! never fall back to unapproved file access if the desktop becomes unavailable.
use ozton_workspace::{instance::Connection, Request, WorkspaceError};
use serde_json::Value;

use super::Settings;

pub(super) struct Backend {
    embedded: bool,
    hub: Option<Connection>,
}

impl Backend {
    pub(super) fn new(embedded: bool) -> Self {
        Self {
            embedded,
            hub: None,
        }
    }

    pub(super) fn authorize(
        &mut self,
        settings: Settings,
        client: &str,
    ) -> Result<(), WorkspaceError> {
        if self.hub.is_none() && (self.embedded || !settings.standalone) {
            self.hub = Connection::connect(client, settings.read_only, settings.standalone)?;
        }
        if self.embedded && self.hub.is_none() {
            return Err("Hub is unavailable".into());
        }
        Ok(())
    }

    pub(super) fn execute(
        &mut self,
        request: Request,
        settings: Settings,
        client: &str,
    ) -> Result<Value, WorkspaceError> {
        // Even explicit-path clients should use the shared scheduler when available.
        if settings.standalone
            && !self.embedded
            && self.hub.is_none()
            && uses_shared_scheduler(&request.name)
        {
            self.hub = Connection::connect(client, settings.read_only, true)?;
        }
        self.authorize(settings, client)?;
        if let Some(hub) = self.hub.as_mut() {
            let result = hub.execute(request);
            if matches!(result, Err(WorkspaceError::Io(_) | WorkspaceError::Json(_))) {
                // Never retry a mutation whose reply may have been lost.
                self.hub = None;
            }
            return result;
        }
        ozton_workspace::execute(request, None, settings.read_only)
    }
}

fn uses_shared_scheduler(name: &str) -> bool {
    matches!(
        name,
        "sim_routes"
            | "sim_job_submit"
            | "sim_job_status"
            | "sim_job_results"
            | "sim_job_cancel"
            | "sim_run"
            | "sim_batch"
    )
}

#[cfg(test)]
mod tests {
    use super::uses_shared_scheduler;

    #[test]
    fn standalone_hub_forwarding_covers_shared_sim_tools() {
        for name in [
            "sim_routes",
            "sim_job_submit",
            "sim_job_status",
            "sim_job_results",
            "sim_job_cancel",
            "sim_run",
            "sim_batch",
        ] {
            assert!(uses_shared_scheduler(name), "{name} should route to Hub");
        }
        for name in ["sim_fields", "workspace_state", "project_info"] {
            assert!(!uses_shared_scheduler(name), "{name} should not route");
        }
    }
}
