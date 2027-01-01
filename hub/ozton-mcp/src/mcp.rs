//! Streamable HTTP sessions share the Ozton workspace backend.
use std::sync::Arc;

use ozton_workspace::{
    commands::tools,
    instance::{Desktop, DesktopSession},
    Request, WorkspaceError,
};
mod http;
pub use http::Host;
use rmcp::{
    model::{
        CallToolRequestParams, CallToolResponse, CallToolResult, ContentBlock, Implementation,
        ListToolsResult, PaginatedRequestParams, ServerCapabilities, ServerConfig, Tool,
        ToolAnnotations,
    },
    service::RequestContext,
    ErrorData, RoleServer, ServerHandler,
};
use serde_json::json;

use crate::diagnostics;

#[derive(Clone, Copy, serde::Deserialize, serde::Serialize)]
#[serde(default)]
pub struct Settings {
    pub host: std::net::IpAddr,
    pub port: u16,
    pub read_only: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            read_only: false,
            host: std::net::Ipv4Addr::LOCALHOST.into(),
            port: 8721,
        }
    }
}

struct Server {
    settings: Settings,
    id: String,
    desktop: Desktop,
    stop: tokio_util::sync::CancellationToken,
    calls: Arc<tokio::sync::Mutex<Option<DesktopSession>>>,
}

impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(Implementation::new("ozton", env!("CARGO_PKG_VERSION")))
            .with_instructions("Start with recent_activity to diagnose what just happened in Hub without running code. Use output_history for older or filtered diagnostics and workspace_state for detailed Field context. Omit directory or log to use the approved Hub project or active recording. Use runs to locate saved logs, sim_job_results to filter existing trials, then events or telemetry_window with log or job_id and run_id. Times are session-relative seconds, session indices start at zero. Only when new tests are needed, use sim_routes, sim_job_submit with save_logs=all, and sim_job_status. Never actuate physical hardware.")
    }

    async fn list_tools(
        &self,
        _: Option<PaginatedRequestParams>,
        _: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, ErrorData> {
        Ok(ListToolsResult::with_all_items(definitions(self.settings)))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        _: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, ErrorData> {
        // A project mutation must finish even if the client cancels its request.
        let settings = self.settings;
        let id = self.id.clone();
        let desktop = self.desktop.clone();
        let stop = self.stop.clone();
        let mut guard = Arc::clone(&self.calls).lock_owned().await;
        let result = tokio::task::spawn_blocking(move || {
            if stop.is_cancelled() {
                return CallToolResult::error(vec![ContentBlock::text("MCP access revoked")]);
            }
            if guard.is_none() {
                match desktop.connect(format!("MCP {id}"), settings.read_only) {
                    Ok(session) => *guard = Some(session),
                    Err(error) => {
                        return CallToolResult::error(vec![ContentBlock::text(error.to_string())])
                    }
                }
            }
            let Some(session) = guard.as_mut() else {
                return CallToolResult::error(vec![ContentBlock::text("Hub disconnected")]);
            };
            invoke(request, settings, &id, session)
        })
        .await
        .map_err(|error| ErrorData::internal_error(error.to_string(), None))?;
        Ok(result.into())
    }
}

fn definitions(settings: Settings) -> Vec<Tool> {
    let diagnostics = Tool::new(
        "diagnostics_path",
        "Locate the diagnostics directory and this Hub's journal.",
        serde_json::Map::from_iter([
            ("type".into(), json!("object")),
            ("properties".into(), json!({})),
            ("additionalProperties".into(), json!(false)),
        ]),
    )
    .with_annotations(ToolAnnotations::new().read_only(true).destructive(false));
    tools()
        .filter(|(_, tool)| !settings.read_only || tool.read_only)
        .map(|(name, tool)| {
            Tool::new(name, tool.description, (tool.schema)()).with_annotations(
                ToolAnnotations::new()
                    .read_only(tool.read_only)
                    .destructive(false),
            )
        })
        .chain([diagnostics])
        .collect()
}

fn invoke(
    request: CallToolRequestParams,
    settings: Settings,
    client: &str,
    backend: &mut DesktopSession,
) -> CallToolResult {
    let name = ozton_workspace::commands::canonical_name(&request.name);
    let tool = tools().find_map(|(candidate, tool)| (candidate == name).then_some(tool));
    let label = if tool.is_some() || name == "diagnostics_path" {
        name
    } else {
        "unknown-tool"
    };
    match diagnostics::operation(
        &format!("client={client} {label}"),
        || -> Result<_, WorkspaceError> {
            if name == "diagnostics_path" {
                if request.arguments.as_ref().is_some_and(|a| !a.is_empty()) {
                    return Err("diagnostics_path takes no arguments".into());
                }
                return Ok(
                    json!({"schema_version":1,"command":"diagnostics-path","result":{
                        "directory":ozton_workspace::journal::directory(),"journal": diagnostics::path()
                    }}),
                );
            }
            let tool = tool.ok_or("Unknown tool")?;
            if settings.read_only && !tool.read_only {
                return Err("This MCP session is read-only".into());
            }
            let mut arguments = request.arguments.unwrap_or_default();
            for key in [
                "log",
                "directory",
                "manifest",
                "left_log",
                "right_log",
                "out_log",
                "output_log",
            ] {
                if let Some(serde_json::Value::String(path)) = arguments.get_mut(key) {
                    *path = std::path::absolute(&*path)?.to_string_lossy().into_owned();
                }
            }
            let sessions = match name {
                "calibrate_sessions" => arguments.get_mut("sessions"),
                "hub_field" => arguments
                    .get_mut("action")
                    .and_then(|action| action.get_mut("sessions")),
                _ => None,
            };
            if let Some(serde_json::Value::Array(paths)) = sessions {
                for value in paths {
                    if let serde_json::Value::String(path) = value {
                        *path = std::path::absolute(&*path)?.to_string_lossy().into_owned();
                    }
                }
            }
            let request = Request {
                name: name.to_owned(),
                arguments,
            };
            let result = backend.execute(request)?;
            if name == "sim_job_submit" {
                if let Some(id) = result["result"]["job_id"].as_str() {
                    diagnostics::event(
                        "INFO",
                        &format!("client={client} queued simulation job {id}"),
                    );
                }
            }
            Ok(result)
        },
    ) {
        Ok(result) => CallToolResult::structured(result),
        Err(error) => CallToolResult::error(vec![ContentBlock::text(error.to_string())]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tool_definitions_expose_shared_sim_tools_and_enforce_read_only() {
        let names = |settings| {
            definitions(settings)
                .into_iter()
                .map(|tool| tool.name.into_owned())
                .collect::<Vec<_>>()
        };

        let writable = names(Settings::default());
        for expected in [
            "sim_routes",
            "sim_job_submit",
            "sim_job_status",
            "sim_job_cancel",
            "sim_run",
            "sim_batch",
        ] {
            assert!(writable.iter().any(|name| name == expected));
        }

        let read_only = names(Settings {
            read_only: true,
            ..Settings::default()
        });
        for name in [
            "sim_job_status",
            "sim_job_results",
            "recent_activity",
            "output_history",
            "telemetry_window",
            "events",
        ] {
            assert!(
                read_only.iter().any(|candidate| candidate == name),
                "{name}"
            );
        }
        for write_only in [
            "calibrate_sessions",
            "sim_routes",
            "sim_job_submit",
            "sim_job_cancel",
            "sim_run",
            "sim_batch",
        ] {
            assert!(!read_only.iter().any(|name| name == write_only));
        }
    }
}
