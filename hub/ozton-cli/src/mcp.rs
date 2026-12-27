//! Local MCP over stdio. Workspace queries can use a running Hub's session.
use std::sync::Arc;

use rmcp::{
    model::{
        CallToolRequestParams, CallToolResponse, CallToolResult, ContentBlock, Implementation,
        ListToolsResult, PaginatedRequestParams, ServerCapabilities, ServerConfig, Tool,
        ToolAnnotations,
    },
    service::RequestContext,
    ErrorData, RoleServer, ServerHandler, ServiceExt,
};

use crate::{commands::tools, diagnostics};

mod call;
#[cfg(test)]
mod tests;

#[derive(Default)]
struct Server {
    calls: Arc<tokio::sync::Mutex<()>>,
}

impl ServerHandler for Server {
    fn get_info(&self) -> ServerConfig {
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(Implementation::new("ozton-hub", env!("CARGO_PKG_VERSION")))
            .with_instructions("Call workspace_state first to see the open project, recording, or live USB capture in the running Ozton Hub. Log analysis tools default to the currently open Hub log/session when 'log' is omitted.")
    }

    async fn list_tools(
        &self,
        _: Option<PaginatedRequestParams>,
        _: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, ErrorData> {
        Ok(ListToolsResult::with_all_items(definitions()))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        _: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, ErrorData> {
        // A project mutation must finish even if the client cancels its request.
        let guard = Arc::clone(&self.calls).lock_owned().await;
        let result = tokio::task::spawn_blocking(move || {
            let _guard = guard;
            invoke(request)
        })
        .await
        .map_err(|error| ErrorData::internal_error(error.to_string(), None))?;
        Ok(result.into())
    }
}

fn definitions() -> Vec<Tool> {
    tools()
        .map(|(name, tool)| {
            Tool::new(name, tool.description, (tool.schema)()).with_annotations(
                ToolAnnotations::new()
                    .read_only(tool.read_only)
                    .destructive(false),
            )
        })
        .collect()
}

fn invoke(request: CallToolRequestParams) -> CallToolResult {
    let name = request.name.as_ref();
    let tool = tools().find_map(|(candidate, tool)| (candidate == name).then_some(tool));
    let label = tool.map_or("unknown-tool", |_| name);
    match diagnostics::operation(label, || {
        let tool = tool.ok_or("Unknown tool")?;
        let input = (tool.decode)(request.arguments.unwrap_or_default())?;
        call::call(name, tool, &input)
    }) {
        Ok(result) => CallToolResult::success(vec![ContentBlock::text(result.to_string())]),
        Err(error) => CallToolResult::error(vec![ContentBlock::text(error)]),
    }
}

pub fn serve() -> Result<(), String> {
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_time()
        .build()
        .map_err(|error| error.to_string())?;
    runtime.block_on(async {
        Server::default()
            .serve(rmcp::transport::stdio())
            .await
            .map_err(|error| error.to_string())?
            .waiting()
            .await
            .map_err(|error| error.to_string())?;
        Ok(())
    })
}
