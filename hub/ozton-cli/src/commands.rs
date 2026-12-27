//! Shared inventory for CLI help, diagnostics and MCP discovery.
pub(crate) struct Command {
    pub name: &'static str,
    pub tool: Option<Tool>,
}
pub(crate) struct Tool {
    pub description: &'static str,
    pub keys: &'static [&'static str],
    pub schema: fn() -> serde_json::Map<String, serde_json::Value>,
    pub decode: fn(serde_json::Map<String, serde_json::Value>) -> Result<serde_json::Value, String>,
    pub session: bool,
    pub read_only: bool,
}
pub(crate) fn commands() -> impl Iterator<Item = &'static Command> {
    recordings::COMMANDS.iter().chain(project::COMMANDS)
}

pub(crate) fn tools() -> impl Iterator<Item = (String, &'static Tool)> {
    commands().filter_map(|command| Some((command.name.replace('-', "_"), command.tool.as_ref()?)))
}
// Derive validation and discovery from the same parameter types. Keys retain
// positional order for the JSONL and running-Hub command adapters.
macro_rules! tool {
    ($description:expr, $session:expr, $read_only:expr; $($key:ident: $ty:ty),* $(,)?) => {{
        #[derive(serde::Deserialize, serde::Serialize, schemars::JsonSchema)]
        #[serde(deny_unknown_fields)]
        struct Arguments {
            $($key: $ty),*
        }

        Tool {
            description: $description,
            keys: &[$(stringify!($key)),*],
            schema: || {
                let schema = schemars::schema_for!(Arguments);
                let mut object = schema.to_value().as_object().cloned().unwrap_or_default();
                // Keep these members present for clients of the existing catalog.
                object.entry("properties").or_insert_with(|| serde_json::json!({}));
                object.entry("required").or_insert_with(|| serde_json::json!([]));
                object
            },
            decode: |input| {
                let args: Arguments = serde_json::from_value(serde_json::Value::Object(input))
                    .map_err(|error| error.to_string())?;
                serde_json::to_value(args).map_err(|error| error.to_string())
            },
            session: $session,
            read_only: $read_only,
        }
    }};
}

mod project;
mod recordings;

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;

    #[test]
    fn discovery_has_unique_names_and_keeps_privileged_operations_local() {
        let names: HashSet<_> = commands().map(|entry| entry.name).collect();
        assert_eq!(names.len(), commands().count());
        let exposed: HashSet<_> = tools().map(|(name, _)| name).collect();
        assert_eq!(exposed.len(), tools().count());
        for command in ["build", "upload", "serve", "mcp", "export"] {
            assert!(names.contains(command));
            assert!(!exposed.contains(command));
        }
        assert!(exposed.contains("workspace_state"));
        assert!(exposed.contains("sim_batch"));
        assert!(names.iter().all(|name| !name.contains("calibrat")));
    }
}
