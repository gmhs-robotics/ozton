//! Shared inventory for MCP discovery and execution.
pub(crate) struct Command {
    pub name: &'static str,
    pub tool: Tool,
}
pub struct Tool {
    pub description: &'static str,
    pub schema: fn() -> serde_json::Map<String, serde_json::Value>,
    pub decode: fn(
        serde_json::Map<String, serde_json::Value>,
    ) -> Result<serde_json::Value, crate::WorkspaceError>,
    pub session: bool,
    pub read_only: bool,
}
pub(crate) fn commands() -> impl Iterator<Item = &'static Command> {
    recordings::COMMANDS
        .iter()
        .chain(project::COMMANDS)
        .chain(simulation::COMMANDS)
        .chain(DESKTOP)
}

pub fn canonical_name(name: &str) -> &str {
    match name {
        "sim_import_onshape" => "robot_import_onshape",
        name => name,
    }
}

pub fn tools() -> impl Iterator<Item = (String, &'static Tool)> {
    commands().map(|command| (command.name.replace('-', "_"), &command.tool))
}
// Discovery and validation share the same named parameter types.
macro_rules! tool {
    ($description:expr, $session:expr, $read_only:expr; $($key:ident: $ty:ty),* $(,)?) => {{
        #[derive(serde::Deserialize, serde::Serialize, schemars::JsonSchema)]
        #[serde(deny_unknown_fields)]
        struct Arguments {
            $($key: $ty),*
        }

        Tool {
            description: $description,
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
                    ?;
                serde_json::to_value(args).map_err(Into::into)
            },
            session: $session,
            read_only: $read_only,
        }
    }};
}

const DESKTOP: &[Command] = &[
    Command {
        name: "hub-field",
        tool: tool!("Manage Field sessions. Use workspace_state for IDs, publishers, devices, capabilities and calibration results. Omit session on add to start a new session. Use hub_open_recording for immutable files. Pairing requires local confirmation. Only simulated robots accept remote field control.",false,false;action:crate::field::Action,),
    },
    Command {
        name: "calibrate-sessions",
        tool: tool!("Calibrate from physical and optional camera OZLOG sessions. Runs a complete Ultra-quality simulation of the trusted project and returns proposed changes. The last physical run validates a multi-run fit.",false,false;directory:Option<String>,sessions:Vec<String>,),
    },
    Command {
        name: "hub-open-project",
        tool: tool!("Ask the running Hub to open a project directory using its normal save and transition prompts. Check workspace_state after loading.",false,false;directory:String,),
    },
    Command {
        name: "hub-open-recording",
        tool: tool!("Open a saved recording in the running Hub. Check workspace_state after loading.",false,false;log:String,),
    },
    Command {
        name: "hub-seek-replay",
        tool: tool!("Pause the active Field replay at a session-relative time in seconds.",false,false;time_s:f64,),
    },
];

mod project;
mod recordings;

mod simulation;
