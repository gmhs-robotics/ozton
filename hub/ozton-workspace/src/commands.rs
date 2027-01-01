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
        tool: tool!("Calibrate from physical and optional camera OZLOG sessions. Runs an Ultra-quality simulation of the trusted project and fits available samples even when a route stops early. The last physical run validates a multi-run fit.",false,false;directory:Option<String>,sessions:Vec<String>,),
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

mod project {
    use super::{Command, Tool};

    pub(super) const COMMANDS: &[Command] = &[
        Command {
            name: "description-read",
            tool: tool!("Read CAD-derived robot dimensions, devices, and sensor mounts.", false, true;
                directory: Option<String>,
            ),
        },
        Command {
            name: "project-info",
            tool: tool!("Inspect a CAD project, its firmware package, and Cargo metadata.", false, true;
                directory: Option<String>,
            ),
        },
        Command {
            name: "builds",
            tool: tool!("List locally staged immutable firmware builds.", false, true;
                directory: Option<String>,
            ),
        },
        Command {
            name: "verify-build",
            tool: tool!("Verify the checksum of a staged firmware build.", false, true;
                directory: Option<String>,
                id: String,
            ),
        },
        Command {
            name: "behaviors-read",
            tool: tool!("Read the versioned simulation graph library and route assignments.", false, true;
                directory: Option<String>,
            ),
        },
        Command {
            name: "behaviors-save",
            tool: tool!("Validate and save the behavior graphs including route assignments. Read before editing.", false, false;
                directory: Option<String>,
                document_json: String,
            ),
        },
        Command {
            name: "behaviors-assign",
            tool: tool!("Assign an ordered JSON array of profile names to a simulation route. [] clears the assignment.", false, false;
                directory: Option<String>,
                route: String,
                names_json: String,
            ),
        },
        Command {
            name: "robot-import-onshape",
            tool: tool!("Import an Onshape assembly URL into a project's canonical robot.ozton document.", false, false;
                url: String,
                directory: Option<String>,
            ),
        },
        Command {
            name: "sim-fields",
            tool: tool!("List supported project game layouts with dimensions, goals, toggles, and pieces.", false, true;),
        },
        Command {
            name: "init",
            tool: tool!("Create a project with the 28002A CAD assembly.", false, false;
                directory: String,
                name: String,
            ),
        },
        Command {
            name: "validate",
            tool: tool!("Validate a robot project manifest.", false, true;
                manifest: Option<String>,
            ),
        },
        Command {
            name: "import",
            tool: tool!("Import a log into a robot project; never overwrite a log.", false, false;
                directory: Option<String>,
                log: String,
            ),
        },
        Command {
            name: "output-history",
            tool: tool!("Read saved Ozton Output diagnostics, newest journal first, including failed uploads and USB retries. Use source mcp for client activity in Hub. Exact source (e.g. build+upload or usb) and level, message substring, Unix ms lower bound. Follow next_cursor even on empty pages. Limit 1..200.", false, true;
                process: Option<String>, source: Option<String>, level: Option<String>, contains: Option<String>, since_ms: Option<u64>, cursor: Option<String>, limit: Option<usize>,
            ),
        },
        Command {
            name: "runs",
            tool: tool!("Find recent recordings by source (simulation, usb, camera, mixed, sd, archive), commit prefix, route, job or seed without reading telemetry. Set include_batches for all sweeps. Job or seed implies batches. Defaults to 25 newest, max 1000. Follow next_offset. Use inspect on the returned path.", false, true;
                directory: Option<String>, include_batches: Option<bool>, source: Option<String>, commit: Option<String>, route: Option<String>, job: Option<String>, seed: Option<u64>, offset: Option<usize>, limit: Option<usize>,
            ),
        },
    ];
}
mod recordings;

mod simulation {
    use ozton_simulation_runner::UncertaintyConfig;

    use super::{Command, Tool};
    use crate::sim::{
        jobs::Selection,
        sweep::{Axis, Parameters},
    };

    pub(super) const COMMANDS: &[Command] = &[
        Command {
            name: "sim-routes",
            tool: tool!("Prepare the trusted project for simulation and read route choices over virtual USB. Reuses the prepared executable for subsequent jobs. Set rebuild=true after editing the project to prepare a new executable.",false,false;
                directory:Option<String>, rebuild:Option<bool>,
            ),
        },
        Command {
            name: "sim-job-submit",
            tool: tool!("Queue single, batch, readiness or optimize_auton. Readiness or an uncertainty object pairs each nominal run with a perturbed run. Use {} for default ranges and ±12.7 mm, ±3 degrees of placement jitter. Override ranges with [min,max]. Use sim_routes then pass routes as labels or bindings with optional placement and start_pose [x_m,y_m,heading_rad]. Each route and candidate shares the seeds and one host build. Parameter names must start with OZTON_PARAM_. Save logs with none, failures or all. At most 512 runs.",false,false;
                directory:Option<String>, label:Option<String>, kind:Option<String>, route:Option<String>, routes:Option<Vec<Selection>>,
                placement:Option<String>,start_pose:Option<[f64;3]>,field:Option<String>, mode:Option<String>, duration_s:Option<f64>,
                count:Option<usize>, seed:Option<u64>, seeds:Option<Vec<u64>>, workers:Option<usize>,
                jitter_mm:Option<f64>, heading_jitter_deg:Option<f64>, save_logs:Option<String>,
                candidates:Option<Vec<Parameters>>, axes:Option<Vec<Axis>>,env_overrides:Option<Parameters>,
                uncertainty:Option<UncertaintyConfig>,
                physics_params:Option<serde_json::Map<String,serde_json::Value>>,
            ),
        },
        Command {
            name: "sim-job-status",
            tool: tool!("List active and recent simulations or inspect one job's workers, leaderboard, failures and replays.",false,true;job_id:Option<String>,),
        },
        Command {
            name: "sim-job-results",
            tool: tool!("Page completed trials from an existing simulation job without rebuilding. Get job_id from recent_activity or sim_job_status. Filter by verdict (failed, passed, ungraded), route, seed, or candidate. Returns run IDs, scores, issues, final poses, contacts and saved log paths. Pass job_id plus run_id to telemetry_window or events. Default 10, maximum 100.",false,true;
                job_id:String, verdict:Option<String>, route:Option<String>, seed:Option<u64>, candidate:Option<usize>, offset:Option<usize>, limit:Option<usize>,
            ),
        },
        Command {
            name: "sim-job-cancel",
            tool: tool!("Stop scheduling a simulation job and shut down its simulator workers.",false,false;job_id:String,),
        },
        Command {
            name: "sim-run",
            tool: tool!("Run a single headless 3D physics simulation. Modes include auton, driver, match, coding_skills and driver_skills. Use 63 seconds for timed skills.", false, false;
                directory: Option<String>,
                route: Option<String>,
                field: Option<String>,
                duration_s: Option<f64>,
                seed: Option<u64>,
                mode: Option<String>,
            ),
        },
        Command {
            name: "sim-batch",
            tool: tool!("Wait for a capped batch of headless simulations. Prefer sim_job_submit for multiple routes or asynchronous progress. Use mode coding_skills or driver_skills for 63 seconds. Each assigned run saves a replay. Pass uncertainty: {} for paired readiness tests with default ranges and ±12.7 mm, ±3 degrees of placement jitter.", false, false;
                directory: Option<String>,
                route: Option<String>,
                field: Option<String>,
                count: Option<usize>,
                duration_s: Option<f64>,
                uncertainty: Option<UncertaintyConfig>,
                jitter_mm: Option<f64>,
                workers: Option<usize>,
                heading_jitter_deg: Option<f64>,
                mode: Option<String>,
            ),
        },
    ];
}
