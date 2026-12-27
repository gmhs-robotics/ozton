use super::{Command, Tool};

pub(super) const COMMANDS: &[Command] = &[
    Command {
        name: "description-read",
        tool: Some(
            tool!("Read validated YAML robot description, dimensions, devices, and sensor mounts.", false, true;
                directory: String,
            ),
        ),
    },
    Command {
        name: "project-info",
        tool: Some(
            tool!("Inspect a Rust application and optional Ozton project metadata.", false, true;
                directory: String,
            ),
        ),
    },
    Command {
        name: "build",
        tool: None,
    },
    Command {
        name: "builds",
        tool: Some(
            tool!("List locally staged immutable firmware builds.", false, true;
                directory: String,
            ),
        ),
    },
    Command {
        name: "verify-build",
        tool: Some(
            tool!("Verify the checksum of a staged firmware build.", false, true;
                directory: String,
                id: String,
            ),
        ),
    },
    Command {
        name: "upload",
        tool: None,
    },
    Command {
        name: "behaviors-read",
        tool: Some(
            tool!("Read the versioned simulation graph library and route assignments.", false, true;
                directory: String,
            ),
        ),
    },
    Command {
        name: "behaviors-save",
        tool: Some(
            tool!("Validate and save the complete behaviors.json document including route assignments. Read before editing.", false, false;
                directory: String,
                document_json: String,
            ),
        ),
    },
    Command {
        name: "behaviors-assign",
        tool: Some(
            tool!("Assign an ordered JSON array of profile names to a simulation route. [] clears the assignment.", false, false;
                directory: String,
                route: String,
                names_json: String,
            ),
        ),
    },
    Command {
        name: "sim-run",
        tool: Some(
            tool!("Run a single headless 3D physics simulation. Modes include auton, driver, match, coding_skills and driver_skills. Use 63 seconds for timed skills. Inventory defaults to regulation. Stress inventory is for characterization only.", false, false;
                directory: String,
                route: Option<String>,
                field: Option<String>,
                duration_s: Option<f64>,
                seed: Option<u64>,
                mode: Option<String>,
                inventory: Option<String>,
            ),
        ),
    },
    Command {
        name: "sim-batch",
        tool: Some(
            tool!("Run a parallel Rayon batch of headless 3D simulations across seeds with optional pose jitter. Use mode coding_skills or driver_skills for 63 seconds. Each assigned run saves a replay. Stress inventory is for characterization only.", false, false;
                directory: String,
                route: Option<String>,
                field: Option<String>,
                count: Option<usize>,
                duration_s: Option<f64>,
                jitter_mm: Option<f64>,
                workers: Option<usize>,
                heading_jitter_deg: Option<f64>,
                mode: Option<String>,
                inventory: Option<String>,
            ),
        ),
    },
    Command {
        name: "sim-import-onshape",
        tool: Some(
            tool!("Import an Onshape assembly URL into a project's canonical cad/robot.ozcad/ bundle (meshes + explicit mates & gear relations).", false, false;
                url: String,
                directory: String,
            ),
        ),
    },
    Command {
        name: "sim-fields",
        tool: Some(
            tool!("List supported project game layouts with dimensions, goals, toggles, and pieces.", false, true;),
        ),
    },
    Command {
        name: "init",
        tool: Some(
            tool!("Scaffold a robot project in an empty folder or add metadata to an existing Cargo package.", false, false;
                directory: String,
                name: String,
            ),
        ),
    },
    Command {
        name: "validate",
        tool: Some(tool!("Validate a robot project manifest.", false, true;
            robot_json: String,
        )),
    },
    Command {
        name: "import",
        tool: Some(
            tool!("Import a log into a robot project; never overwrite a log.", false, false;
                directory: String,
                log: String,
            ),
        ),
    },
    Command {
        name: "runs",
        tool: Some(tool!("List imported robot run logs.", false, true;
            directory: String,
        )),
    },
    Command {
        name: "serve",
        tool: None,
    },
    Command {
        name: "mcp",
        tool: None,
    },
];
