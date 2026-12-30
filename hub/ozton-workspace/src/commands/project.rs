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
        tool: tool!("Inspect a CAD project, its firmware package, and optional Ozton metadata.", false, true;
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
        tool: tool!("Validate and save the complete behaviors.json document including route assignments. Read before editing.", false, false;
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
        tool: tool!("Import an Onshape assembly URL into a project's canonical cad/robot.ozcad/ bundle (meshes + explicit mates & gear relations).", false, false;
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
        tool: tool!("Scaffold a CAD project in an empty folder or add metadata to an existing CAD project. Set template to drivetrain for a working sample robot, or omit to start with an empty CAD scene.", false, false;
            directory: String,
            name: String,
            template: Option<String>,
        ),
    },
    Command {
        name: "validate",
        tool: tool!("Validate a robot project manifest.", false, true;
            robot_json: Option<String>,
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
        tool: tool!("Read saved Ozton Output diagnostics, newest journal first, including failed uploads and USB retries. Process defaults to hub, or request mcp. Exact source (e.g. build+upload or usb) and level, message substring, Unix ms lower bound. Follow next_cursor even on empty pages. Limit 1..200.", false, true;
            process: Option<String>, source: Option<String>, level: Option<String>, contains: Option<String>, since_ms: Option<u64>, cursor: Option<String>, limit: Option<usize>,
        ),
    },
    Command {
        name: "runs",
        tool: tool!("List saved recordings newest first with filename hints. Set include_batches for simulation jobs. Follow next_offset and use inspect for recorded sources. Limit 1..1000.", false, true;
            directory: Option<String>, include_batches: Option<bool>, offset: Option<usize>, limit: Option<usize>,
        ),
    },
];
