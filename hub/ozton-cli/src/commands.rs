//! Shared inventory for CLI help, diagnostics and MCP discovery.
pub(crate) struct Command {
    pub usage: &'static str,
    pub tool: Option<Tool>,
}
pub(crate) struct Tool {
    pub description: &'static str,
    pub args: &'static [(&'static str, &'static str)],
    pub session: bool,
    pub read_only: bool,
}
impl Command {
    pub fn name(&self) -> &'static str {
        self.usage
            .split_once(' ')
            .map_or(self.usage, |(name, _)| name)
    }
}
pub(crate) fn tools() -> impl Iterator<Item = (String, &'static Tool)> {
    COMMANDS
        .iter()
        .filter_map(|command| Some((command.name().replace('-', "_"), command.tool.as_ref()?)))
}
pub(crate) const COMMANDS: &[Command] = &[
    Command {
        usage: "capabilities",
        tool: None,
    },
    Command {
        usage: "workspace-state",
        tool: Some(Tool {
            description: "Inspect the currently running Ozton Hub instance: open project, active recording or live USB capture, session index, and playback cursor.",
            args: &[],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "diagnostics-path",
        tool: Some(Tool {
            description: "Locate the shared Ozton diagnostics directory and this MCP process's journal.",
            args: &[],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "compact INPUT OUTPUT",
        tool: None,
    },
    Command {
        usage: "unpack INPUT OUTPUT",
        tool: None,
    },
    Command {
        usage: "inspect LOG",
        tool: Some(Tool {
            description: "Inspect a recorded run (defaults to the log open in Ozton Hub) for recording integrity, competition modes, route outcomes, faults, registration, profiling and metrics.",
            args: &[("log", "optional_string")],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "compare LOG LOG ...",
        tool: None,
    },
    Command {
        usage: crate::pose_comparison::USAGE,
        tool: Some(Tool {
            description: crate::pose_comparison::DESCRIPTION,
            args: &[
            ("left_log", "string"),
            ("left_session", "integer"),
            ("left_source", "string"),
            ("right_log", "string"),
            ("right_session", "integer"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
            ("left_origin_s", "optional_number"),
            ("right_origin_s", "optional_number"),
            ("left_second_s", "optional_number"),
            ("right_second_s", "optional_number"),
        ],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: crate::pose_comparison::FUSION_USAGE,
        tool: Some(Tool {
            description: crate::pose_comparison::FUSION_DESCRIPTION,
            args: &[
            ("left_log", "string"),
            ("left_session", "integer"),
            ("left_source", "string"),
            ("right_log", "string"),
            ("right_session", "integer"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
            ("options", "object"),
            ("left_origin_s", "optional_number"),
            ("right_origin_s", "optional_number"),
            ("left_second_s", "optional_number"),
            ("right_second_s", "optional_number"),
            ("out_log", "optional_string"),
        ],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "channels LOG SESSION",
        tool: Some(Tool {
            description: "Discover telemetry channels with observed rates, largest gaps and missing camera pose sequences (defaults to the open Hub log/session).",
            args: &[("log", "optional_string"), ("session", "optional_integer")],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "events LOG SESSION [OFFSET LIMIT]",
        tool: Some(Tool {
            description: "Page chronological recorded events with source line numbers (defaults to the open Hub log/session).",
            args: &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("offset", "integer"),
            ("limit", "integer"),
        ],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "query LOG SESSION KIND START_S END_S OFFSET LIMIT",
        tool: Some(Tool {
            description: "Page decoded records matching a kind or stream and time interval (defaults to the open Hub log/session).",
            args: &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("kind", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("offset", "integer"),
            ("limit", "integer"),
        ],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "series LOG SESSION CHANNEL START_S END_S OFFSET LIMIT",
        tool: Some(Tool {
            description: "Read an exact numeric telemetry series within an interval (defaults to the open Hub log/session).",
            args: &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("channel", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("offset", "integer"),
            ("limit", "integer"),
        ],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "session MANIFEST START_US END_US",
        tool: Some(Tool {
            description: "Query telemetry and provenance on the shared timeline of an OZLOG session manifest.",
            args: &[
            ("manifest", "string"),
            ("start_us", "signed_integer"),
            ("end_us", "signed_integer"),
        ],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "session-compare MANIFEST INPUT SOURCE INPUT SOURCE GAP_S",
        tool: Some(Tool {
            description: "Compare two pose streams using the clock mappings in a session manifest.",
            args: &[
            ("manifest", "string"),
            ("left_input", "string"),
            ("left_source", "string"),
            ("right_input", "string"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
        ],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "session-fuse MANIFEST INPUT SOURCE INPUT SOURCE GAP_S OPTIONS_JSON NEW_LOG",
        tool: Some(Tool {
            description: "Fuse two aligned pose streams into a new derived OZLOG recording.",
            args: &[
            ("manifest", "string"),
            ("left_input", "string"),
            ("left_source", "string"),
            ("right_input", "string"),
            ("right_source", "string"),
            ("max_gap_s", "number"),
            ("options", "object"),
            ("output_log", "string"),
        ],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "decode LOG SESSION OFFSET LIMIT",
        tool: None,
    },
    Command {
        usage: "export LOG jsonl|text (CLI only; streaming output)",
        tool: None,
    },
    Command {
        usage: "tracking-error LOG SESSION TARGET MEASURED START_S END_S MAX_AGE_S",
        tool: Some(Tool {
            description: "Compare same-unit target and measured channels; previous-sample alignment (defaults to the open Hub log/session).",
            args: &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("target", "string"),
            ("measured", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("max_age_s", "number"),
        ],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "step LOG SESSION OUTPUT START_S END_S INITIAL TARGET BAND_FRACTION",
        tool: Some(Tool {
            description: "Compute observed rise time, overshoot and settling over a declared step.",
            args: &[
            ("log", "optional_string"),
            ("session", "optional_integer"),
            ("output", "string"),
            ("start_s", "number"),
            ("end_s", "number"),
            ("initial", "number"),
            ("target", "number"),
            ("band_fraction", "number"),
        ],
            session: true,
            read_only: true,
        }),
    },
    Command {
        usage: "description-read DIRECTORY",
        tool: Some(Tool {
            description: "Read validated YAML robot description, dimensions, devices, and sensor mounts.",
            args: &[("directory", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "project-info DIRECTORY",
        tool: Some(Tool {
            description: "Inspect a Rust application and optional Ozton project metadata.",
            args: &[("directory", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "build DIRECTORY competition|logging",
        tool: None,
    },
    Command {
        usage: "builds DIRECTORY",
        tool: Some(Tool {
            description: "List locally staged immutable firmware builds.",
            args: &[("directory", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "verify-build DIRECTORY ID",
        tool: Some(Tool {
            description: "Verify the checksum of a staged firmware build.",
            args: &[("directory", "string"), ("id", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "upload DIRECTORY ID SLOT --confirm [cold] (CLI only)",
        tool: None,
    },
    Command {
        usage: "behaviors-read DIRECTORY",
        tool: Some(Tool {
            description: "Read the versioned simulation graph library and route assignments.",
            args: &[("directory", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "behaviors-save DIRECTORY DOCUMENT_JSON",
        tool: Some(Tool {
            description: "Validate and save the complete behaviors.json document including route assignments. Read before editing.",
            args: &[("directory", "string"), ("document_json", "string")],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "behaviors-assign DIRECTORY ROUTE NAMES_JSON",
        tool: Some(Tool {
            description: "Assign an ordered JSON array of profile names to a simulation route. [] clears the assignment.",
            args: &[
                ("directory", "string"),
                ("route", "string"),
                ("names_json", "string"),
            ],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "sim-run DIRECTORY [ROUTE] [FIELD] [DURATION_S] [SEED] [MODE] [regulation|stress]",
        tool: Some(Tool {
            description: "Run a single headless 3D physics simulation. Modes include auton, driver, match, coding_skills and driver_skills. Use 63 seconds for timed skills. Inventory defaults to regulation. Stress inventory is for characterization only.",
            args: &[
                ("directory", "string"),
                ("route", "optional_string"),
                ("field", "optional_string"),
                ("duration_s", "optional_number"),
                ("seed", "optional_integer"),
                ("mode", "optional_string"),
                ("inventory", "optional_string"),
            ],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "sim-batch DIRECTORY [ROUTE] [FIELD] [COUNT] [DURATION_S] [JITTER_MM] [WORKERS] [HEADING_JITTER_DEG] [MODE] [regulation|stress]",
        tool: Some(Tool {
            description: "Run a parallel Rayon batch of headless 3D simulations across seeds with optional pose jitter. Use mode coding_skills or driver_skills for 63 seconds. Each assigned run saves a replay. Stress inventory is for characterization only.",
            args: &[
                ("directory", "string"),
                ("route", "optional_string"),
                ("field", "optional_string"),
                ("count", "optional_integer"),
                ("duration_s", "optional_number"),
                ("jitter_mm", "optional_number"),
                ("heading_jitter_deg", "optional_number"),
                ("workers", "optional_integer"),
                ("mode", "optional_string"),
                ("inventory", "optional_string"),
            ],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "sim-import-onshape ONSHAPE_URL PROJECT_DIR",
        tool: Some(Tool {
            description: "Import an Onshape assembly URL into a project's canonical cad/robot.ozcad/ bundle (meshes + explicit mates & gear relations).",
            args: &[("url", "string"), ("directory", "string")],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "sim-fields",
        tool: Some(Tool {
            description: "List supported project game layouts with dimensions, goals, toggles, and pieces.",
            args: &[],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "init DIRECTORY NAME [drivetrain]",
        tool: Some(Tool {
            description: "Scaffold a robot project in an empty folder or add metadata to an existing Cargo package.",
            args: &[("directory", "string"), ("name", "string")],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "validate DIRECTORY",
        tool: Some(Tool {
            description: "Validate a robot project manifest.",
            args: &[("robot_json", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "import DIRECTORY LOG",
        tool: Some(Tool {
            description: "Import a log into a robot project; never overwrite a log.",
            args: &[("directory", "string"), ("log", "string")],
            session: false,
            read_only: false,
        }),
    },
    Command {
        usage: "runs DIRECTORY",
        tool: Some(Tool {
            description: "List imported robot run logs.",
            args: &[("directory", "string")],
            session: false,
            read_only: true,
        }),
    },
    Command {
        usage: "serve",
        tool: None,
    },
    Command {
        usage: "mcp",
        tool: None,
    },
];

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::*;

    #[test]
    fn discovery_has_unique_names_and_keeps_privileged_operations_local() {
        let names: HashSet<_> = COMMANDS.iter().map(Command::name).collect();
        assert_eq!(names.len(), COMMANDS.len());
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
