use super::{Command, Tool};

pub(super) const COMMANDS: &[Command] = &[
    Command {
        name: "capabilities",
        tool: None,
    },
    Command {
        name: "workspace-state",
        tool: Some(
            tool!("Inspect the currently running Ozton Hub instance: open project, active recording or live USB capture, session index, and playback cursor.", false, true;),
        ),
    },
    Command {
        name: "diagnostics-path",
        tool: Some(
            tool!("Locate the shared Ozton diagnostics directory and this MCP process's journal.", false, true;),
        ),
    },
    Command {
        name: "compact",
        tool: None,
    },
    Command {
        name: "unpack",
        tool: None,
    },
    Command {
        name: "inspect",
        tool: Some(
            tool!("Inspect a recorded run (defaults to the log open in Ozton Hub) for recording integrity, robot modes, route outcomes, faults, registration, profiling and metrics.", true, true;
                log: Option<String>,
            ),
        ),
    },
    Command {
        name: "compare",
        tool: None,
    },
    Command {
        name: "compare-poses",
        tool: Some(tool!(crate::pose_comparison::DESCRIPTION, false, true;
            left_log: String,
            left_session: usize,
            left_source: String,
            right_log: String,
            right_session: usize,
            right_source: String,
            max_gap_s: f64,
            left_origin_s: Option<f64>,
            right_origin_s: Option<f64>,
            left_second_s: Option<f64>,
            right_second_s: Option<f64>,
        )),
    },
    Command {
        name: "fuse-poses",
        tool: Some(
            tool!(crate::pose_comparison::FUSION_DESCRIPTION, false, false;
                left_log: String,
                left_session: usize,
                left_source: String,
                right_log: String,
                right_session: usize,
                right_source: String,
                max_gap_s: f64,
                options: serde_json::Map<String, serde_json::Value>,
                left_origin_s: Option<f64>,
                right_origin_s: Option<f64>,
                left_second_s: Option<f64>,
                right_second_s: Option<f64>,
                out_log: Option<String>,
            ),
        ),
    },
    Command {
        name: "channels",
        tool: Some(
            tool!("Discover telemetry channels with observed rates, largest gaps and missing camera pose sequences (defaults to the open Hub log/session).", true, true;
                log: Option<String>,
                session: Option<usize>,
            ),
        ),
    },
    Command {
        name: "events",
        tool: Some(
            tool!("Page chronological recorded events with source line numbers (defaults to the open Hub log/session).", true, true;
                log: Option<String>,
                session: Option<usize>,
                offset: usize,
                limit: usize,
            ),
        ),
    },
    Command {
        name: "query",
        tool: Some(
            tool!("Page decoded records matching a kind or stream and time interval (defaults to the open Hub log/session).", true, true;
                log: Option<String>,
                session: Option<usize>,
                kind: String,
                start_s: f64,
                end_s: f64,
                offset: usize,
                limit: usize,
            ),
        ),
    },
    Command {
        name: "series",
        tool: Some(
            tool!("Read an exact numeric telemetry series within an interval (defaults to the open Hub log/session).", true, true;
                log: Option<String>,
                session: Option<usize>,
                channel: String,
                start_s: f64,
                end_s: f64,
                offset: usize,
                limit: usize,
            ),
        ),
    },
    Command {
        name: "session",
        tool: Some(
            tool!("Query telemetry and provenance on the shared timeline of an OZLOG session manifest.", false, true;
                manifest: String,
                start_us: i64,
                end_us: i64,
            ),
        ),
    },
    Command {
        name: "session-compare",
        tool: Some(
            tool!("Compare two pose streams using the clock mappings in a session manifest.", false, true;
                manifest: String,
                left_input: String,
                left_source: String,
                right_input: String,
                right_source: String,
                max_gap_s: f64,
            ),
        ),
    },
    Command {
        name: "session-fuse",
        tool: Some(
            tool!("Fuse two aligned pose streams into a new derived OZLOG recording.", false, false;
                manifest: String,
                left_input: String,
                left_source: String,
                right_input: String,
                right_source: String,
                max_gap_s: f64,
                options: serde_json::Map<String, serde_json::Value>,
                output_log: String,
            ),
        ),
    },
    Command {
        name: "decode",
        tool: None,
    },
    Command {
        name: "export",
        tool: None,
    },
    Command {
        name: "tracking-error",
        tool: Some(
            tool!("Compare same-unit target and measured channels; previous-sample alignment (defaults to the open Hub log/session).", true, true;
                log: Option<String>,
                session: Option<usize>,
                target: String,
                measured: String,
                start_s: f64,
                end_s: f64,
                max_age_s: f64,
            ),
        ),
    },
    Command {
        name: "step",
        tool: Some(
            tool!("Compute observed rise time, overshoot and settling over a declared step.", true, true;
                log: Option<String>,
                session: Option<usize>,
                output: String,
                start_s: f64,
                end_s: f64,
                initial: f64,
                target: f64,
                band_fraction: f64,
            ),
        ),
    },
];
