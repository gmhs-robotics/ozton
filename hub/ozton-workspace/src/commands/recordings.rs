use super::{Command, Tool};

pub(super) const COMMANDS: &[Command] = &[
    Command {
        name: "recent-activity",
        tool: tool!("Start here to diagnose an existing Hub problem without starting a build or simulation. Shows current project and recording, recent session events, jobs with failures and redacted Hub and MCP Output including warnings and errors. lookback_s defaults to 300 (1..86400) for Output, limit to 10 per section (1..30). Use output_history for more.",false,true;
            lookback_s:Option<u64>, limit:Option<usize>,
        ),
    },
    Command {
        name: "telemetry-window",
        tool: tool!("Inspect multiple numeric channels in one decoded session. Omit log for the open recording or use job_id and run_id. Choose up to 16 exact channels or filter names by contains. Returns min/max with times, mean, p95, first/last, largest gap and up to 32 evenly spaced original [seconds,value] samples per channel. Defaults to last 5 seconds, 8 samples. Set start_s to 0 for the whole session. Page channel matches with offset.", true, true;
            log: Option<String>, job_id:Option<String>, run_id:Option<usize>, session:Option<usize>,
            channels:Option<Vec<String>>, contains:Option<String>, start_s:Option<f64>, end_s:Option<f64>,
            samples:Option<usize>, offset:Option<usize>,
        ),
    },
    Command {
        name: "workspace-state",
        tool: tool!("Inspect the currently running Ozton Hub instance: open project, Field sessions, source capabilities, recording, operator layout, physics estimates, devices, calibration and playback cursor.", false, true;),
    },
    Command {
        name: "inspect",
        tool: tool!("Inspect a recorded run (defaults to the log open in Ozton Hub) for recording integrity, robot modes, route outcomes, faults, registration, profiling and metrics.", true, true;
            log: Option<String>, job_id:Option<String>, run_id:Option<usize>,
        ),
    },
    Command {
        name: "compare-poses",
        tool: tool!(crate::pose_comparison::DESCRIPTION, false, true;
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
        ),
    },
    Command {
        name: "fuse-poses",
        tool: tool!(crate::pose_comparison::FUSION_DESCRIPTION, false, false;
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
    },
    Command {
        name: "channels",
        tool: tool!("Discover telemetry channels with observed rates, largest gaps and missing camera pose sequences (defaults to the open Hub log/session).", true, true;
            log: Option<String>, job_id:Option<String>, run_id:Option<usize>,
            session: Option<usize>,
        ),
    },
    Command {
        name: "events",
        tool: tool!("Filter recorded events by title or kind substring, severity and time. Set newest_first for recent failures in the active recording, log or job_id plus run_id. Default page size 50.", true, true;
            log: Option<String>, job_id:Option<String>, run_id:Option<usize>,
            session: Option<usize>,
            start_s:Option<f64>,end_s:Option<f64>,contains:Option<String>,level:Option<String>,newest_first:Option<bool>,
            offset: Option<usize>,
            limit: Option<usize>,
        ),
    },
    Command {
        name: "query",
        tool: tool!("Page decoded records matching a kind or stream and time interval in the active recording, log or job_id plus run_id. Default page size 50.", true, true;
            log: Option<String>, job_id:Option<String>, run_id:Option<usize>,
            session: Option<usize>,
            kind: String,
            start_s: Option<f64>,
            end_s: Option<f64>,
            offset: Option<usize>,
            limit: Option<usize>,
        ),
    },
    Command {
        name: "series",
        tool: tool!("Read an exact numeric telemetry series within an interval in the active recording, log or job_id plus run_id. Default page size 50.", true, true;
            log: Option<String>, job_id:Option<String>, run_id:Option<usize>,
            session: Option<usize>,
            channel: String,
            start_s: Option<f64>,
            end_s: Option<f64>,
            offset: Option<usize>,
            limit: Option<usize>,
        ),
    },
    Command {
        name: "session",
        tool: tool!("Query telemetry and provenance on a shared timeline. Pass the session OZLOG file as log.", false, true;
            log: String,
            start_us: i64,
            end_us: i64,
        ),
    },
    Command {
        name: "session-compare",
        tool: tool!("Compare two pose streams using clocks from one OZLOG file.", false, true;
            log: String,
            left_input: String,
            left_epoch:Option<u64>,
            left_source: String,
            right_input: String,
            right_epoch:Option<u64>,
            right_source: String,
            max_gap_s: f64,
        ),
    },
    Command {
        name: "session-fuse",
        tool: tool!("Fuse two aligned pose streams from one OZLOG file into a new OZLOG recording.", false, false;
            log: String,
            left_input: String,
            left_epoch:Option<u64>,
            left_source: String,
            right_input: String,
            right_epoch:Option<u64>,
            right_source: String,
            max_gap_s: f64,
            options: serde_json::Map<String, serde_json::Value>,
            output_log: String,
        ),
    },
    Command {
        name: "tracking-error",
        tool: tool!("Compare same-unit target and measured channels; previous-sample alignment (defaults to the open Hub log/session).", true, true;
            log: Option<String>,
            session: Option<usize>,
            target: String,
            measured: String,
            start_s: f64,
            end_s: f64,
            max_age_s: f64,
        ),
    },
    Command {
        name: "step",
        tool: tool!("Compute observed rise time, overshoot and settling over a declared step.", true, true;
            log: Option<String>,
            session: Option<usize>,
            output: String,
            start_s: f64,
            end_s: f64,
            initial: f64,
            target: f64,
            band_fraction: f64,
        ),
    },
];
