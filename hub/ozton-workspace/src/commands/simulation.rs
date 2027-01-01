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
