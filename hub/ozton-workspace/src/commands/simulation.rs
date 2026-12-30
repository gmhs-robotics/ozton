use super::{Command, Tool};
use crate::sim::{
    jobs::Selection,
    sweep::{Axis, Parameters},
};

pub(super) const COMMANDS: &[Command] = &[
    Command {
        name: "sim-routes",
        tool: tool!("Build the trusted project for simulation and list registered route labels with supported setup, alliance and side.",false,false;
            directory:Option<String>,
        ),
    },
    Command {
        name: "sim-job-submit",
        tool: tool!("Queue single, batch or optimize_auton. Use sim_routes then pass routes as labels or bindings with optional placement and start_pose [x_m,y_m,heading_rad]. Each route and candidate shares the seeds and one host build. Parameter names must start with OZTON_PARAM_. Save logs with none, failures or all. At most 512 runs.",false,false;
            directory:Option<String>, label:Option<String>, kind:Option<String>, route:Option<String>, routes:Option<Vec<Selection>>,
            placement:Option<String>,start_pose:Option<[f64;3]>,field:Option<String>, mode:Option<String>, duration_s:Option<f64>,
            count:Option<usize>, seed:Option<u64>, seeds:Option<Vec<u64>>, workers:Option<usize>,
            jitter_mm:Option<f64>, heading_jitter_deg:Option<f64>, save_logs:Option<String>,
            candidates:Option<Vec<Parameters>>, axes:Option<Vec<Axis>>,env_overrides:Option<Parameters>,
            physics_params:Option<serde_json::Map<String,serde_json::Value>>,
        ),
    },
    Command {
        name: "sim-job-status",
        tool: tool!("List active and recent simulations or inspect one job's workers, leaderboard, failures and replays.",false,true;job_id:Option<String>,),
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
        tool: tool!("Wait for a capped batch of headless simulations. Prefer sim_job_submit for multiple routes or asynchronous progress. Use mode coding_skills or driver_skills for 63 seconds. Each assigned run saves a replay.", false, false;
            directory: Option<String>,
            route: Option<String>,
            field: Option<String>,
            count: Option<usize>,
            duration_s: Option<f64>,
            jitter_mm: Option<f64>,
            workers: Option<usize>,
            heading_jitter_deg: Option<f64>,
            mode: Option<String>,
        ),
    },
];
