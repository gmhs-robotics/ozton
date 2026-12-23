use std::collections::{BTreeMap, VecDeque};

use ozton_sim_core::{
    PhysicsWorld,
    competition::RunMode,
    field::Alliance,
    protocol::{COMP_CONNECTED, COMP_DISABLED, COMP_SYSTEM_FIELD, ControllerInput},
    spec::{PhysicsParams, SimRobotSpec, StartPoseSpec},
};
use vex_sdk::{V5_TouchEvent, V5_TouchStatus, V5MotorEncoderUnits};

use super::{PendingTouch, SimWorld, clock, input::load_controller_script, ipc::IpcClient, stats};

fn resolve_start_pose<'a>(
    robot: &'a SimRobotSpec,
    route: &str,
) -> ((f64, f64, f64), Option<&'a StartPoseSpec>) {
    let spec = robot
        .start_poses
        .get(route)
        .or_else(|| robot.start_poses.get("blue_right"))
        .or_else(|| robot.start_poses.get("default"))
        .or_else(|| robot.start_poses.values().next());
    let base = spec
        .map(|s| (s.x_m, s.y_m, s.heading_rad))
        .unwrap_or((0.0, 0.0, 0.0));
    (base, spec)
}

pub(super) fn parse_pose_jitter(raw: &str) -> (f64, f64, f64) {
    let mut parts = raw.split(',').map(|s| s.trim().parse::<f64>().ok());
    let dx = parts
        .next()
        .flatten()
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    let dy = parts
        .next()
        .flatten()
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    let dh = parts
        .next()
        .flatten()
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    (dx, dy, dh)
}

fn resolve_auto_start() -> Option<(f64, RunMode)> {
    let mode =
        RunMode::resolve(|key| std::env::var(key).ok()).expect("invalid OZTON_SIM_TIMING JSON");
    match mode {
        RunMode::Disabled => None,
        RunMode::Match(_) => Some((0.0, mode)),
        RunMode::Driver | RunMode::Autonomous => Some((360.0, mode)),
    }
}

impl SimWorld {
    pub(super) fn new() -> Self {
        clock::init();

        let cwd = std::env::current_dir().unwrap_or_default();
        let robot = SimRobotSpec::discover(&cwd).unwrap_or_else(|e| {
            panic!("[ozton-sim] failed to load CAD robot spec: {e}");
        });

        let route = std::env::var("OZTON_SIM_ROUTE").unwrap_or_else(|_| "blue_right".to_string());
        let (mut start_pose, pose_spec) = resolve_start_pose(&robot, &route);
        if let Ok(custom_raw) = std::env::var("OZTON_SIM_START_POSE")
            && !custom_raw.trim().is_empty()
        {
            let mut parts = custom_raw.split(',').map(|s| s.trim().parse::<f64>().ok());
            if let (Some(Some(x)), Some(Some(y)), Some(Some(h))) =
                (parts.next(), parts.next(), parts.next())
                && x.is_finite()
                && y.is_finite()
                && h.is_finite()
            {
                start_pose = (x, y, h);
            }
        }
        if let Ok(jitter_raw) = std::env::var("OZTON_SIM_POSE_JITTER") {
            let (dx, dy, dh) = parse_pose_jitter(&jitter_raw);
            start_pose.0 += dx;
            start_pose.1 += dy;
            start_pose.2 += dh;
        }

        let mut touch_queue = VecDeque::new();
        if let Some(sp) = pose_spec {
            for &(at_ms, x, y) in &sp.startup_touches {
                touch_queue.push_back(PendingTouch { at_ms, x, y });
            }
        }

        let field_id = std::env::var("OZTON_SIM_FIELD")
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty())
            .or_else(|| pose_spec.and_then(|sp| sp.field_id.clone()))
            .unwrap_or_else(|| {
                ozton_sim_core::games::default_layout(route == "skills")
                    .id
                    .to_owned()
            });

        let seed = std::env::var("OZTON_SIM_SEED")
            .ok()
            .and_then(|s| s.trim().parse::<u64>().ok())
            .unwrap_or(1);

        let physics = PhysicsWorld::new(robot.clone(), &field_id, start_pose, seed)
            .unwrap_or_else(|e| {
                eprintln!("[ozton-sim] warning: failed to resolve field '{field_id}' ({e}); falling back to empty field");
                PhysicsWorld::new(robot, "empty", start_pose, seed)
                    .expect("empty field always resolves")
            });

        let mut physics = ozton_sim_core::PhysicsBackend::from_env()
            .and_then(|backend| physics.with_backend(backend))
            .unwrap_or_else(|error| super::physics_failed(error));

        if physics.field_spec.mode == ozton_sim_core::field::MatchMode::HeadToHead {
            physics.alliance = match std::env::var("OZTON_SIM_ALLIANCE").as_deref() {
                Ok("red") => Alliance::Red,
                Ok("blue") => Alliance::Blue,
                _ if route.to_ascii_lowercase().contains("red") => Alliance::Red,
                _ => physics.alliance,
            };
        }

        if let Ok(params_path) = std::env::var("OZTON_SIM_PARAMS_FILE")
            && !params_path.trim().is_empty()
            && let Ok(text) = std::fs::read_to_string(params_path.trim())
            && let Ok(params) = serde_json::from_str::<PhysicsParams>(&text)
        {
            physics.set_physics_params(params);
        }

        // Apply individual physical-limitation overrides from env (e.g., fast headless auton runs).
        let env_flag = |key: &str| {
            std::env::var(key).is_ok_and(|v| v != "0" && !v.eq_ignore_ascii_case("false"))
        };
        let mut fidelity = physics.robot.physics.fidelity;
        if env_flag("OZTON_SIM_NO_THERMAL") {
            fidelity.thermal_simulation = false;
        }
        if env_flag("OZTON_SIM_NO_BATTERY_SAG") {
            fidelity.battery_simulation = false;
        }
        if env_flag("OZTON_SIM_NO_WHEEL_SLIP") {
            fidelity.wheel_slip = false;
        }
        if env_flag("OZTON_SIM_NO_SENSOR_NOISE") {
            fidelity.sensor_noise = false;
        }
        if env_flag("OZTON_SIM_NO_CURRENT_LIMIT") {
            fidelity.motor_current_limit = false;
        }
        if env_flag("OZTON_SIM_NO_DRAG") {
            fidelity.drag_and_stiction = false;
        }
        if let Ok(raw) = std::env::var("OZTON_SIM_FIDELITY") {
            fidelity = serde_json::from_str(&raw).expect("invalid OZTON_SIM_FIDELITY JSON");
        }
        if fidelity != physics.robot.physics.fidelity {
            physics.set_fidelity(fidelity);
        }

        let controller_script = std::env::var("OZTON_SIM_CONTROLLER_SCRIPT")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(|p| load_controller_script(std::path::Path::new(p.trim())))
            .unwrap_or_default();

        let max_duration_s = std::env::var("OZTON_SIM_DURATION_S")
            .ok()
            .and_then(|s| s.parse::<f64>().ok());
        let verbose = std::env::var("OZTON_SIM_VERBOSE").is_ok();
        let auto_start = resolve_auto_start();
        let ipc = IpcClient::connect_from_env();

        Self {
            behavior: super::behavior::Session::load(&cwd, &route, seed),
            started_ns: clock::now_ns(),
            physics,
            start_pose,
            motor_units: [V5MotorEncoderUnits::kMotorEncoderCounts; 21],
            controllers: [ControllerInput::idle(0), ControllerInput::idle(1)],
            controller_lines: Default::default(),
            optical_cfg: BTreeMap::new(),
            gps_cfg: BTreeMap::new(),
            pneumatic_pwm: 100,
            pneumatic_compressor: true,
            // Start in Disabled | Connected | FieldControl so IMU calibrates & menu selects route
            comp_status: COMP_DISABLED | COMP_CONNECTED | COMP_SYSTEM_FIELD,
            ipc,
            auto_start,
            max_duration_s,
            verbose,
            last_truth_ms: -100.0,
            last_score_ms: -250.0,
            last_stats_ms: -250.0,
            last_display_ms: -100.0,
            last_verbose_ms: -1000.0,
            profiler: stats::ResourceProfiler::new(stats::real_wall_ns()),
            touch_queue,
            controller_script,
            touch_status: V5_TouchStatus {
                lastEvent: V5_TouchEvent::kTouchEventRelease,
                lastXpos: 0,
                lastYpos: 0,
                pressCount: 0,
                releaseCount: 0,
            },
            touch_release_ms: None,
        }
    }
}
