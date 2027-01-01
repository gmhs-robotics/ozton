use std::collections::{BTreeMap, VecDeque};

use ozton_simulator::{
    PhysicsWorld, RobotCadBundle,
    competition::RunMode,
    field::Alliance,
    launch::SimLaunchOverrides,
    protocol::ControllerInput,
    spec::{SimRobotSpec, StartPoseSpec},
};
use vex_sdk::{V5_TouchEvent, V5_TouchStatus, V5MotorEncoderUnits};

use super::{
    SimWorld, clock, input::load_controller_script, ipc::IpcClient, launch::settings, stats,
};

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

fn resolve_auto_start(game: ozton_simulator::games::ProjectGame) -> Option<(f64, RunMode)> {
    let mode = RunMode::resolve(game, |key| settings().get(key).map(str::to_owned))
        .expect("invalid OZTON_SIM_TIMING JSON");
    match mode {
        RunMode::Disabled => None,
        RunMode::Match(_) => Some((0.0, mode)),
        RunMode::Driver | RunMode::Autonomous => Some((360.0, mode)),
    }
}

impl SimWorld {
    pub(super) fn new() -> Self {
        clock::init();
        clock::set_speed_mode(clock::configured_speed());

        let cwd = std::env::current_dir().unwrap_or_default();
        let bundle = RobotCadBundle::load_from_project(&cwd)
            .unwrap_or_else(|error| panic!("[ozton-sim] failed to load CAD robot spec: {error}"));
        let adi_expanders = bundle
            .hardware
            .wiring
            .iter()
            .flat_map(|wiring| wiring.expander_ports())
            .map(|port| (usize::from(port), Default::default()))
            .collect();
        let mut robot = bundle.compile_for_project(&cwd).unwrap_or_else(|error| {
            panic!("[ozton-sim] failed to compile CAD robot spec: {error}")
        });
        drop(bundle);

        let route = settings().get("OZTON_SIM_ROUTE").unwrap_or("blue_right");
        let placement = settings().get("OZTON_SIM_PLACEMENT");
        let (mut start_pose, pose_spec) = match placement {
            Some(name) => ((0., 0., 0.), robot.start_poses.get(name)),
            None => resolve_start_pose(&robot, route),
        };
        if let Some(custom_raw) = settings().get("OZTON_SIM_START_POSE")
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
        if let Some(jitter_raw) = settings().get("OZTON_SIM_POSE_JITTER") {
            let (dx, dy, dh) = parse_pose_jitter(jitter_raw);
            start_pose.0 += dx;
            start_pose.1 += dy;
            start_pose.2 += dh;
        }

        let game = ozton_simulator::games::ProjectGame::read(&cwd)
            .unwrap_or_else(|e| panic!("[ozton-sim] invalid project game: {e}"));
        let field_id = game
            .resolve(
                route,
                settings().get("OZTON_SIM_FIELD"),
                pose_spec.and_then(|p| p.field_id.as_deref()),
            )
            .unwrap_or_else(|e| panic!("[ozton-sim] invalid project game: {e}"))
            .id;

        let seed = settings()
            .get("OZTON_SIM_SEED")
            .and_then(|s| s.trim().parse::<u64>().ok())
            .unwrap_or(1);

        // A fallback pose may belong to a different route. Only an explicit
        // assignment requests a game piece, including during route discovery.
        let preload = robot
            .start_poses
            .get(placement.unwrap_or(route))
            .and_then(|p| p.preload.clone());
        // Build the same solver, contacts and mechanism state whether a value
        // came from the project, a batch override or a Hub session.
        if let Some(params_path) = settings().get("OZTON_SIM_PARAMS_FILE")
            && !params_path.trim().is_empty()
        {
            let params = std::fs::File::open(params_path.trim())
                .map_err(|e| e.to_string())
                .and_then(|file| {
                    serde_json::from_reader::<_, SimLaunchOverrides>(file)
                        .map_err(|e| e.to_string())
                })
                .unwrap_or_else(|e| {
                    settings()
                        .report_start_failure(&format!("Cannot read physics parameters: {e}"));
                    std::process::exit(1)
                });
            params.apply(&mut robot);
        }

        robot.physics.fidelity = settings()
            .fidelity(robot.physics.fidelity)
            .expect("invalid OZTON_SIM_FIDELITY JSON");
        let mut physics =
            PhysicsWorld::new_with_preload(robot, field_id, start_pose, seed, preload.as_ref())
                .unwrap_or_else(|e| {
                    let message = format!("Cannot start on {field_id}: {e}");
                    settings().report_start_failure(&message);
                    eprintln!("[ozton-sim] {message}");
                    std::process::exit(1)
                });

        let physics_workers = settings()
            .configure_physics(&mut physics)
            .unwrap_or_else(|error| {
                let message = format!("Cannot configure physics workers: {error}");
                settings().report_start_failure(&message);
                eprintln!("[ozton-sim] {message}");
                std::process::exit(1)
            });

        if !physics.robot.physics.fidelity.battery_simulation {
            physics.recharge_battery();
        }
        if !physics.robot.physics.fidelity.thermal_simulation {
            physics.cool_motors();
        }

        if physics.field_spec.mode == ozton_simulator::field::MatchMode::HeadToHead {
            physics.alliance = match settings().get("OZTON_SIM_ALLIANCE") {
                Some("red") => Alliance::Red,
                Some("blue") => Alliance::Blue,
                _ if route.to_ascii_lowercase().contains("red") => Alliance::Red,
                _ => physics.alliance,
            };
        }

        let waiting_for_route = settings().get("OZTON_SIM_WAIT_FOR_ROUTE") == Some("1");
        let auto_start = if waiting_for_route {
            None
        } else {
            resolve_auto_start(game)
        };
        let controller_script = settings()
            .get("OZTON_SIM_CONTROLLER_SCRIPT")
            .filter(|s| !s.trim().is_empty())
            .map(|p| load_controller_script(std::path::Path::new(p.trim())))
            .unwrap_or_default();

        let max_duration = settings().get("OZTON_SIM_DURATION_S").map(|s| {
            s.parse::<f64>()
                .ok()
                .and_then(|seconds| std::time::Duration::try_from_secs_f64(seconds).ok())
                .expect("invalid OZTON_SIM_DURATION_S")
        });
        let verbose = settings().get("OZTON_SIM_VERBOSE").is_some();
        let mut ipc = IpcClient::connect();

        let behavior = super::behavior::Session::load(&cwd, route, seed);
        if settings()
            .get(ozton_simulator::behavior::Library::LAUNCH_SETTING)
            .is_some()
        {
            ipc.announce_behavior_draft();
        }
        // Record the configured start before the first firmware poll or physics
        // step. Scene setup and transmission are outside the simulated match.
        use ozton_simulator::competition::{AUTONOMOUS, DISABLED, Snapshot};
        let initial = match auto_start {
            Some((_, RunMode::Match(timing))) => timing.snapshot(0),
            Some((_, RunMode::Autonomous)) => Snapshot::from_flags(AUTONOMOUS | DISABLED),
            _ => Snapshot::from_flags(DISABLED),
        };
        physics.set_competition(initial);
        ipc.publish_scene(&physics, 0);
        let started_ns = clock::now_ns();
        Self {
            behavior,
            started_ns,
            next_step_ns: started_ns + super::STEP_NS,
            idle: false,
            physics,
            _physics_workers: physics_workers,
            start_pose,
            motor_units: [V5MotorEncoderUnits::kMotorEncoderCounts; 21],
            controllers: [ControllerInput::idle(0), ControllerInput::idle(1)],
            controller_lines: Default::default(),
            optical_cfg: BTreeMap::new(),
            gps_cfg: BTreeMap::new(),
            serial_ports: [false; 21],
            adi_expanders,
            pneumatic_pwm: 100,
            pneumatic_compressor: true,
            ipc,
            auto_start,
            max_duration,
            waiting_for_route,
            duration_start_ns: started_ns,
            verbose,
            competition_dirty: false,
            last_truth_ms: 0.0,
            last_score_ms: -250.0,
            stats_dirty: false,
            last_display_ms: -100.0,
            last_verbose_ms: -1000.0,
            profiler: stats::ResourceProfiler::new(stats::real_wall_ns()),
            touch_queue: VecDeque::new(),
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
