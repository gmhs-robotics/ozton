use std::fs;

use ozton_simulator::{RobotCadBundle, components::chassis};

use super::*;

fn pin(root: &Path, path: PathBuf) -> Binary {
    fs::create_dir_all(root.join(".ozton/sim-target")).unwrap();
    binary::pin(
        root,
        path,
        crate::HostFeatures {
            project: vec![],
            ozton: None,
        },
        &CancellationToken::new(),
    )
    .unwrap()
}

#[test]
fn isolated_model_survives_a_save_and_detects_changed_dependencies() {
    let sample = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let project = snapshot::Snapshot::capture(&sample).unwrap();
    let root = project.root();
    let program = root.join("fixture");
    fs::write(&program, b"pinned").unwrap();
    let binary = pin(root, program.clone());
    let frozen = snapshot::Snapshot::capture(root).unwrap();
    fs::write(program, b"rebuilt").unwrap();
    fs::write(root.join("ozton.json"), b"invalid").unwrap();
    let bundle = RobotCadBundle::bundle_dir_for_project(root);
    fs::write(bundle.join("bundle.json"), b"changed").unwrap();
    assert!(binary.verify_project(root).is_err());
    frozen.verify(&binary).unwrap();
    let loaded = SimRobotSpec::discover(frozen.root()).unwrap();
    assert_eq!(loaded.physics, frozen.spec.physics);
    assert_eq!(loaded.start_poses, frozen.spec.start_poses);
    fs::write(frozen.root().join("ozton.json"), b"invalid").unwrap();
    assert!(frozen.verify(&binary).is_err());
    fs::remove_file(&binary.path).unwrap();
    assert!(binary.catalog(root, &CancellationToken::new()).is_err());
    let dir = frozen.root().to_owned();
    drop(frozen);
    assert!(!dir.exists());
}

#[test]
fn chassis_constraints_are_checked_against_rapier_properties() {
    let mut spec:SimRobotSpec=serde_json::from_value(json!({"name":"fixture","bodies":[
        {"id":"base","name":"base","is_chassis":true,"mass_kg":1.,"inertia_diag_kg_m2":[0.01,0.02,0.02],"colliders":[]},
        {"id":"link","name":"link","mass_kg":0.5,"colliders":[]}
    ]})).unwrap();
    let mut plan = plan(Path::new("."));
    for overrides in [
        json!({"mass_kg":0.5}),
        json!({"inertia_diag_kg_m2":[1,1,1]}),
        json!({"unknown":1}),
    ] {
        plan.physics_overrides = overrides.as_object().cloned();
        assert!(physics::resolve(&plan, &spec, &Default::default()).is_err());
    }
    plan.physics_overrides = json!({"mass_kg":2.5,"motor_speed_scale":0.8})
        .as_object()
        .cloned();
    let (p, report) = physics::resolve(&plan, &spec, &Default::default()).unwrap();
    assert_eq!(p.motor_speed_scale, 0.8);
    assert_eq!(report["sources"]["mass_kg"], "job_override");
    assert_eq!(report["chassis"]["mass_kg"], 2.);
    assert_eq!(
        chassis::balance(&spec, p)
            .properties
            .principal_inertia()
            .to_array(),
        [0.02, 0.04, 0.04]
    );
    spec.bodies[0].mass_kg = 0.025;
    spec.bodies[1].mass_kg = 0.003;
    plan.physics_overrides = json!({"mass_kg":0.028}).as_object().cloned();
    let (params, _) = physics::resolve(&plan, &spec, &Default::default()).unwrap();
    let properties = chassis::balance(&spec, params).properties;
    assert!((properties.mass() - 0.025).abs() < 1e-12);
    assert!((properties.principal_inertia().x - 0.01).abs() < 1e-12);
    spec.bodies.pop();
    plan.physics_overrides = json!({"inertia_diag_kg_m2":[1,1,3]}).as_object().cloned();
    assert!(physics::resolve(&plan, &spec, &Default::default()).is_err());
    plan.physics_overrides = json!({"inertia_diag_kg_m2":[1,1,1]}).as_object().cloned();
    let (p, _) = physics::resolve(&plan, &spec, &Default::default()).unwrap();
    assert_eq!(
        chassis::balance(&spec, p)
            .properties
            .principal_inertia()
            .to_array(),
        [1.; 3]
    );
}

/// Uses a trusted prebuilt simulation program. Only the temporary fixture is modified.
#[test]
#[ignore = "requires OZTON_TEST_OVERRIDE and OZTON_TEST_HOST_BINARY"]
fn override_single_worker_save_between_seeds() {
    let original = PathBuf::from(std::env::var_os("OZTON_TEST_OVERRIDE").unwrap());
    let project = snapshot::Snapshot::capture(&original).unwrap();
    let root = project.root();
    let binary = pin(
        root,
        std::env::var_os("OZTON_TEST_HOST_BINARY").unwrap().into(),
    );
    let catalog = binary.catalog(root, &CancellationToken::new()).unwrap();
    assert_eq!(project.spec.start_poses.len(), 6);
    assert!(!catalog.is_empty() && catalog.iter().all(|e| e.label == "Blue Tower"));
    let mut plan = plan(root);
    plan.cfg.seeds = vec![17, 18];
    plan.cfg.duration_s = 30.;
    plan.routes[0] = Route {
        label: "Blue Tower".into(),
        field: "override_match".into(),
        placement: Some("Blue Tower".into()),
        pose: None,
        binding: Some(Choice {
            setup: "match".into(),
            alliance: "blue".into(),
            side: "right".into(),
        }),
    };
    let job = Job::register(&plan).unwrap();
    let prepared = plan.prepare(&job, None, &binary).unwrap();
    let worker = worker::Context {
        job: &job,
        prepared: &prepared,
        binary: &binary,
        plan: &plan,
        progress: None,
    };
    for i in 0..2 {
        let run = worker.run(i).unwrap();
        eprintln!(
            "seed {} duration {} event {:?} stop {:?}",
            run.seed, run.duration_s, run.completed_event, run.stop_reason
        );
        assert_eq!(run.seed, 17 + i as u64);
        assert!(run.completed);
        assert!(run.success.is_none());
        if i == 0 {
            for path in [
                "sim-goals.json",
                "behaviors.json",
                "ozton.json",
                "cad/robot.ozcad/bundle.json",
            ] {
                fs::write(root.join(path), b"changed").unwrap();
            }
        }
    }
    job.finish(None);
}
