use std::time::Duration;

use glam::{Mat4, Quat, Vec3};
use gltf::animation::util::ReadOutputs;
use ozton_log::{self as wire, PoseMethod, Value};
use ozton_sim_core::RobotCadBundle;

use super::*;
use crate::{log, models};

fn recording(method: PoseMethod, reset: bool) -> Arc<Session> {
    let mut bytes = wire::FILE_HEADER.to_vec();
    let mut packet = Vec::new();
    wire::encode(
        &mut packet,
        "LOCALIZATION_REGISTER",
        Some(Duration::from_secs(1)),
        [("start_x_m", Value::measurement(0.))],
    )
    .unwrap();
    bytes.extend_from_slice(&packet);
    for (ms, x, heading) in [
        (1100, 0., 3.1),
        (1200, 0.1, 3.12),
        (1200, 0.2, -3.1),
        (1500, 0.5, -2.9),
    ] {
        if reset && ms == 1500 {
            wire::encode(
                &mut packet,
                "LOCALIZATION_REGISTER",
                Some(Duration::from_millis(1400)),
                [("start_x_m", Value::measurement(0.5))],
            )
            .unwrap();
            bytes.extend_from_slice(&packet);
        }
        wire::RobotPose::new(method, [x, 0.75, heading])
            .encode(
                &mut packet,
                Duration::from_millis(ms),
                [("z_m", Value::measurement(0.125))],
            )
            .unwrap();
        bytes.extend_from_slice(&packet);
    }
    Arc::new(log::parse(bytes.as_slice()).unwrap().remove(0))
}

fn footprint(session: Arc<Session>) -> Export {
    Export {
        session,
        clockwise: true,
        field: vec![],
        cad: false,
        robot: capture_geometry(|| {
            scene::draw_live_robot([0.; 3], &scene::Config::default(), None)
        }),
    }
}

#[test]
fn registered_route_preserves_timing_heading_and_existing_files() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("route.glb");
    let session = recording(PoseMethod::Estimated, false);
    footprint(session.clone()).save(&path).unwrap();
    let bytes = std::fs::read(&path).unwrap();
    assert!(footprint(session).save(&path).is_err());
    assert_eq!(std::fs::read(&path).unwrap(), bytes);
    let glb = gltf::Gltf::from_slice(&bytes).unwrap();
    let animation = glb.animations().next().unwrap();
    assert_eq!(animation.name(), Some("robot estimate"));
    for channel in animation.channels() {
        let reader = channel.reader(|_| glb.blob.as_deref());
        assert_eq!(
            reader.read_inputs().unwrap().collect::<Vec<_>>(),
            [0., 0.1, 0.4]
        );
        match reader.read_outputs().unwrap() {
            ReadOutputs::Translations(values) => assert_eq!(
                values.collect::<Vec<_>>(),
                [[0., 0., -0.75], [0.2, 0., -0.75], [0.5, 0., -0.75]]
            ),
            ReadOutputs::Rotations(values) => {
                let q: Vec<_> = values.into_f32().map(Quat::from_array).collect();
                assert!(q[0].dot(q[1]) > 0.99);
                assert!(q[0].dot(Quat::from_rotation_y(-3.1)).abs() > 0.999);
            }
            _ => panic!("unexpected channel"),
        }
    }
    let missing = dir.path().join("empty.glb");
    assert!(footprint(Arc::default()).save(&missing).is_err());
    assert!(!missing.exists());
}

#[test]
fn registration_breaks_trail_and_holds_until_next_pose() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("reset.glb");
    let export = footprint(recording(PoseMethod::Estimated, true));
    export.save(&path).unwrap();
    let glb = gltf::Gltf::open(&path).unwrap();
    let trail = glb
        .nodes()
        .find(|node| node.name() == Some("Traveled route"))
        .unwrap();
    let mesh = trail.children().next().unwrap().mesh().unwrap();
    assert_eq!(
        mesh.primitives().next().unwrap().indices().unwrap().count(),
        6
    );
    let animation = glb.animations().next().unwrap();
    let channel = animation.channels().next().unwrap();
    let reader = channel.reader(|_| glb.blob.as_deref());
    let times: Vec<_> = reader.read_inputs().unwrap().collect();
    assert_eq!(times, [0., 0.1, 0.4_f32.next_down(), 0.4]);
    let ReadOutputs::Translations(values) = reader.read_outputs().unwrap() else {
        panic!("missing translations")
    };
    assert_eq!(
        values.map(|v| v[0]).collect::<Vec<_>>(),
        [0., 0.2, 0.2, 0.5]
    );
}

#[test]
fn simulated_route_exports_full_project_cad_and_bundled_field() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let spec = RobotCadBundle::load_from_project(&root)
        .unwrap()
        .compile()
        .unwrap();
    let path = root.join(&spec.cad.as_ref().unwrap().glb_path);
    let model = models::RobotModel::load_sim(&spec, &path, None).unwrap();
    let field = models::Assets::bundled(Default::default(), 3.5668, 3.5668, true).unwrap();
    let export = Export {
        session: recording(PoseMethod::Truth, false),
        clockwise: true,
        field: capture_geometry(|| field.draw_field(scene::FieldLayout::Match)),
        robot: capture_geometry(|| model.draw(Mat4::IDENTITY)),
        cad: true,
    };
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("simulation.glb");
    export.save(&path).unwrap();
    let glb = gltf::Gltf::open(&path).unwrap();
    let robot = glb.nodes().find(|n| n.name() == Some("Robot CAD")).unwrap();
    assert_eq!(robot.children().count(), 377);
    assert!(glb.nodes().count() > glb.meshes().count());
    assert!(glb
        .nodes()
        .any(|n| n.name() == Some("Field") && n.children().count() > 5));
    assert!(glb.nodes().any(|n| n.name() == Some("Traveled route")));
    let (position, rotation, _) = robot.transform().decomposed();
    assert_eq!(Vec3::from_array(position), Vec3::new(0., 0.125, -0.75));
    assert!(
        Quat::from_array(rotation)
            .dot(Quat::from_rotation_y(3.1))
            .abs()
            > 0.999
    );
}
