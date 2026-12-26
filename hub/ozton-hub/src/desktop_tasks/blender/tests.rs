use std::time::Duration;

use glam::Mat4;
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

#[test]
fn full_recording_includes_all_sessions_and_preserves_cuts() {
    let session = recording(PoseMethod::Estimated, true);
    let duration = session.duration;
    let keys =
        motion::Motion::recording(&[session.clone(), session], true, [0., duration * 2.]).unwrap();
    let keys = serde_json::to_value(keys).unwrap();
    let keys = keys.as_array().unwrap();
    assert_eq!(keys[0]["seconds"], 0.);
    assert_eq!(keys.last().unwrap()["seconds"], duration * 2.);
    assert_eq!(
        keys.iter().filter(|k| k["discontinuity"] == true).count(),
        3
    );
}

#[test]
fn range_interpolates_start_and_holds_through_registration_cut() {
    let session = recording(PoseMethod::Estimated, true);
    let keys = motion::Motion::recording(&[session], true, [0.15, 0.35]).unwrap();
    let keys = serde_json::to_value(keys).unwrap();
    let keys = keys.as_array().unwrap();
    assert_eq!(keys.len(), 3);
    assert_eq!(keys[0]["seconds"], 0.);
    assert!((keys[0]["position"][0].as_f64().unwrap() - 0.1).abs() < 1e-6);
    assert!((keys[2]["position"][0].as_f64().unwrap() - 0.2).abs() < 1e-6);
}

#[test]
#[ignore = "requires Blender 4.5 or later on PATH or in OZTON_BLENDER"]
fn native_scene_contains_full_cad_field_camera_and_animation() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let spec = RobotCadBundle::load_from_project(&root)
        .unwrap()
        .compile()
        .unwrap();
    let path = root.join(&spec.cad.as_ref().unwrap().glb_path);
    let model = models::RobotModel::load_sim(&spec, &path, None).unwrap();
    let field = models::Assets::bundled(Default::default(), 3.5668, 3.5668, true).unwrap();
    let session = recording(PoseMethod::Truth, false);
    let mut settings = Settings::new(&Default::default(), Default::default(), session.duration, 1);
    settings.follow = true;
    let export = Export {
        settings,
        sessions: vec![session],
        clockwise: true,
        field: capture_geometry(|| field.draw_field(scene::FieldLayout::Match)),
        robot: capture_geometry(|| model.draw(Mat4::IDENTITY)),
        cad: true,
    };
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("recording.blend");
    export.write_scene(&path).unwrap();
    assert!(export.write_scene(&path).is_err());
    let output = Command::new(&export.settings.blender)
        .env("ALSOFT_DRIVERS", "null")
        .args(["--background", "-noaudio", "--disable-autoexec"])
        .arg(&path)
        .args([
            "--python-exit-code",
            "1",
            "--python-expr",
            r#"
import bpy
scene = bpy.context.scene
robot = bpy.data.objects["Robot CAD"]
assert len(robot.children) == 377
assert len(bpy.data.collections["Field"].objects) > 5
assert len(bpy.data.collections) == 3
assert scene.render.engine == "CYCLES" and scene.cycles.use_denoising
assert scene.render.fps == 60 and scene.frame_start == 1 and scene.frame_end == 31
assert scene.camera.constraints[0].target == robot
assert all(m.use_nodes for m in bpy.data.materials)
assert abs(robot.location.y - 0.75) < 1e-6 and abs(robot.location.z - 0.125) < 1e-6
before = scene.camera.matrix_world.translation.copy()
scene.frame_set(scene.frame_end)
assert abs(robot.location.x - 0.5) < 1e-6
assert abs(scene.camera.matrix_world.translation.x - before.x - 0.5) < 1e-6
scene.render.resolution_percentage = 20
scene.cycles.samples = 4
scene.render.filepath = bpy.data.filepath + ".png"
bpy.ops.render.render(write_still=True)
"#,
        ])
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "{}\n{}",
        String::from_utf8_lossy(&output.stderr),
        String::from_utf8_lossy(&output.stdout)
    );
    assert!(dir.path().join("recording.blend.png").is_file());
}
