use super::*;
use crate::render3d::lod;
#[test]
fn drivetrain_detail_adapts_to_projected_error() {
    let assembly = Assembly::load(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad/meshes.glb"),
    )
    .unwrap();
    let (min, max) = assembly.bounds(Mat4::IDENTITY);
    let center = (min + max) * 0.5;
    let radius = (max - min).length() * 0.5;
    let count = |distance: f32, resolution: f32, offset: f32, full_cad| {
        let camera = Camera3D {
            position: center + vec3(0.4, 0.6, 0.65).normalize() * distance * radius,
            target: center,
            z_near: 0.01 * radius,
            z_far: 100. * radius,
            aspect: Some(1.),
            ..Default::default()
        };
        set_camera(
            &camera,
            Effects {
                full_cad,
                ..Default::default()
            },
        );
        for i in &assembly.instances {
            assembly.meshes[i.mesh]
                .as_ref()
                .unwrap()
                .gpu
                .draw(Mat4::from_translation(Vec3::X * offset * radius) * i.transform);
        }
        let mut pass = take_scene_pass().unwrap();
        let (triangles, _) = lod::select(&mut pass, eframe::egui::Vec2::splat(resolution));
        (triangles, pass.static_draws.len())
    };
    let original: usize = assembly
        .instances
        .iter()
        .map(|i| assembly.meshes[i.mesh].as_ref().unwrap().triangles)
        .sum();
    let field = count(24., 900., 0., false);
    let robot = count(3., 900., 0., false);
    let close = count(3., 4000., 0., false);
    eprintln!("Field {field:?}, robot {robot:?}, close {close:?}, source {original}");
    assert_eq!(count(24., 900., 0., true), (original, 377));
    assert_eq!(field.1, 377);
    assert_eq!(robot.1, 377);
    assert!(field.0 < robot.0 && robot.0 < close.0 && close.0 <= original);
    assert_eq!(count(3., 900., 20., false), (0, 0));
}
