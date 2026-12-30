use envelope::Travel;

use super::*;

fn layout(
    surfaces: Vec<Surface>,
    parts: Vec<Part>,
    size: f64,
    existing: &[RobotTag],
    ids: &[u32],
) -> Result<Vec<RobotTag>, String> {
    fit_layouts(
        &[Layout {
            face: Face::Top,
            parts,
            surfaces,
        }],
        &[],
        size,
        existing,
        ids,
    )
}

fn flat_part(left: f64, width: f64, height: f64, fixed: bool) -> Part {
    let a = DVec3::new(left, 0., height);
    let b = a + DVec3::X * width;
    let c = b + DVec3::Y * width;
    let d = a + DVec3::Y * width;
    Part::new(
        [[a, b, c], [c, d, a]]
            .into_iter()
            .filter_map(Triangle::new)
            .collect(),
        fixed,
    )
    .unwrap()
}

#[test]
fn rigid_prints_can_overhang_multiple_fixed_mounts() {
    let parts = vec![
        flat_part(0., 0.025, 0.12, true),
        flat_part(0.25, 0.045, 0.14, true),
        flat_part(0.5, 0.045, 0.18, false),
    ];
    assert!(parts[2].mounts(None).is_empty());
    let surfaces: Vec<_> = parts.iter().flat_map(|part| part.mounts(None)).collect();
    let tags = fit_layouts(
        &[Layout {
            face: Face::Top,
            parts,
            surfaces,
        }],
        &[],
        0.1,
        &[],
        &[200, 201],
    )
    .unwrap();
    assert_eq!(tags.len(), 2);
    assert_eq!(tags[0].height_m, 0.12);
    assert_eq!(tags[1].height_m, 0.14);
    tags.iter().for_each(|tag| tag.validate().unwrap());
}

#[test]
fn checks_overhanging_border_against_a_moving_wall() {
    let mount = flat_part(0., 0.02, 0.12, true);
    let surfaces = mount.mounts(None);
    let wall = Part::new(
        vec![Triangle::new([
            DVec3::new(0.068, -0.1, 0.),
            DVec3::new(0.068, 0.1, 0.),
            DVec3::new(0.068, 0., 0.3),
        ])
        .unwrap()],
        false,
    )
    .unwrap();
    assert!(layout(surfaces, vec![mount, wall], 0.1, &[], &[200]).is_err());
}

#[test]
fn packs_requested_count_and_reserves_existing_print_borders() {
    let part = flat_part(0., 0.25, 0.125, true);
    let surfaces = part.mounts(None);
    let layouts = [Layout {
        face: Face::Top,
        parts: vec![part],
        surfaces,
    }];
    let tags = fit_layouts(&layouts, &[], 0.1, &[], &[200, 201, 202, 203]).unwrap();
    assert_eq!(
        tags.iter().map(|tag| tag.id).collect::<Vec<_>>(),
        [200, 201, 202, 203]
    );
    assert!(fit_layouts(&layouts, &[], 0.1, &tags, &[204]).is_err());
    assert!(fit_layouts(&layouts, &[], 0.51, &[], &[200]).is_ok());
}

#[test]
fn spreads_tags_between_top_and_side_and_preserves_distinct_ids() {
    let mut top = Layout::new(Face::Top);
    let mut right = Layout::new(Face::Right);
    top.surfaces = flat_part(0., 0.3, 0.4, true).mounts(None);
    right.surfaces = flat_part(0., 0.2, 0.4, true).mounts(None);
    let tags = fit_layouts(&[top, right], &[], 0.05, &[], &[200, 201]).unwrap();
    assert!(!tags[0].side_mount);
    assert!(tags[1].side_mount);
    assert_eq!([tags[0].id, tags[1].id], [200, 201]);
    assert!((tags[1].right_m - 0.4).abs() < PLANE);
}

#[test]
fn cascaded_slide_strokes_block_a_clear_stowed_mount() {
    let mount = flat_part(0., 0.05, 0.4, true);
    let layouts = [Layout {
        face: Face::Top,
        surfaces: mount.mounts(None),
        parts: vec![mount],
    }];
    let stowed = Envelope {
        min: DVec3::new(0., 0., 0.1),
        max: DVec3::new(0.05, 0.05, 0.15),
    };
    let slide = Travel::Slide {
        axis: DVec3::Z,
        range: [0., 0.15],
    };
    assert!(fit_layouts(&layouts, &[stowed], 0.05, &[], &[200]).is_ok());
    assert!(fit_layouts(&layouts, &[slide.sweep(stowed)], 0.05, &[], &[200]).is_ok());
    let cascaded = slide.sweep(slide.sweep(stowed));
    assert!(fit_layouts(&layouts, &[cascaded], 0.05, &[], &[200]).is_err());
}

#[test]
fn pivot_sweep_includes_extrema_between_end_stops() {
    let point = Envelope {
        min: DVec3::X,
        max: DVec3::X,
    };
    let travel = Travel::Pivot {
        center: DVec3::ZERO,
        axis: DVec3::Y,
        range: [-std::f64::consts::PI, 0.],
    };
    let envelope = travel.sweep(point);
    assert!((envelope.max.z - 1.).abs() < PLANE);
    assert!((envelope.min.x + 1.).abs() < PLANE);
    assert!(envelope.min.z.abs() < PLANE);
}

#[test]
fn places_unique_tags_on_the_drivetrain_example_cad() {
    let directory = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let bundle = ozton_robot_model::RobotCadBundle::load_from_dir(&directory, None).unwrap();
    let spec = bundle.compile().unwrap();
    let robot = super::super::RobotModel::load_sim(&spec, &bundle.meshes_path(), None).unwrap();
    let tags = robot.fit_tags(&spec, None, 2, DEFAULT_SIZE_M, &[]).unwrap();
    assert_eq!([tags[0].id, tags[1].id], [200, 201]);
    let next = robot
        .fit_tags(&spec, None, 1, DEFAULT_SIZE_M, &tags)
        .unwrap();
    assert_eq!(next[0].id, 202);
}
