use super::*;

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
    let parts = [
        flat_part(0., 0.025, 0.12, true),
        flat_part(0.25, 0.045, 0.14, true),
        flat_part(0.5, 0.045, 0.18, false),
    ];
    assert!(parts[2].mounts(None).is_empty());
    let surfaces: Vec<_> = parts.iter().flat_map(|part| part.mounts(None)).collect();
    let tags = layout(&surfaces, &parts, 0.1, &[], &[200, 201]).unwrap();
    assert_eq!(tags.len(), 2);
    assert_eq!(tags[0].height_m, 0.12);
    assert_eq!(tags[1].height_m, 0.14);
    tags.iter().for_each(|tag| tag.validate().unwrap());
    assert!(layout(&surfaces, &parts, 0.1, &[], &[200, 201, 202]).is_err());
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
    let parts = [mount, wall];
    assert!(layout(&surfaces, &parts, 0.1, &[], &[200]).is_err());
    assert!(layout(&surfaces, &parts, 0.05, &[], &[200]).is_ok());
}

#[test]
fn packs_requested_count_and_reserves_existing_print_borders() {
    let part = flat_part(0., 0.25, 0.125, true);
    let surfaces = part.mounts(None);
    let parts = [part];
    let tags = layout(&surfaces, &parts, 0.1, &[], &[200, 201, 202, 203]).unwrap();
    assert_eq!(tags.len(), 4);
    assert!(layout(&surfaces, &parts, 0.1, &tags, &[204]).is_err());
    assert!(layout(&surfaces, &parts, 0.51, &[], &[200]).is_ok());
}
