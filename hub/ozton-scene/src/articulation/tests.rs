use super::*;

#[test]
fn reimport_rebinds_recorded_motion_and_reports_replaced_occurrences() {
    use std::time::Duration;

    use ozton_analysis::mechanism_playback;
    use ozton_log::{FILE_HEADER, JointUnit};

    let joint = |part: &str| CadJoint {
        motion: CadJointMotion::Translation,
        onshape_occurrence: vec![part.into()],
        gltf_node: None,
        axis_right_forward_up: [0.0, 0.0, 1.0],
        origin_right_forward_up_m: [0.0; 3],
        position_at_rest: 0.10,
    };
    let joints = BTreeMap::from([
        ("arm".into(), joint("arm-old")),
        ("lift".into(), joint("lift-carriage")),
    ]);
    let mesh = |node, occurrence: &str| Instance {
        mesh: 0,
        transform: Mat4::IDENTITY,
        path: vec![occurrence.into()],
        nodes: vec![node],
        label: occurrence.into(),
    };
    let mut bytes = FILE_HEADER.to_vec();
    let mut frame = Vec::new();
    for (ms, position) in [(10, 0.15), (50, 0.55)] {
        JointPosition {
            source: JointSource::Robot,
            name: "lift",
            unit: JointUnit::Metres,
            position,
            velocity: None,
        }
        .encode(&mut frame, Duration::from_millis(ms))
        .unwrap();
        bytes.extend_from_slice(&frame);
    }
    let recording = ozton_analysis::log::parse(bytes.as_slice()).unwrap();

    let initial = [mesh(7, "lift-carriage"), mesh(8, "arm-old")];
    let (model, issues) = Articulation::bind(&joints, &initial);
    assert!(issues.is_empty());
    let pose = model.pose(mechanism_playback::at(&recording[0], 0.020));
    let lift = Mat4::from_translation(vec3(0.0, 0.25, 0.0));
    assert!(model.transform_instance(0, &pose).abs_diff_eq(lift, 1e-6));

    let revised = [mesh(13, "arm-new"), mesh(14, "lift-carriage")];
    let (model, issues) = Articulation::bind(&joints, &revised);
    assert_eq!(
        issues,
        ["CAD joint arm does not match any displayed geometry"]
    );
    let pose = model.pose(mechanism_playback::at(&recording[0], 0.020));
    assert_eq!(model.transform_instance(0, &pose), Mat4::IDENTITY);
    assert!(model.transform_instance(1, &pose).abs_diff_eq(lift, 1e-6));
}

#[test]
fn moving_parent_carries_child_hinge_and_preserves_hinge_origin() {
    let lift = Axis {
        name: "lift".into(),
        origin: Vec3::ZERO,
        direction: Vec3::Y,
        motion: CadJointMotion::Translation,
        rest: 0.0,
    };
    let pivot = Axis {
        name: "pivot".into(),
        origin: vec3(0.0, 0.25, 0.0),
        direction: Vec3::X,
        motion: CadJointMotion::Rotation,
        rest: 0.0,
    };
    let transform = lift.transform(0.20) * pivot.transform(std::f32::consts::FRAC_PI_2);
    let hinge = transform.transform_point3(pivot.origin);
    let tip = transform.transform_point3(pivot.origin + Vec3::Y);
    assert!(hinge.abs_diff_eq(vec3(0.0, 0.45, 0.0), 1e-6));
    assert!(tip.abs_diff_eq(vec3(0.0, 0.45, 1.0), 1e-6));
}
