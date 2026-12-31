use super::*;

#[test]
fn camera_projection_survives_live_remapping_and_export() {
    use wire::flat;
    let mut frame = Vec::new();
    wire::encode_record(
        &mut frame,
        0,
        Some(Duration::from_micros(5678)),
        |builder| {
            let id = builder.create_string("field");
            let field_map = flat::FieldMap::create(
                builder,
                &flat::FieldMapArgs {
                    id: Some(id),
                    revision: 42,
                },
            );
            let projection = flat::CameraProjection::create(
                builder,
                &flat::CameraProjectionArgs {
                    forward: Some(&flat::Vector3::new(0., 1., 0.)),
                    up: Some(&flat::Vector3::new(0., 0., 1.)),
                    fx: 123.4,
                    frame_sequence: Some(7),
                    field_map: Some(field_map),
                    ..Default::default()
                },
            );
            let camera = flat::CameraPose::create(
                builder,
                &flat::CameraPoseArgs {
                    sequence: 10,
                    position: Some(&flat::PlanarPose::new(1., 2., 3.)),
                    field_map: Some(field_map),
                    projection: Some(projection),
                    viewpoint: None,
                },
            );
            Ok((flat::Payload::CameraPose, camera.as_union_value()))
        },
    )
    .unwrap();
    let dir = tempfile::tempdir().unwrap();
    let raw = dir.path().join("raw.log");
    let mut writer = MixedWriter::compact(&raw).unwrap();
    let index = writer
        .attach(&InputInfo::new("phone", "real", Some(clock(234))))
        .unwrap();
    writer.append_frames(index, &frame).unwrap();
    writer.finish().unwrap();
    let original = SynchronizedSession::open(&raw).unwrap();
    let (id, session, map) = original.sources().next().unwrap();
    let mixed = dir.path().join("mixed.log");
    save_mixed(&mixed, &[MixedInput::new(id, "real", map, session)]).unwrap();
    let decoded = SynchronizedSession::open(&mixed).unwrap();
    let row = decoded.rows(234, 234)[0].row;
    assert_eq!(row.kind, "CAMERA_POSE");
    assert_eq!(row.unsigned("field_map_revision"), Some(42));
    let packet = row.original.as_ref().unwrap();
    assert_eq!(packet.micros(), Some(5678));
    assert!(packet
        .record()
        .payload_as_camera_pose()
        .unwrap()
        .projection()
        .is_some());
}
