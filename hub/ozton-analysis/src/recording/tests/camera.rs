use super::*;

#[test]
fn camera_projection_survives_live_remapping_and_export() {
    use wire::Value;
    let mut frame = Vec::new();
    wire::encode_in(
        &mut frame,
        0,
        "CAMERA_POSE",
        Some(Duration::from_micros(5678)),
        [
            ("sequence", Value::Unsigned(10)),
            ("x_m", Value::Number(1.)),
            ("y_m", Value::Number(2.)),
            ("heading_rad", Value::Number(3.)),
            ("field_map_id", Value::Text("field")),
            ("field_map_revision", Value::Unsigned(42)),
            ("projection.fx", Value::Number(123.4)),
            ("projection.sequence", Value::Unsigned(7)),
        ],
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
    assert_eq!(row.timestamp_us, Some(5678));
    assert_eq!(row.num("projection.fx"), Some(123.4));
    assert_eq!(row.unsigned("projection.sequence"), Some(7));
}
