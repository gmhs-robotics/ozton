//! Absolute render-only transforms. An entity is its pose slot in the
//! content-addressed mesh. Keep these events out of ROBOT_POSE and BODY_POSES.
use std::time::Duration;

use ozton_log::{observation::RECORDING_CHUNK_BYTES, Value};

use crate::companion::FieldSnapshot;

pub(super) fn encode(
    poses: &[u8],
    compact: bool,
    revision: u64,
    mesh: &str,
    frame: FieldSnapshot,
) -> Option<Vec<u8>> {
    let stride = if compact { 14 } else { 28 };
    let per_record = RECORDING_CHUNK_BYTES / stride;
    let count = poses.len() / stride;
    if poses.len() != count * stride || !(2..=super::MAX_POSES).contains(&count) {
        return None;
    }
    let time = Duration::try_from_secs_f64(frame.seconds).ok()?;
    let mut out = Vec::with_capacity(poses.len());
    let mut packet = Vec::new();
    for (index, group) in poses.chunks(per_record * stride).enumerate() {
        ozton_log::encode_in(
            &mut packet,
            revision,
            "RENDER_POSES",
            Some(time),
            [
                ("scene_revision", Value::Text(mesh)),
                ("provenance", Value::Text("derived_preview")),
                ("source", Value::Text(frame.source.unwrap_or("unknown"))),
                ("first_entity", Value::Unsigned((index * per_record) as u64)),
                ("entities", Value::Unsigned(count as u64)),
                ("compact", Value::Bool(compact)),
                ("xyz_xyzw", Value::Bytes(group)),
            ],
        )
        .ok()?;
        out.extend_from_slice(&packet);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_snapshot_is_a_complete_set_of_native_records() {
        for compact in [true, false] {
            let stride = if compact { 14 } else { 28 };
            let poses = vec![42; super::super::MAX_POSES * stride];
            let frame = FieldSnapshot {
                entity: 1,
                policy: Default::default(),
                clockwise: false,
                layout: crate::scene::FieldLayout::Match,

                seconds: 0.25,
                duration: 1.,
                pose: None,
                source: Some("Truth"),
            };
            let mut decoder = ozton_log::Decoder::default();
            decoder.push(&encode(&poses, compact, 75, "mesh", frame).unwrap());
            let mut decoded = Vec::new();
            for p in decoder.by_ref() {
                assert_eq!(p.kind(), "RENDER_POSES");
                assert!(p.robot_pose().is_none());
                assert_eq!(p.micros(), Some(250000));
                assert_eq!(p.stream_id(), 75);
                let fields: std::collections::BTreeMap<_, _> = p.fields().collect();
                assert_eq!(fields["provenance"], Value::Text("derived_preview"));
                assert_eq!(fields["scene_revision"], Value::Text("mesh"));
                assert_eq!(
                    fields["first_entity"],
                    Value::Unsigned((decoded.len() / stride) as u64)
                );
                let Value::Bytes(bytes) = fields["xyz_xyzw"] else {
                    panic!()
                };
                decoded.extend_from_slice(bytes);
            }
            assert_eq!(decoder.discarded_bytes(), 0);
            assert_eq!(decoded, poses);
        }
    }
}
