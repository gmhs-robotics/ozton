//! One instanced display mesh per distinct part. After installation only absolute
//! rigid poses cross the network, so a receiver can skip any intermediate tick.
use std::{collections::BTreeMap, sync::Arc};

use glam::Mat4;
use serde_json::json;
use sha2::{Digest, Sha256};

use super::{sample::Sample, subscription::PoseFormat, wire::Wire, ViewRequest};
use crate::{
    models::{
        gpu::{GpuMesh, GpuMeshData},
        robot::RigidGroup,
    },
    scene,
};

mod geometry {
    //! Static display batches. This path runs only on a layout change.
    use std::collections::BTreeMap;

    use super::{super::wire::MAX_PAYLOAD, Sample, Snapshot};
    use crate::{render3d, scene};

    impl Snapshot {
        // The field is immutable for a given robot revision and fixture mode.
        // Only collect its draws on a geometry packet, never on the pose path.
        pub(super) fn install(&mut self, sample: &Sample, out: &mut Vec<u8>) -> Option<()> {
            let dynamic = self.layout.instances.len();
            if let Some(field) = &sample.model.field {
                let fixed = render3d::capture_geometry(|| {
                    if self.layout.fixtures {
                        field.draw_field_dynamic(&[]);
                    } else {
                        field.draw_field(scene::FieldLayout::Empty);
                    }
                });
                for (mesh, local, _) in fixed {
                    self.instance(&mesh, 0, local);
                }
            }
            if self.meshes.is_empty() {
                return None;
            }
            self.geometry(out)?;
            self.layout.instances.truncate(dynamic);
            Some(())
        }

        fn geometry(&self, out: &mut Vec<u8>) -> Option<()> {
            let mut batches = BTreeMap::<_, Vec<_>>::new();
            for &(id, pose, local) in &self.layout.instances {
                batches.entry(id).or_default().push((pose, local));
            }
            let mut sorted: Vec<_> = batches.into_iter().collect();
            sorted.sort_by_key(|(id, _)| self.meshes[id].has_transparency);
            out.extend((sorted.len() as u32).to_le_bytes());
            for (id, instances) in sorted {
                let mesh = &self.meshes[&id];
                let size =
                    mesh.vertices.len() * 16 + mesh.indices.len() * 4 + instances.len() * 68 + 16;
                if size + out.len() > MAX_PAYLOAD {
                    return None;
                }
                for count in [
                    mesh.vertices.len(),
                    mesh.indices.len(),
                    instances.len(),
                    usize::from(mesh.has_transparency),
                ] {
                    out.extend((count as u32).to_le_bytes());
                }
                out.reserve(size);
                for v in &mesh.vertices {
                    for f in v.pos {
                        out.extend(f.to_le_bytes());
                    }
                    out.extend(v.color.map(|v| (v * 255.).round() as u8));
                }
                for &i in &mesh.indices {
                    out.extend(i.to_le_bytes());
                }
                for (pose, local) in instances {
                    out.extend(pose.to_le_bytes());
                    for f in local.to_cols_array() {
                        out.extend(f.to_le_bytes());
                    }
                }
            }
            Some(())
        }
    }
}
mod poses {
    //! Absolute, display-only transforms. Keep the simulator and logs at full precision.
    //! Four metres either side of field centre covers a standard field. Out-of-range
    //! positions use the original float format, never clamping or wrapping.
    use glam::{Mat4, Quat};

    const UNITS_PER_METRE: f32 = 8192.;
    const RANGE: f32 = 32768. / UNITS_PER_METRE;

    pub(super) fn encode(poses: &[Mat4], compact: bool) -> Option<(Vec<u8>, bool)> {
        let compact = compact
            && poses
                .iter()
                .all(|m| m.w_axis.truncate().abs().max_element() <= RANGE - 1. / UNITS_PER_METRE);
        let stride = if compact { 14 } else { 28 };
        let mut bytes = Vec::with_capacity(stride * poses.len());
        for pose in poses {
            let q = Quat::from_mat4(pose).normalize();
            if !q.is_finite() || !pose.is_finite() {
                return None;
            }
            let p = pose.w_axis.truncate();
            if compact {
                for v in (p * UNITS_PER_METRE)
                    .to_array()
                    .into_iter()
                    .chain((q * 32767.).to_array())
                {
                    bytes.extend((v.round() as i16).to_le_bytes());
                }
            } else {
                for v in p.to_array().into_iter().chain(q.to_array()) {
                    bytes.extend(v.to_le_bytes());
                }
            }
        }
        Some((bytes, compact))
    }

    #[cfg(test)]
    mod tests {
        use glam::Vec3;

        use super::*;

        #[test]
        fn signed_coordinates_and_rotations_round_trip_at_display_precision() {
            let q = Quat::from_rotation_y(-1.4);
            let p = Vec3::new(-1.234, 0.13, 3.99);
            let (bytes, packed) = encode(&[Mat4::from_rotation_translation(q, p)], true).unwrap();
            assert!(packed);
            assert_eq!(bytes.len(), 14);
            let value =
                |i: usize| i16::from_le_bytes(bytes[2 * i..2 + 2 * i].try_into().unwrap()) as f32;
            let position = Vec3::new(value(0), value(1), value(2)) / UNITS_PER_METRE;
            assert!((position - p).abs().max_element() <= 0.5 / UNITS_PER_METRE);
            let rotation = Quat::from_xyzw(value(3), value(4), value(5), value(6)).normalize();
            assert!((rotation * Vec3::X - q * Vec3::X).length() < 0.0001);
        }

        #[test]
        fn falls_back_for_the_whole_packet_without_clipping() {
            let poses = [Mat4::IDENTITY, Mat4::from_translation(Vec3::Z * 4.1)];
            let (expected, _) = encode(&poses, false).unwrap();
            assert_eq!(encode(&poses, true).unwrap(), (expected, false));
            assert!(encode(&[Mat4::NAN], true).is_none());
        }
    }
}
mod records {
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
}

const MAX_POSES: usize = 8192;

#[derive(Default, PartialEq)]
struct Layout {
    instances: Vec<(u64, u32, Mat4)>,
    fixtures: bool,
    pose_count: usize,
}

struct Snapshot {
    poses: Vec<Mat4>,
    layout: Layout,
    meshes: BTreeMap<u64, Arc<GpuMeshData>>,
}

impl Snapshot {
    fn instance(&mut self, mesh: &Arc<GpuMeshData>, pose: u32, local: Mat4) {
        let mesh = mesh
            .detail
            .as_ref()
            .and_then(|d| d.levels.last())
            .map_or(mesh, |(_, m)| m);
        if mesh.indices.is_empty() {
            return;
        }
        self.layout.instances.push((mesh.id, pose, local));
        self.meshes.entry(mesh.id).or_insert_with(|| mesh.clone());
    }

    fn pose(&mut self, world: Mat4) -> u32 {
        self.poses.push(world);
        (self.poses.len() - 1) as u32
    }

    fn collect(sample: &Sample) -> Option<Self> {
        let display = sample.model.resolve(
            sample.live.as_deref(),
            sample.recording.as_deref(),
            Some(sample.frame),
            sample.frame.pose,
        );
        let world = display.world.unwrap_or(Mat4::IDENTITY);
        let mut frame = Self {
            poses: vec![Mat4::IDENTITY, world],
            layout: Layout::default(),
            meshes: BTreeMap::new(),
        };
        let robot = &sample.model.model;
        let mut groups = BTreeMap::from([(RigidGroup::Rest, 1)]);
        let collect = |key, mesh: &GpuMesh, pose, local| {
            let index = *groups.entry(key).or_insert_with(|| frame.pose(pose));
            frame.instance(mesh.data(), index, local);
        };
        if display.world.is_some() {
            robot.visit_resolved(world, &display.scene, false, collect);
        }
        if let Some(field) = &sample.model.field {
            let state = scene::FieldState::new(&display.scene, display.layout);
            frame.layout.fixtures = state.fixtures;
            if state.fixtures {
                for (group, transform) in field.moving_instances(state.score) {
                    let index = frame.pose(transform);
                    for mesh in group {
                        frame.instance(mesh.data(), index, Mat4::IDENTITY);
                    }
                }
            }
            for piece in state.pieces(field) {
                let index = frame.pose(piece.transform());
                for mesh in field.piece_meshes(piece) {
                    frame.instance(mesh.data(), index, Mat4::IDENTITY);
                }
            }
        }
        frame.layout.pose_count = frame.poses.len();
        (frame.poses.len() <= MAX_POSES).then_some(frame)
    }
}

#[derive(Default)]
pub(super) struct MeshCache {
    layout: Layout,
    key: String,
}

impl MeshCache {
    pub(super) fn encode(
        &mut self,
        sample: Sample,
        stream: &str,
        sequence: u64,
        view: &ViewRequest,
        format: PoseFormat,
        wire: &mut Wire,
    ) -> Option<(Vec<u8>, bool)> {
        let mut snapshot = Snapshot::collect(&sample)?;
        let install = snapshot.layout != self.layout;
        let (poses, compact) = poses::encode(&snapshot.poses, view.compact && !install)?;
        let count = (snapshot.poses.len() as u32).to_le_bytes();
        let mut batches = Vec::new();
        if install {
            snapshot.install(&sample, &mut batches)?;
            // Include the original pose count so the mesh survives a protocol upgrade.
            self.key = hex::encode(
                Sha256::new()
                    .chain_update(count)
                    .chain_update(&batches)
                    .finalize(),
            );
            self.layout = snapshot.layout;
            if sequence == 1 && view.reuse.as_ref() == Some(&self.key) {
                batches.clear();
            }
        }

        let records;
        let (geometry_bytes, payload): (_, &[&[u8]]) = match format {
            PoseFormat::Ozlog => {
                records = records::encode(
                    &poses,
                    compact,
                    sample.model.revision,
                    &self.key,
                    sample.frame,
                )?;
                (Some(batches.len()), &[&batches, &records])
            }
            PoseFormat::CountPrefixed => (None, &[&count, &poses, &batches]),
        };
        let key = (install || geometry_bytes.is_some()).then_some(&self.key);
        let (min, max) = sample.model.model.bounds();
        let metadata = serde_json::to_vec(&json!({
            "stream": stream, "sequence": sequence, "frame": sample.frame,
            "geometry": !batches.is_empty(), "mesh": key, "compact": compact,
            "geometryBytes": geometry_bytes, "ozlog": geometry_bytes.map(|_| ozton_log::SCHEMA),
            "center": ((min + max) * 0.5).to_array(), "radius": min.distance(max) * 0.5,
            "fieldRadius": crate::field_map::field_map().gps.inner_wall_m as f32 * std::f32::consts::SQRT_2
        })).ok()?;
        Some((wire.send(&metadata, payload).ok()?, install))
    }
}
