//! One instanced display mesh per distinct part. After installation only absolute
//! rigid poses cross the network, so a receiver can skip any intermediate tick.
use std::{collections::BTreeMap, sync::Arc};

use glam::{Mat4, Quat};
use serde_json::json;

use super::sample::Sample;
use crate::{
    models::{
        gpu::{GpuMesh, GpuMeshData},
        robot::RigidGroup,
    },
    render3d, scene, sim_events,
};

const MAX_SCENE: usize = 48 * 1024 * 1024;
const MAX_POSES: usize = 8192;

#[derive(Default, PartialEq)]
pub(super) struct Layout(Vec<(u64, u32, Mat4)>);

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
        self.layout.0.push((mesh.id, pose, local));
        self.meshes.entry(mesh.id).or_insert_with(|| mesh.clone());
    }

    fn pose(&mut self, world: Mat4) -> u32 {
        self.poses.push(world);
        (self.poses.len() - 1) as u32
    }

    fn collect(sample: &Sample) -> Option<Self> {
        let live = sample.live.as_deref();
        let recording = sample
            .recording
            .as_deref()
            .map(|s| ozton_scene::replay::Frame::at(s, sample.frame.seconds));
        let truth = live
            .map(|s| scene::TruthPose3D::from(s.truth))
            .or_else(|| recording?.truth().map(|t| t.pose));
        let chassis = truth.map(|t| t.world_transform()).or_else(|| {
            sample
                .frame
                .pose
                .map(|[x, y, h]| scene::Pose { x, y, h }.transform(false))
        });
        let world = chassis.unwrap_or(Mat4::IDENTITY);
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
        if let Some(r) = recording {
            let motion = robot.sample_recording(r, false, false).ok()?;
            robot.visit_recorded(world, r, &motion, false, collect);
        } else if chassis.is_some() {
            robot.visit_sim(
                world,
                live.map(|s| &s.bodies),
                Mat4::IDENTITY,
                None,
                false,
                collect,
            );
        }
        if let Some(field) = &sample.model.field {
            let pieces = live
                .filter(|s| !s.pieces.is_empty())
                .map(|s| sim_events::pieces_from_wire(&s.pieces))
                .or_else(|| recording?.pieces());
            let fixed = render3d::capture_geometry(|| {
                if pieces.is_some() {
                    field.draw_field_dynamic(&[]);
                    field.draw_moving(None);
                } else {
                    field.draw_field(scene::FieldLayout::Empty);
                }
            });
            for (mesh, local, _) in fixed {
                frame.instance(&mesh, 0, local);
            }
            for piece in pieces.iter().flatten() {
                let index = frame.pose(piece.transform());
                for mesh in field.piece_meshes(piece) {
                    frame.instance(mesh.data(), index, Mat4::IDENTITY);
                }
            }
        }
        (frame.poses.len() <= MAX_POSES && !frame.meshes.is_empty()).then_some(frame)
    }

    fn geometry(&self, out: &mut Vec<u8>) -> Option<()> {
        let mut batches = BTreeMap::<_, Vec<_>>::new();
        for &(id, pose, local) in &self.layout.0 {
            batches.entry(id).or_default().push((pose, local));
        }
        let mut sorted: Vec<_> = batches.into_iter().collect();
        sorted.sort_by_key(|(id, _)| self.meshes[id].has_transparency);
        out.extend((sorted.len() as u32).to_le_bytes());
        for (id, instances) in sorted {
            let mesh = &self.meshes[&id];
            let size =
                mesh.vertices.len() * 16 + mesh.indices.len() * 4 + instances.len() * 68 + 16;
            if size + out.len() > MAX_SCENE {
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

pub(super) fn encode(
    sample: Sample,
    stream: &str,
    sequence: u64,
    layout: &mut Layout,
) -> Option<(Vec<u8>, bool)> {
    let snapshot = Snapshot::collect(&sample)?;
    let install = snapshot.layout != *layout;
    let mut bytes = Vec::new();
    bytes.extend((snapshot.poses.len() as u32).to_le_bytes());
    for pose in &snapshot.poses {
        let q = Quat::from_mat4(pose).normalize();
        if !q.is_finite() || !pose.is_finite() {
            return None;
        }
        for f in pose
            .w_axis
            .truncate()
            .to_array()
            .into_iter()
            .chain(q.to_array())
        {
            bytes.extend(f.to_le_bytes());
        }
    }
    if install {
        snapshot.geometry(&mut bytes)?;
        *layout = snapshot.layout;
    }
    let (min, max) = sample.model.model.bounds();
    let metadata = serde_json::to_vec(&json!({
        "stream":stream,"sequence":sequence,"frame":sample.frame,"geometry":install,
        "center": ((min+max)*0.5).to_array(),"radius": min.distance(max)*0.5,
        "fieldRadius":crate::field_map::field_map().gps.inner_wall_m as f32 * std::f32::consts::SQRT_2
    })).ok()?;
    Some((super::packet(&metadata, &bytes), install))
}
