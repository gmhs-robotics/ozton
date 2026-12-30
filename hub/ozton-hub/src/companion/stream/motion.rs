//! One instanced display mesh per distinct part. After installation only absolute
//! rigid poses cross the network, so a receiver can skip any intermediate tick.
use std::{collections::BTreeMap, sync::Arc};

use glam::Mat4;
use serde_json::json;
use sha2::{Digest, Sha256};

use super::sample::Sample;
use crate::{
    models::{
        gpu::{GpuMesh, GpuMeshData},
        robot::RigidGroup,
    },
    scene, sim_events,
};

mod geometry;
mod poses;

const MAX_POSES: usize = 8192;

#[derive(Default, PartialEq)]
pub(super) struct Layout {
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
            frame.layout.fixtures = pieces.is_some();
            for piece in pieces.iter().flatten() {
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

pub(super) fn encode(
    sample: Sample,
    stream: &str,
    sequence: u64,
    view: &super::ViewRequest,
    layout: &mut Layout,
    wire: &mut super::wire::Wire,
) -> Option<(Vec<u8>, bool)> {
    let mut snapshot = Snapshot::collect(&sample)?;
    let install = snapshot.layout != *layout;
    let (mut bytes, compact) = poses::encode(&snapshot.poses, view.compact && !install)?;
    let mut geometry = install;
    let mut key = None;
    if install {
        let start = bytes.len();
        snapshot.install(&sample, &mut bytes)?;
        // The GPU buffer includes a pose prefix. Include its count in the
        // identity so cached batch offsets cannot refer to a different prefix.
        let digest = Sha256::new()
            .chain_update(&bytes[..4])
            .chain_update(&bytes[start..])
            .finalize();
        let mesh = hex::encode(digest);
        if sequence == 1 && view.reuse.as_ref() == Some(&mesh) {
            bytes.truncate(start);
            geometry = false;
        }
        key = Some(mesh);
        *layout = snapshot.layout;
    }
    let (min, max) = sample.model.model.bounds();
    let metadata = serde_json::to_vec(&json!({
        "stream":stream,"sequence":sequence,"frame":sample.frame,"geometry":geometry,
        "mesh":key, "compact": compact,
        "center": ((min+max)*0.5).to_array(),"radius": min.distance(max)*0.5,
        "fieldRadius":crate::field_map::field_map().gps.inner_wall_m as f32 * std::f32::consts::SQRT_2
    })).ok()?;
    Some((wire.send(&metadata, &bytes).ok()?, install))
}
