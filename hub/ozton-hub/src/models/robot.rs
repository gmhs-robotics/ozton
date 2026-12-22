//! GPU-resident CAD robot with Onshape occurrence bindings to Rapier rigid bodies.
mod articulation;
mod glb;

use std::{
    collections::{BTreeMap, HashMap},
    f32::consts::FRAC_PI_2,
    path::Path,
    time::Instant,
};

use ozton_analysis::project::CadJoint;
use ozton_diagnostics::wire::JointPosition;
use ozton_sim_core::{protocol::BodyPose, SimRobotSpec};

use self::{articulation::Articulation, glb::Assembly};
use super::gpu::GpuMesh;
use crate::render3d::*;

pub struct RobotModel {
    assembly: Assembly,
    root: Mat4,
    bounds: (Vec3, Vec3),
    bindings: Vec<Option<Binding>>,
    articulation: Articulation,
    pub triangles: usize,
}

struct Binding {
    body_id: String,
    local_mesh: Mat4,
}

fn z_up_to_view() -> Mat4 {
    Mat4::from_rotation_x(-FRAC_PI_2)
}

fn rigid_transform(position_m: [f32; 3], rotation_xyzw: [f32; 4]) -> Mat4 {
    Mat4::from_rotation_translation(
        Quat::from_array(rotation_xyzw),
        Vec3::from_array(position_m),
    )
}

impl RobotModel {
    pub fn load_sim(
        spec: &SimRobotSpec,
        path: &Path,
        replay_joints: Option<&BTreeMap<String, CadJoint>>,
    ) -> Result<Self, String> {
        let started = Instant::now();
        let cad = spec
            .cad
            .as_ref()
            .ok_or("Simulation spec has no CAD alignment")?;
        let assembly = Assembly::load(path)?;
        let rebase = rigid_transform(
            cad.translation_m.map(|x| x as f32),
            cad.rotation_xyzw.map(|x| x as f32),
        ) * Mat4::from_scale(Vec3::splat(cad.metres_per_unit as f32));
        let bodies: HashMap<_, _> = spec
            .bodies
            .iter()
            .map(|body| {
                let inverse_rest = rigid_transform(
                    body.initial_pos_local_m.map(|x| x as f32),
                    body.initial_quat_xyzw.map(|x| x as f32),
                )
                .inverse();
                (body.id.as_str(), inverse_rest)
            })
            .collect();
        let mut paths = HashMap::new();
        for (body_id, occurrences) in &cad.body_occurrences {
            if let Some(&inverse_rest) = bodies.get(body_id.as_str()) {
                for path in occurrences {
                    paths.insert(path.as_slice(), (body_id, inverse_rest));
                }
            }
        }
        let bindings: Vec<_> = assembly
            .instances
            .iter()
            .map(|instance| {
                let (body_id, inverse_rest) = paths.get(instance.path.as_slice())?;
                Some(Binding {
                    body_id: (*body_id).clone(),
                    local_mesh: *inverse_rest * rebase * instance.transform,
                })
            })
            .collect();
        let bound = bindings.iter().flatten().count();
        if bound == 0 && !cad.body_occurrences.is_empty() {
            return Err("GLB occurrence IDs do not match this Onshape CAD bundle (cad/robot.ozcad/). Re-import the Onshape assembly URL.".into());
        }
        crate::desktop_journal::event(
            if bound == bindings.len() {
                "INFO"
            } else {
                "WARN"
            },
            "robot_model",
            format!(
                "Bound {bound}/{} GLB instances to Rapier bodies",
                bindings.len()
            ),
        );
        let articulation = replay_joints.map_or_else(Articulation::default, |joints| {
            let (articulation, issues) = Articulation::bind(joints, &assembly.instances);
            for issue in issues {
                crate::desktop_journal::event("WARN", "robot_model", issue);
            }
            articulation
        });
        Ok(Self::new(
            assembly,
            z_up_to_view() * rebase,
            bindings,
            articulation,
            path,
            started,
        ))
    }

    fn new(
        assembly: Assembly,
        root: Mat4,
        bindings: Vec<Option<Binding>>,
        articulation: Articulation,
        path: &Path,
        started: Instant,
    ) -> Self {
        let triangles = assembly
            .instances
            .iter()
            .map(|instance| assembly.meshes[instance.mesh].as_ref().unwrap().triangles)
            .sum();
        let model = Self {
            bounds: assembly.bounds(root),
            assembly,
            root,
            bindings,
            articulation,
            triangles,
        };
        crate::desktop_journal::event(
            "INFO",
            "robot_model",
            format!(
                "loaded {} ({triangles} displayed tris, {} GPU batches) in {}ms",
                path.display(),
                model.draw_calls(),
                started.elapsed().as_millis()
            ),
        );
        model
    }

    pub fn draw_calls(&self) -> usize {
        let mut unique_meshes = std::collections::HashSet::new();
        for instance in &self.assembly.instances {
            if self.assembly.meshes[instance.mesh]
                .as_ref()
                .is_some_and(|m| m.gpu.draw_calls() > 0)
            {
                unique_meshes.insert(instance.mesh);
            }
        }
        unique_meshes.len()
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.bounds
    }

    pub fn draw(&self, world: Mat4) {
        self.draw_sim(world, None);
    }

    pub fn draw_recorded<'a>(
        &self,
        world: Mat4,
        observations: impl Iterator<Item = JointPosition<'a>>,
    ) {
        let pose = self.articulation.pose(observations);
        if pose.is_empty() {
            self.draw(world);
            return;
        }
        GpuMesh::draw_instances(
            self.assembly
                .instances
                .iter()
                .enumerate()
                .map(|(i, instance)| {
                    let transform = world
                        * self.articulation.transform_instance(i, &pose)
                        * self.root
                        * instance.transform;
                    (
                        &self.assembly.meshes[instance.mesh].as_ref().unwrap().gpu,
                        transform,
                    )
                }),
        );
    }

    pub fn draw_sim(&self, world: Mat4, body_poses: Option<&BTreeMap<String, BodyPose>>) {
        self.draw_sim_in_frame(world, body_poses, Mat4::IDENTITY, None);
    }

    pub fn draw_sim_in_frame(
        &self,
        chassis_in_view: Mat4,
        body_poses: Option<&BTreeMap<String, BodyPose>>,
        world_to_view: Mat4,
        tint: Option<crate::render3d::Color>,
    ) {
        let body_to_view = world_to_view * z_up_to_view();
        let rest_to_view = chassis_in_view * self.root;
        GpuMesh::draw_tinted(
            self.assembly
                .instances
                .iter()
                .enumerate()
                .map(|(i, instance)| {
                    let transform = self
                        .bindings
                        .get(i)
                        .and_then(Option::as_ref)
                        .and_then(|binding| {
                            let body = body_poses?.get(&binding.body_id)?;
                            Some(
                                body_to_view
                                    * rigid_transform(body.position_m, body.rotation_xyzw)
                                    * binding.local_mesh,
                            )
                        })
                        .unwrap_or_else(|| rest_to_view * instance.transform);
                    (
                        &self.assembly.meshes[instance.mesh].as_ref().unwrap().gpu,
                        transform,
                    )
                }),
            tint,
        );
    }
}
