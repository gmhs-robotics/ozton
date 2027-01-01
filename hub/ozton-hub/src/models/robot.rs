//! GPU-resident CAD robot with Onshape occurrence bindings to Rapier rigid bodies.
use ozton_scene::articulation::Articulation;
mod band_nets;
mod chains {
    //! Replay the same carrier and two sprocket bindings used by the physics solver.
    use std::collections::{BTreeMap, HashMap};

    use ozton_scene::cad::chain::Drive;

    use super::{rigid_transform, Assembly, BodyPose, Mat4, SimRobotSpec, Vec3};

    pub(super) struct Run {
        drive: Drive,
        wheels: [(String, Mat4); 2],
    }

    pub(super) fn bind(assembly: &Assembly, spec: &SimRobotSpec) -> HashMap<usize, Run> {
        let rest = |id: &str| {
            let body = spec.bodies.iter().find(|body| body.id == id)?;
            Some(rigid_transform(
                body.initial_pos_local_m.map(|x| x as f32),
                body.initial_quat_xyzw.map(|x| x as f32),
            ))
        };
        spec.cad
            .iter()
            .flat_map(|cad| &cad.chain_runs)
            .filter_map(|run| {
                let index = assembly
                    .instances
                    .iter()
                    .position(|i| i.path == run.occurrence)?;
                let chain_rest = rest(&run.carrier)? * run.local;
                let [a, b] = run.joints.map(|i| {
                    let id = &spec.joints.get(i)?.child_body;
                    Some((id.clone(), rest(id)?.inverse() * chain_rest))
                });
                Some((
                    index,
                    Run {
                        drive: run.drive.clone(),
                        wheels: [a?, b?],
                    },
                ))
            })
            .collect()
    }

    impl Run {
        pub(super) fn links(
            &self,
            carrier: Mat4,
            poses: &BTreeMap<String, BodyPose>,
        ) -> Option<impl Iterator<Item = Mat4> + '_> {
            let to_chain = carrier.inverse();
            let [a, b] = self.wheels.each_ref().map(|(id, rest)| {
                let pose = poses.get(id)?;
                let delta = to_chain * rigid_transform(pose.position_m, pose.rotation_xyzw) * *rest;
                Some(self.drive.rotation(delta))
            });
            let radians = a?;
            let lead = radians - b?;
            let gravity = to_chain.transform_vector3(Vec3::NEG_Z);
            if !lead.is_finite() || !gravity.is_finite() {
                return None;
            }
            Some(self.drive.loaded_transforms(radians, lead, gravity))
        }
    }
}
mod connectors {
    //! Resolve attachment owners once per loaded assembly. The GLB has occurrence IDs
    //! and cleaned part labels, whereas assembly mates store a full display path.
    use ozton_robot_model::CadConnector;

    use super::*;

    impl RobotModel {
        pub(crate) fn mount_paths(&self, spec: &SimRobotSpec) -> &HashMap<String, Vec<String>> {
            self.mounts.get_or_init(|| {
                spec.cad
                    .iter()
                    .flat_map(|cad| &cad.connectors)
                    .filter_map(|c| {
                        let path = if ozton_onshape_import::sprocket::is_measured(c) {
                            serde_json::from_str(c.owner.strip_prefix("sprocket:")?).ok()?
                        } else {
                            self.connector_path(c).map(<[String]>::to_vec).or_else(|| {
                                ozton_robot_model::components::mechanical::cable::route::support(
                                    spec, c,
                                )
                                .map(|s| s.occurrence.to_vec())
                            })?
                        };
                        Some((c.id.clone(), path))
                    })
                    .collect()
            })
        }

        fn connector_path(&self, c: &CadConnector) -> Option<&[String]> {
            let label = ozton_onshape_import::vex_catalog::part_label(&c.owner);
            let point = Vec3::from(c.position_body_m.map(|v| v as f32));
            let mut closest = None;
            for (instance, binding) in self.assembly.instances.iter().zip(&self.bindings) {
                let Some(binding) = binding.as_ref().filter(|b| b.body_id == c.body_id) else {
                    continue;
                };
                if instance.path.is_empty() {
                    continue;
                }
                if let Some((owner, _)) = c.id.rsplit_once('/') {
                    if instance
                        .path
                        .iter()
                        .map(String::as_str)
                        .eq(owner.split('/'))
                    {
                        return Some(&instance.path);
                    }
                }
                if instance.label != label {
                    continue;
                }
                // Repeated parts on one body share a label. Compare in mesh space,
                // then measure the offset in metres in the common body frame.
                let mesh = self.assembly.meshes[instance.mesh].as_ref()?;
                let local = binding.local_mesh.inverse().transform_point3(point);
                let near = binding
                    .local_mesh
                    .transform_point3(local.clamp(mesh.min, mesh.max));
                let distance = near.distance_squared(point);
                if distance.is_finite() && closest.is_none_or(|(d, _)| distance < d) {
                    closest = Some((distance, instance.path.as_slice()));
                }
            }
            closest.map(|(_, p)| p)
        }
    }
}
mod glb;
mod measurement {
    //! Convert mesh-local measurements into the occurrence's physical frame.
    use glam::{DVec3, Mat3, Mat4};
    use ozton_simulator::components::polycarbonate::MeshMeasurement;

    pub(super) fn in_frame(mut mesh: MeshMeasurement, transform: Mat4) -> MeshMeasurement {
        let linear = Mat3::from_mat4(transform).as_dmat3();
        let scale = linear.determinant().abs();
        mesh.volume_m3 *= scale;
        if scale == 0.0 || !scale.is_finite() {
            mesh.sheet = None;
        } else if let Some(sheet) = &mut mesh.sheet {
            // Transform the two parallel planes. The inverse-transpose normal's
            // length gives the reciprocal change in their perpendicular separation.
            let normal = linear.inverse().transpose() * DVec3::from(sheet.normal);
            sheet.thickness_m /= normal.length();
            sheet.normal = normal.normalize().into();
            sheet.area_m2 = mesh.volume_m3 / sheet.thickness_m;
        }
        mesh
    }
}
mod playback;
pub(crate) mod rigging;
mod rubber_bands;
mod simplify;
mod sprockets;
pub(crate) mod tags;
pub(crate) mod tree;

use std::{
    collections::{BTreeMap, HashMap},
    f32::consts::FRAC_PI_2,
    path::Path,
    time::Instant,
};

use ozton_analysis::project::CadJoint;
use ozton_log::JointPosition;
use ozton_simulator::{protocol::BodyPose, SimRobotSpec};

use self::glb::Assembly;
use super::gpu::GpuMesh;
use crate::render3d::*;

pub(crate) enum RobotGeometryHit {
    Cad(PickedPart),
    RubberBand { id: String },
}

pub struct PickedPart {
    pub detected_kind: &'static str,
    pub occurrence: Vec<String>,
    pub label: String,
    pub body_id: Option<String>,
    pub center_drivetrain_m: [f64; 3],
    pub volume_m3: f64,
    pub min_thickness_m: f64,
    pub planar_area_m2: f64,
}

pub struct RobotModel {
    assembly: Assembly,
    paper: Option<GpuMesh>,
    root: Mat4,
    rebase: Mat4,
    bounds: (Vec3, Vec3),
    bindings: Vec<Option<Binding>>,
    chains: HashMap<usize, chains::Run>,
    label_kinds: Vec<&'static str>,
    articulation: Articulation,
    pub(crate) reconstruction: ozton_scene::reconstruction::Reconstruction,
    band_nets: Vec<band_nets::Net>,
    rubber_bands: Vec<rubber_bands::Band>,
    rigging: Vec<rigging::Line>,
    motion_error: std::sync::OnceLock<()>,
    mounts: std::sync::OnceLock<HashMap<String, Vec<String>>>,
}

struct Binding {
    body_id: String,
    local_mesh: Mat4,
}

pub(crate) fn z_up_to_view() -> Mat4 {
    Mat4::from_rotation_x(-FRAC_PI_2)
}

fn rigid_transform(position_m: [f32; 3], rotation_xyzw: [f32; 4]) -> Mat4 {
    Mat4::from_rotation_translation(
        Quat::from_array(rotation_xyzw),
        Vec3::from_array(position_m),
    )
}

impl RobotModel {
    #[cfg(test)]
    pub fn load_sim(
        spec: &SimRobotSpec,
        path: &Path,
        replay_joints: Option<&BTreeMap<String, CadJoint>>,
    ) -> Result<Self, crate::HubError> {
        Self::load_reusing(spec, path, replay_joints, None)
    }

    pub(crate) fn load_reusing(
        spec: &SimRobotSpec,
        path: &Path,
        replay_joints: Option<&BTreeMap<String, CadJoint>>,
        previous: Option<&Self>,
    ) -> Result<Self, crate::HubError> {
        let started = Instant::now();
        let cad = spec
            .cad
            .as_ref()
            .ok_or("Simulation spec has no CAD alignment")?;
        let mut component_materials: BTreeMap<Vec<String>, String> = spec
            .components
            .polycarbonates
            .values()
            .filter(|poly| !poly.occurrence.is_empty())
            .map(|poly| {
                (
                    poly.occurrence.clone(),
                    poly.finish.material_id().to_owned(),
                )
            })
            .collect();
        component_materials.extend(spec.components.finishes.iter().cloned());
        let mut assembly = Assembly::load_with_materials(
            path,
            &component_materials,
            previous.map(|m| &m.assembly),
        )?;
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
            return Err("GLB occurrence IDs do not match this Onshape CAD bundle (robot.ozton). Re-import the Onshape assembly URL.".into());
        }
        crate::app::journal::event(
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
                crate::app::journal::event("WARN", "robot_model", issue);
            }
            articulation
        });
        let poses = spec.starting_poses()?;
        for (instance, binding) in assembly.instances.iter_mut().zip(&bindings) {
            let Some(binding) = binding else { continue };
            if let Some(pose) = poses.get(&binding.body_id) {
                instance.transform = rebase.inverse()
                    * rigid_transform(
                        pose.translation.to_array().map(|x| x as f32),
                        pose.rotation.to_array().map(|x| x as f32),
                    )
                    * binding.local_mesh;
            }
        }
        let mut model = Self::new(
            assembly,
            rebase,
            bindings,
            articulation,
            ozton_scene::reconstruction::Reconstruction::new(spec)?,
            path,
            started,
        );
        model.chains = chains::bind(&model.assembly, spec);
        model.rigging = rigging::Line::load(spec)?;
        let mut posed;
        let spec = if poses.is_empty() {
            spec
        } else {
            posed = spec.clone();
            for body in &mut posed.bodies {
                if let Some(p) = poses.get(&body.id) {
                    body.initial_pos_local_m = p.translation.to_array();
                    body.initial_quat_xyzw = p.rotation.to_array();
                }
            }
            &posed
        };
        model.band_nets = band_nets::Net::load(spec);
        model.rubber_bands = rubber_bands::Band::load(spec);
        Ok(model)
    }

    fn new(
        assembly: Assembly,
        rebase: Mat4,
        bindings: Vec<Option<Binding>>,
        articulation: Articulation,
        reconstruction: ozton_scene::reconstruction::Reconstruction,
        path: &Path,
        started: Instant,
    ) -> Self {
        let root = z_up_to_view() * rebase;
        let triangles: usize = assembly
            .instances
            .iter()
            .map(|instance| assembly.meshes[instance.mesh].as_ref().unwrap().triangles)
            .sum();
        let model = Self {
            paper: None,
            label_kinds: assembly
                .instances
                .iter()
                .map(|instance| {
                    let kind = crate::workspaces::robot::object::label_kind(&instance.label);
                    if instance.clear
                        && matches!(kind, "Unidentified" | "Bracket" | "Plate")
                        && assembly.meshes[instance.mesh]
                            .as_ref()
                            .is_some_and(|mesh| mesh.measurement().sheet.is_some())
                    {
                        "Clear sheet"
                    } else {
                        kind
                    }
                })
                .collect(),
            bounds: assembly.bounds(root),
            chains: HashMap::new(),
            assembly,
            root,
            rebase,
            bindings,
            articulation,
            reconstruction,
            band_nets: Vec::new(),
            rubber_bands: Vec::new(),
            rigging: Vec::new(),
            motion_error: Default::default(),
            mounts: Default::default(),
        };
        crate::app::journal::event(
            "INFO",
            "robot_model",
            format!(
                "loaded {} ({triangles} source tris, {} unique meshes) in {}ms",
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

    pub(crate) fn draw_setup(
        &self,
        world: Mat4,
        appearance: &crate::workspaces::robot::object::SetupAppearance<'_>,
    ) {
        if let Some(poses) = appearance.motion {
            self.draw_sim(world, Some(poses));
            return;
        }
        if let Some(paper) = &self.paper {
            paper.draw(world);
        }
        let rest_to_view = world * self.root;
        let highlight = Color::new(0.26, 0.78, 1.0, 0.72);
        for (instance, label_kind) in self.assembly.instances.iter().zip(&self.label_kinds) {
            let mesh = &self.assembly.meshes[instance.mesh].as_ref().unwrap().gpu;
            let kind = crate::workspaces::robot::object::kind_with_fallback(
                appearance.bundle,
                &instance.path,
                label_kind,
            );

            let tint = if let Some(focus) = appearance.focus {
                use crate::workspaces::robot::focus::ContextStyle;
                match focus.style {
                    _ if focus.relevant(&instance.path) => None,
                    ContextStyle::Show => None,
                    ContextStyle::Dim => Some(Color::new(0.56, 0.60, 0.66, 0.12)),
                    ContextStyle::Hide => continue,
                }
            } else {
                appearance
                    .occurrences
                    .iter()
                    .any(|occ| {
                        !occ.is_empty()
                            && (instance.path == *occ
                                || (kind == "Wheel" && instance.path.starts_with(occ)))
                    })
                    .then_some(highlight)
            };
            mesh.draw_tinted_single(rest_to_view * instance.transform, tint);
        }
        if !appearance.hide_saved_strings {
            for line in &self.rigging {
                line.draw(world, Mat4::IDENTITY, None);
            }
        }
        for net in &self.band_nets {
            if appearance.focus.is_some_and(|f| !f.shows_band(&net.id)) {
                continue;
            }
            let tint = appearance
                .bands
                .contains(&net.id.as_str())
                .then_some(highlight);
            net.draw(world, Mat4::IDENTITY, None, tint);
        }
        for band in &self.rubber_bands {
            if appearance.focus.is_some_and(|f| !f.shows_band(&band.id)) {
                continue;
            }
            let tint = appearance
                .bands
                .contains(&band.id.as_str())
                .then_some(highlight);
            band.draw(world, Mat4::IDENTITY, None, None, tint);
        }
    }

    /// Pick the frontmost CAD part intersected by `ray(t) = ray_origin + ray_step * t` (`0 <= t < 1`).
    pub(crate) fn pick_geometry(
        &self,
        world: Mat4,
        ray_origin: Vec3,
        ray_step: Vec3,
        focus: Option<&crate::workspaces::robot::focus::Focus>,
    ) -> Option<RobotGeometryHit> {
        let rest_to_view = world * self.root;
        let mut best: Option<(f32, usize)> = None;
        for (i, instance) in self.assembly.instances.iter().enumerate() {
            if instance.path.is_empty()
                || focus.is_some_and(|f| {
                    f.style != crate::workspaces::robot::focus::ContextStyle::Show
                        && !f.relevant(&instance.path)
                })
            {
                continue;
            }
            let Some(mesh) = self.assembly.meshes[instance.mesh].as_ref() else {
                continue;
            };
            let inst_world = rest_to_view * instance.transform;
            if inst_world.determinant().abs() < 1e-12 {
                continue;
            }
            let inv = inst_world.inverse();
            let local_origin = inv.transform_point3(ray_origin);
            let local_step = inv.transform_vector3(ray_step);
            let limit = best.map_or(1.0, |(t, _)| t);
            if let Some(t) = mesh.gpu.ray_hit(local_origin, local_step, limit) {
                best = Some((t, i));
            }
        }
        let limit = best.map_or(1.0, |(t, _)| t);
        let bands = self
            .rubber_bands
            .iter()
            .filter(|band| focus.is_none_or(|f| f.shows_band(&band.id)))
            .filter_map(|band| Some((band.ray_hit(world, ray_origin, ray_step)?, &band.id)));
        let nets = self
            .band_nets
            .iter()
            .filter(|net| focus.is_none_or(|f| f.shows_band(&net.id)))
            .filter_map(|net| Some((net.ray_hit(world, ray_origin, ray_step)?, &net.id)));
        if let Some((_, id)) = bands
            .chain(nets)
            .filter(|(t, _)| *t < limit)
            .min_by(|left, right| left.0.total_cmp(&right.0))
        {
            return Some(RobotGeometryHit::RubberBand { id: id.clone() });
        }
        let (_, idx) = best?;
        self.part_at(idx).map(RobotGeometryHit::Cad)
    }

    pub(crate) fn hierarchy(&self) -> &tree::Hierarchy {
        &self.assembly.hierarchy
    }
    pub(crate) fn cad_parts(&self) -> impl Iterator<Item = (&[String], &str, &'static str)> {
        self.assembly
            .instances
            .iter()
            .zip(&self.label_kinds)
            .map(|(instance, kind)| (instance.path.as_slice(), instance.label.as_str(), *kind))
    }

    pub(crate) fn part_at(&self, idx: usize) -> Option<PickedPart> {
        let instance = self.assembly.instances.get(idx)?;
        let mesh = self.assembly.meshes[instance.mesh].as_ref()?;
        let body_id = self
            .bindings
            .get(idx)
            .and_then(Option::as_ref)
            .map(|b| b.body_id.clone());
        let to_drive = self.rebase * instance.transform;
        let center_local = (mesh.min + mesh.max) * 0.5;
        let center_drive = to_drive.transform_point3(center_local);
        let measurement = measurement::in_frame(mesh.measurement(), to_drive);
        Some(PickedPart {
            detected_kind: self.label_kinds[idx],
            occurrence: instance.path.clone(),
            label: instance.label.clone(),
            body_id,
            center_drivetrain_m: [
                f64::from(center_drive.x),
                f64::from(center_drive.y),
                f64::from(center_drive.z),
            ],
            volume_m3: measurement.volume_m3,
            min_thickness_m: measurement.sheet.map_or(0.0, |sheet| sheet.thickness_m),
            planar_area_m2: measurement.sheet.map_or(0.0, |sheet| sheet.area_m2),
        })
    }

    fn visit_legacy<'a, 'b>(
        &'a self,
        world: Mat4,
        observations: impl Iterator<Item = JointPosition<'b>>,
        flexible: bool,
        mut rigid: impl FnMut(RigidGroup<'a>, &GpuMesh, Mat4, Mat4),
    ) {
        let Some(pose) = self.articulation.pose(observations) else {
            return self.visit_sim(world, None, Mat4::IDENTITY, None, flexible, rigid);
        };
        if let Some(paper) = &self.paper {
            rigid(RigidGroup::Rest, paper, world, Mat4::IDENTITY);
        }
        for (i, instance) in self.assembly.instances.iter().enumerate() {
            rigid(
                RigidGroup::Occurrence(i),
                &self.assembly.meshes[instance.mesh].as_ref().unwrap().gpu,
                world * self.articulation.transform_instance(i, &pose),
                self.root * instance.transform,
            );
        }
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
        self.visit_sim(
            chassis_in_view,
            body_poses,
            world_to_view,
            tint,
            true,
            |_, mesh, pose, local| mesh.draw_tinted_single(pose * local, tint),
        );
    }

    /// Rigid occurrences share one transform per body. Flexible surfaces go
    /// through the triangle recorder in both the viewport and scene export.
    pub(crate) fn visit_sim<'a>(
        &'a self,
        chassis_in_view: Mat4,
        body_poses: Option<&BTreeMap<String, BodyPose>>,
        world_to_view: Mat4,
        tint: Option<Color>,
        flexible: bool,
        mut rigid: impl FnMut(RigidGroup<'a>, &GpuMesh, Mat4, Mat4),
    ) {
        if let Some(paper) = &self.paper {
            rigid(RigidGroup::Rest, paper, chassis_in_view, Mat4::IDENTITY);
        }
        let body_to_view = world_to_view * z_up_to_view();
        for (i, instance) in self.assembly.instances.iter().enumerate() {
            let part = self.assembly.meshes[instance.mesh].as_ref().unwrap();
            let mesh = &part.gpu;
            let bound = self
                .bindings
                .get(i)
                .and_then(Option::as_ref)
                .and_then(|binding| Some((binding, body_poses?.get(&binding.body_id)?)));
            if let Some((binding, body)) = bound {
                let pose = rigid_transform(body.position_m, body.rotation_xyzw);
                if let Some(chain) = &part.chain {
                    let carrier = pose * binding.local_mesh;
                    if let Some(links) = self
                        .chains
                        .get(&i)
                        .and_then(|run| run.links(carrier, body_poses?))
                    {
                        let view = body_to_view * carrier;
                        for (index, link) in links.enumerate() {
                            rigid(
                                RigidGroup::Link(i, index),
                                &chain.link,
                                view * link,
                                Mat4::IDENTITY,
                            );
                        }
                        continue;
                    }
                }
                let body_view = body_to_view * pose;
                let mut patches = body
                    .tread_patches
                    .iter()
                    .filter(|p| p.occurrence == instance.path)
                    .peekable();
                if flexible && patches.peek().is_some() {
                    mesh.draw_compressed(body_view, binding.local_mesh, tint, patches);
                } else {
                    rigid(
                        RigidGroup::Body(&binding.body_id),
                        mesh,
                        body_view,
                        binding.local_mesh,
                    );
                }
            } else {
                rigid(
                    RigidGroup::Rest,
                    mesh,
                    chassis_in_view,
                    self.root * instance.transform,
                );
            }
        }
        if !flexible {
            return;
        }
        for net in &self.band_nets {
            net.draw(chassis_in_view, body_to_view, body_poses, tint);
        }
        for span in &self.rigging {
            span.draw(chassis_in_view, body_to_view, body_poses);
        }
        let loops = body_poses.and_then(|poses| {
            poses
                .values()
                .find(|body| !body.rubber_band_loops.is_empty())
                .map(|body| &body.rubber_band_loops)
        });
        for band in &self.rubber_bands {
            band.draw(chassis_in_view, body_to_view, body_poses, loops, tint);
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum RigidGroup<'a> {
    Rest,
    Occurrence(usize),
    Body(&'a str),
    Link(usize, usize),
}

#[cfg(test)]
mod inventory_tests {
    //! Exercise the same identities as the Robot viewport, without a GPU.
    use std::{collections::BTreeMap, path::Path};

    use ozton_simulator::RobotCadBundle;

    use super::RobotModel;
    use crate::workspaces::robot::object;

    fn inventory(directory: &Path) -> BTreeMap<&'static str, usize> {
        let bundle = RobotCadBundle::load_file(directory, None).unwrap();
        let spec = bundle.compile().unwrap();
        let model = RobotModel::load_sim(&spec, &bundle.meshes_path(), None).unwrap();
        let parts = crate::workspaces::robot::sim_config::parts::Inventory::build(&model, &bundle);
        assert_eq!(parts.total, parts.vex + parts.sheets);
        for row in &parts.rows {
            assert!(
                row.product.is_some() || row.kind == "Clear sheet",
                "{}",
                row.label
            );
        }
        let wheels: usize = parts
            .rows
            .iter()
            .filter(|r| r.kind == "Wheel")
            .map(|r| r.count)
            .sum();
        assert_eq!(wheels, bundle.constraints.wheels.len());
        let mut counts = BTreeMap::new();
        let mut unknown = Vec::new();
        for (instance, fallback) in model.assembly.instances.iter().zip(model.label_kinds) {
            let kind = object::kind_with_fallback(Some(&bundle), &instance.path, fallback);
            *counts.entry(kind).or_default() += 1;
            if kind == "Unidentified" {
                unknown.push(&instance.label);
            }
        }
        assert!(unknown.is_empty(), "{unknown:?}");
        counts
    }

    #[test]
    fn drivetrain_inventory() {
        let counts = inventory(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/drivetrain-28002a/robot.ozton"),
        );
        assert_eq!(counts["Shaft collar"], 14);
        assert_eq!(counts["Clear sheet"], 2);
    }
}
