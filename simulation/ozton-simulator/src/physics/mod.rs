//! Rapier 3D rigid-body physics world facade (`PhysicsWorld`) for VEX V5 robots & fields.
//!
//! Use libm for transcendental functions in the solver, as Rapier does with
//! enhanced determinism. Host math libraries can round a contact impulse
//! differently and change which wheel slips on subsequent ticks.

mod articulation;
mod bounds;
mod chain_contacts;
mod contact_materials;
mod contacts;
mod fidelity;
mod flex;
mod interfaces;
mod judging;
mod mechanics;
mod observed_field;
pub use observed_field::ObservedField;
mod piece_drag;
mod posing;
pub use posing::JointPreview;
mod placement {
    //! Check the stowed rigid geometry before inserting a robot into field fixtures.
    use rapier3d_f64::{
        parry::{bounding_volume::BoundingVolume, query},
        prelude::{Pose, Rotation, Vector},
    };

    use super::{CONTACT_TOLERANCE_M, PhysicsWorld, world};
    use crate::SpecError;

    impl PhysicsWorld {
        // Use installed shapes, including the CAD hulls and roller strips. A reset
        // uses the authored joint positions, never the previous live articulation.
        pub(super) fn validate_placement(
            &self,
            scene: &world::PhysicsScene,
            (x, y, heading): (f64, f64, f64),
        ) -> Result<(), SpecError> {
            if ![x, y, heading].into_iter().all(f64::is_finite) {
                return Err(SpecError::Validation("Start pose must be finite".into()));
            }
            let origin =
                Pose::from_parts(Vector::new(x, y, 0.), Rotation::from_rotation_z(heading));
            let starts = self.robot.starting_poses()?;
            let fixtures: Vec<_> = scene
                .structures
                .iter()
                .map(|&(handle, tag)| {
                    let collider = &scene.sim.colliders[handle];
                    (tag, collider, collider.compute_aabb())
                })
                .collect();
            for link in &self.robot.bodies {
                let pose = origin
                    * starts.get(&link.id).copied().unwrap_or_else(|| {
                        world::pose(link.initial_pos_local_m, link.initial_quat_xyzw)
                    });
                let body = &self.engine.sim.bodies[self.robot_physics.links[&link.id]];
                for &handle in body.colliders() {
                    let part = &self.engine.sim.colliders[handle];
                    if part.is_sensor() || !part.is_enabled() {
                        continue;
                    }
                    let at = pose * *part.position_wrt_parent().expect("attached collider");
                    let bounds = part.shape().compute_aabb(&at);
                    for &(tag, fixed, ref area) in &fixtures {
                        if !area.intersects(&bounds) || fixed.is_sensor() || !fixed.is_enabled() {
                            continue;
                        }
                        let contact =
                            query::contact(&at, part.shape(), fixed.position(), fixed.shape(), 0.)
                                .map_err(|_| {
                                    SpecError::Validation(format!(
                                        "Cannot check start clearance for {}",
                                        link.id
                                    ))
                                })?;
                        if let Some(hit) = contact
                            && hit.dist < -CONTACT_TOLERANCE_M
                        {
                            let fixture = match tag {
                                world::WALL => "perimeter",
                                world::GOAL.. => "goal",
                                _ => "field obstacle",
                            };
                            return Err(SpecError::Validation(format!(
                                "Start pose overlaps a {fixture} by {:.2} mm at {}. Move the robot clear before starting.",
                                -hit.dist * 1000.,
                                link.id
                            )));
                        }
                    }
                }
            }
            Ok(())
        }
    }
}
mod preload;
mod robot;
mod robot_joints;
mod rubber_bands;
mod sensors;
mod settling {
    //! Motor-disabled mechanism preview using the production physics world.
    use rapier3d_f64::prelude::{RigidBodyType, Vector};

    use super::PhysicsWorld;
    use crate::{SimRobotSpec, SimulationError, components::mechanical::cable::route::connector};

    impl PhysicsWorld {
        /// Preview passive motion with the chassis clamped and all motor commands off.
        pub fn settle_start(
            robot: SimRobotSpec,
            ticks: u32,
        ) -> Result<crate::components::ComponentProfiles, SimulationError> {
            let mut world = Self::clamped(robot)?;
            for _ in 0..ticks {
                world.step(super::PHYSICS_TICK.as_secs_f64(), true);
            }
            world.finish_step();
            world.capture_start()
        }

        pub fn clamped(robot: SimRobotSpec) -> Result<Self, SimulationError> {
            let mut world =
                Self::new(robot, "empty", (0., 0., 0.), 1).map_err(|e| e.to_string())?;
            let chassis = world.robot_physics.chassis;
            world.engine.sim.bodies[chassis].set_body_type(RigidBodyType::Fixed, true);
            Ok(world)
        }

        pub(super) fn capture_start(
            &self,
        ) -> Result<crate::components::ComponentProfiles, SimulationError> {
            let mut result = self.robot.components.clone();
            self.read_coordinates(&mut result)?;
            for (id, installed) in &self.robot_physics.cables {
                let cable = result
                    .cables
                    .get_mut(id)
                    .ok_or_else(|| format!("missing cable {id}"))?;
                if installed.state.unresolved {
                    return Err(format!("Cannot resolve string {id} at this pose.").into());
                }
                installed
                    .save_contacts_at(&self.engine.sim.bodies, cable)
                    .map_err(|e| format!("{id}: {e}"))?;
            }
            Ok(result)
        }

        /// Read generalized coordinates without copying or editing component definitions.
        pub fn read_coordinates(
            &self,
            result: &mut crate::components::ComponentProfiles,
        ) -> Result<(), SimulationError> {
            let profiles = &self.robot.components;
            for b in &self.robot.bodies {
                if b.is_chassis
                    || self.robot.joints.iter().any(|j| j.child_body == b.id)
                    || profiles.slides.values().any(|s| {
                        connector(&self.robot, &s.carriage).is_ok_and(|c| c.body_id == b.id)
                    })
                {
                    continue;
                }
                let p = self.engine.sim.bodies[self.robot_physics.links[&b.id]].position();
                result.start_free_bodies.insert(
                    b.id.clone(),
                    crate::components::FreeBodyPose {
                        position_m: p.translation.to_array(),
                        rotation_xyzw: p.rotation.to_array(),
                    },
                );
            }
            for (joint, state) in self.robot.joints.iter().zip(&self.joints) {
                let crate::JointKind::Revolute { limits_rad, .. } = joint.kind;
                let angle = limits_rad.map_or(state.position, |[a, b]| state.position.clamp(a, b));
                result.start_joints_rad.insert(joint.id.clone(), angle);
            }
            for id in profiles.slides.keys() {
                result
                    .start_slides_m
                    .insert(id.clone(), self.slide_coordinate(id)?);
            }
            Ok(())
        }

        pub(super) fn slide_coordinate(&self, id: &str) -> Result<f64, SimulationError> {
            let [a, b] = self.robot.slide_limits(id)?;
            let slide = &self.robot.components.slides[id];
            let at = |s: &str| -> Result<Vector, SimulationError> {
                let c = connector(&self.robot, s)?;
                Ok(self.engine.sim.bodies[self.robot_physics.links[&c.body_id]]
                    .position()
                    .transform_point(c.position_body_m.into()))
            };
            let start = at(&slide.lower)?;
            let travel =
                (at(&slide.carriage)? - start).dot((at(&slide.upper)? - start).normalize());
            Ok((a + travel).clamp(a, b))
        }
    }
}
mod state;
mod step;
pub(crate) mod world;
use std::collections::BTreeMap;

pub(crate) use ozton_rigid_body::{CONTACT_TOLERANCE_M, GRAVITY};
pub use ozton_robot_model::components::sensors::state::{
    DistanceSensorState, ImuSensorState, RotationSensorState, SensorSnapshot,
};
use serde::{Deserialize, Serialize};
pub use step::PHYSICS_TICK;

use crate::{
    components::{BatteryComponent, BrainComponent},
    field::{
        Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldRegistry,
        FieldSpec, RobotScorePose, ScoreRecord,
    },
    motor::{MotorGearset, MotorState},
    protocol::{BodyPose, ScreenPlane, TruthSnapshot, WireJoint, WirePiece},
    rng::SimRng,
    spec::{SimFidelity, SimRobotSpec},
};

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct ChassisTruth {
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub heading_rad: f64,
    pub pitch_rad: f64,
    pub roll_rad: f64,
    pub quat_xyzw: [f64; 4],
    pub vx_world_mps: f64,
    pub vy_world_mps: f64,
    pub vz_world_mps: f64,
    pub v_right_mps: f64,
    pub v_fwd_mps: f64,
    pub omega_radps: f64,
    pub slip_left_mps: f64,
    pub slip_right_mps: f64,
    pub colliding: bool,
    pub touching_perimeter: bool,
}

pub use crate::components::sensors::state::JointStateSnapshot;

#[derive(Clone, Copy, Debug, Default)]
pub struct AdiPortState {
    pub config: u32,
    pub value: i32,
}

/// Complete 3D physics world backed by Rapier 3D (`rapier3d-f64`).
pub struct PhysicsWorld {
    pub robot: SimRobotSpec,
    pub field_spec: FieldSpec,
    preload: Option<crate::GamePieceSpec>,
    field_impl: Box<dyn CompetitionField>,
    pub sim_time_s: f64,
    pub motors: [MotorState; 21],
    pub adi: [AdiPortState; 8],
    pub brain: BrainComponent,
    pub battery: BatteryComponent,
    pub sensors: SensorSnapshot,
    pub chassis: ChassisTruth,
    pub joints: Vec<JointStateSnapshot>,
    pub pieces: Vec<DynamicPieceState>,
    pub toggles: Vec<DynamicToggleState>,
    pub rng: SimRng,
    pub alliance: Alliance,
    judging: judging::Judging,
    engine: world::PhysicsScene,
    hulls: ozton_rigid_body::HullCache,
    robot_physics: robot::RobotPhysics,
    seed: u64,
}

impl PhysicsWorld {
    pub fn new(
        robot: SimRobotSpec,
        field_id_or_path: &str,
        start_pose: (f64, f64, f64),
        seed: u64,
    ) -> Result<Self, crate::SpecError> {
        Self::new_with_preload(robot, field_id_or_path, start_pose, seed, None)
    }

    pub fn new_with_preload(
        robot: SimRobotSpec,
        field_id_or_path: &str,
        start_pose: (f64, f64, f64),
        seed: u64,
        preload: Option<&crate::spec::PreloadSpec>,
    ) -> Result<Self, crate::SpecError> {
        let mut hulls = ozton_rigid_body::HullCache::default();
        robot.validate_with_hulls(&mut hulls)?;
        let (field_impl, field_spec) = FieldRegistry::resolve(field_id_or_path)?;
        let piece = preload
            .map(|p| preload::resolve(field_impl.as_ref(), p))
            .transpose()?;
        let world = Self::assemble(
            hulls, robot, field_impl, field_spec, start_pose, seed, piece,
        )?;
        world.validate_placement(&world.engine, start_pose)?;
        world.validate_preload(&world.engine, start_pose, true)?;
        Ok(world)
    }

    /// Assemble a previously validated robot with an already resolved field.
    /// Use [Self::new] for untrusted models to receive geometry validation errors.
    pub fn from_parts(
        robot: SimRobotSpec,
        field_impl: Box<dyn CompetitionField>,
        field_spec: FieldSpec,
        start_pose: (f64, f64, f64),
        seed: u64,
    ) -> Result<Self, crate::SpecError> {
        Self::assemble(
            Default::default(),
            robot,
            field_impl,
            field_spec,
            start_pose,
            seed,
            None,
        )
    }
    fn assemble(
        mut hulls: ozton_rigid_body::HullCache,
        robot: SimRobotSpec,
        field_impl: Box<dyn CompetitionField>,
        mut field_spec: FieldSpec,
        start_pose: (f64, f64, f64),
        seed: u64,
        preload: Option<crate::GamePieceSpec>,
    ) -> Result<Self, crate::SpecError> {
        let motors = Self::motors(&robot);
        let parts = field_impl.components();
        if let Some(c) = parts {
            c.place(&mut field_spec, seed);
        }
        let mut engine = world::PhysicsScene::new(&field_spec, parts);
        #[cfg(feature = "parallel-physics")]
        engine.sim.configure_thread_pool(1).map_err(|error| {
            crate::SpecError::Validation(format!("Cannot start physics worker: {error}"))
        })?;
        let robot_physics =
            robot::RobotPhysics::insert(&mut engine.sim, &robot, start_pose, &mut hulls)?;
        let battery = BatteryComponent::from_spec(robot.battery.as_ref());
        let brain = BrainComponent::from_spec(robot.brain.as_ref(), &battery);
        let mut world = Self {
            judging: Default::default(),
            preload,
            alliance: field_impl.default_alliance(field_spec.mode),
            engine,
            hulls,
            robot_physics,
            seed,
            robot,
            field_spec,
            field_impl,
            sim_time_s: 0.0,
            motors,
            adi: [AdiPortState::default(); 8],
            brain,
            battery,
            sensors: SensorSnapshot::default(),
            chassis: ChassisTruth {
                x_m: start_pose.0,
                y_m: start_pose.1,
                z_m: 0.0,
                heading_rad: start_pose.2,
                quat_xyzw: [
                    0.0,
                    0.0,
                    libm::sin(start_pose.2 * 0.5),
                    libm::cos(start_pose.2 * 0.5),
                ],
                ..ChassisTruth::default()
            },
            joints: Vec::new(),
            pieces: Vec::new(),
            toggles: Vec::new(),
            rng: SimRng::new(seed),
        };
        world.initialize_state();
        Ok(world)
    }

    #[cfg(feature = "parallel-physics")]
    pub(crate) fn configure_physics_threads(&mut self, count: usize) -> std::io::Result<()> {
        self.engine
            .sim
            .configure_thread_pool(count)
            .map_err(std::io::Error::other)
    }

    fn motors(robot: &SimRobotSpec) -> [MotorState; 21] {
        let mut motors = core::array::from_fn(|_| MotorState::new(MotorGearset::Green));
        for m in &robot.motors {
            if (1..=21).contains(&m.port) {
                let mut st = MotorState::new(m.gearset);
                st.set_mount_reversed(m.reversed);
                st.reverse = m.firmware_reversed;
                st.configure(
                    robot
                        .components
                        .motors
                        .get(&m.id)
                        .copied()
                        .unwrap_or_default(),
                    &robot.physics,
                );
                motors[(m.port - 1) as usize] = st;
            }
        }
        motors
    }

    /// Apply an external world-frame impulse `(Fx*dt, Fy*dt, Fz*dt)` (N*s) to the robot chassis CoM
    /// (e.g. for testing lateral pushing on omniwheel rollers or robot-robot contact forces).
    pub fn apply_chassis_impulse_world(&mut self, impulse_ns: [f64; 3]) {
        self.finish_step();
        self.engine.contacts_initialized = false;
        self.engine.sim.bodies[self.robot_physics.chassis].apply_impulse(impulse_ns.into(), true);
        self.robot_physics.project(&mut self.engine.sim);
    }

    pub fn set_fidelity(&mut self, fidelity: SimFidelity) {
        self.finish_step();
        self.robot.physics.fidelity = fidelity;
        self.apply_solver_settings();
        if !fidelity.thermal_simulation {
            self.cool_motors();
        }
        if !fidelity.battery_simulation {
            self.recharge_battery();
        }
    }

    /// Instantly recharge the V5 battery to 100% SoC and re-power the Brain bus.
    pub fn recharge_battery(&mut self) {
        self.battery.recharge();
        self.brain.sync_power(&self.battery);
    }

    /// Reset all simulated motor temperatures back to ambient.
    pub fn cool_motors(&mut self) {
        for m in &mut self.motors {
            m.cool_down();
        }
    }

    /// Respawn the robot without rewinding play, inventory or the simulation clock.
    pub fn reset_pose(
        &mut self,
        x_m: f64,
        y_m: f64,
        heading_rad: f64,
    ) -> Result<(), crate::SpecError> {
        self.validate_placement(&self.engine, (x_m, y_m, heading_rad))?;
        self.finish_step();
        if self.engine.grab.as_ref().is_some_and(|grab| {
            self.robot_physics
                .links
                .values()
                .any(|body| *body == grab.body)
        }) {
            self.drag_piece(crate::protocol::PieceDrag::End);
        }
        for (_, band) in &self.robot_physics.rubber_bands {
            self.engine.sim.remove_soft_body(band.handle());
        }
        for &handle in self.robot_physics.links.values() {
            self.engine.sim.remove_body(handle);
        }
        self.spawn_robot((x_m, y_m, heading_rad))?;
        self.initialize_robot();
        self.refresh_judging_robot();
        Ok(())
    }

    fn spawn_robot(&mut self, pose: (f64, f64, f64)) -> Result<(), crate::SpecError> {
        self.motors = Self::motors(&self.robot);
        self.sensors = SensorSnapshot::default();
        self.adi = Default::default();
        self.battery = BatteryComponent::from_spec(self.robot.battery.as_ref());
        self.brain = BrainComponent::from_spec(self.robot.brain.as_ref(), &self.battery);
        self.robot_physics =
            robot::RobotPhysics::insert(&mut self.engine.sim, &self.robot, pose, &mut self.hulls)?;
        self.chassis = ChassisTruth {
            heading_rad: pose.2,
            ..Default::default()
        };
        Ok(())
    }

    pub fn reset_world(&mut self, start_pose: (f64, f64, f64)) -> Result<(), crate::SpecError> {
        let next = world::PhysicsScene::new(&self.field_spec, self.field_impl.components());
        #[cfg(feature = "parallel-physics")]
        let next = {
            let mut next = next;
            next.sim.set_thread_pool(self.engine.sim.thread_pool());
            next
        };
        self.validate_placement(&next, start_pose)?;
        self.validate_preload(&next, start_pose, false)?;
        self.sim_time_s = 0.0;
        self.rng = SimRng::new(self.seed);
        self.engine = next;
        self.spawn_robot(start_pose)?;
        self.initialize_state();
        Ok(())
    }

    pub fn start_imu_calibration(&mut self, port: u8, now_ms: u32) {
        let h = self.chassis.heading_rad;
        let duration = self.robot_physics.sensors.zero(Some(port), h, true);
        if let Some(imu) = self.sensors.imus.get_mut(&port) {
            imu.calib_until_ms = now_ms.saturating_add(duration);
            imu.heading_zero_rad = h;
            imu.sampled_heading_rad = h;
        }
    }

    pub fn zero_imu_heading(&mut self, heading_rad: f64) {
        self.robot_physics.sensors.zero(None, heading_rad, false);
        for imu in self.sensors.imus.values_mut() {
            imu.heading_zero_rad = heading_rad;
            imu.sampled_heading_rad = heading_rad;
        }
    }

    pub fn set_adi_value(&mut self, port_1based: u8, value: i32) {
        if (1..=8).contains(&port_1based) {
            self.adi[(port_1based - 1) as usize].value = value;
        }
    }

    pub fn set_rotation_reverse(&mut self, port_1based: u8, reverse: bool) {
        if let Some(rot) = self.sensors.rotations.get_mut(&port_1based) {
            rot.reverse = reverse;
        }
    }

    pub fn body_poses(&self) -> BTreeMap<&str, BodyPose> {
        self.robot_physics
            .links
            .iter()
            .map(|(id, handle)| {
                let pose = self.engine.sim.bodies[*handle].position();
                (
                    id.as_str(),
                    BodyPose {
                        cable_segments: if *handle == self.robot_physics.chassis {
                            self.robot_physics
                                .cables
                                .iter()
                                .map(|(id, line)| {
                                    (id.clone(), line.segments(&self.engine.sim.bodies))
                                })
                                .collect()
                        } else {
                            BTreeMap::new()
                        },
                        tread_patches: self.robot_physics.flex.patches(&self.engine.sim, *handle),
                        rubber_band_loops: if *handle == self.robot_physics.chassis {
                            self.robot_physics
                                .rubber_bands
                                .iter()
                                .map(|(id, band)| {
                                    let soft = self
                                        .engine
                                        .sim
                                        .soft_bodies
                                        .get(band.handle())
                                        .expect("installed band");
                                    (
                                        id.clone(),
                                        soft.particle_positions()
                                            .map(|p| p.to_array().map(|x| x as f32))
                                            .collect(),
                                    )
                                })
                                .collect()
                        } else {
                            BTreeMap::new()
                        },
                        position_m: pose.translation.to_array().map(|x| x as f32),
                        rotation_xyzw: pose.rotation.to_array().map(|x| x as f32),
                    },
                )
            })
            .collect()
    }

    fn screen_plane(&self) -> Option<ScreenPlane> {
        let screen = self.robot.brain_screen()?;
        let body = self
            .engine
            .sim
            .bodies
            .get(*self.robot_physics.links.get(&screen.body_id)?)?;
        let pose = body.position();
        let center = pose.transform_point(screen.center_m.into());
        let right =
            pose.rotation * rapier3d_f64::math::Vector::from(screen.right_axis) * screen.width_m;
        let down =
            pose.rotation * rapier3d_f64::math::Vector::from(screen.down_axis) * screen.height_m;
        Some(ScreenPlane {
            center: [center.x as f32, center.y as f32, center.z as f32],
            right: right.to_array().map(|v| v as f32),
            down: down.to_array().map(|v| v as f32),
        })
    }

    pub fn truth_snapshot(&self, time_us: u64) -> TruthSnapshot {
        TruthSnapshot {
            time_us,
            x_m: self.chassis.x_m,
            y_m: self.chassis.y_m,
            heading_rad: self.chassis.heading_rad,
            vx_mps: self.chassis.v_right_mps,
            vy_mps: self.chassis.v_fwd_mps,
            omega_radps: self.chassis.omega_radps,
            slip_left_mps: self.chassis.slip_left_mps,
            slip_right_mps: self.chassis.slip_right_mps,
            colliding: self.chassis.colliding,
            competition: self.competition(),
            z_m: self.chassis.z_m,
            pitch_rad: self.chassis.pitch_rad,
            roll_rad: self.chassis.roll_rad,
            screen_plane: self.screen_plane(),
        }
    }

    pub fn wire_pieces(&self) -> Vec<WirePiece> {
        self.pieces
            .iter()
            .map(|p| WirePiece {
                kind_code: p.kind.wire_code(),
                variant: p.variant,
                active: p.active,
                moved: p.moved,
                x_m: p.pos_m[0] as f32,
                y_m: p.pos_m[1] as f32,
                z_m: p.pos_m[2] as f32,
                quat_mq: [
                    p.quat_xyzw[0] as f32,
                    p.quat_xyzw[2] as f32,
                    -p.quat_xyzw[1] as f32,
                    p.quat_xyzw[3] as f32,
                ],
            })
            .collect()
    }

    pub fn cable_states(
        &self,
    ) -> BTreeMap<String, crate::components::mechanical::cable::CableState> {
        self.robot_physics
            .cables
            .iter()
            .map(|(id, cable)| (id.clone(), cable.state.clone()))
            .collect()
    }

    pub fn wire_joints(&self) -> Vec<WireJoint> {
        self.joints
            .iter()
            .map(|j| WireJoint {
                id: j.id.clone(),
                position: j.position,
                velocity: j.velocity,
                is_prismatic: false,
            })
            .collect()
    }
}

#[cfg(test)]
mod setup_tests;
