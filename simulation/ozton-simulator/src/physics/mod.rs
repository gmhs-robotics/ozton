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
mod piece_drag;
mod posing;
pub use posing::JointPreview;
mod placement;
mod preload;
mod robot;
mod robot_joints;
mod rubber_bands;
mod sensors;
mod settling;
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
    spec::{PhysicsParams, SensorKind, SimFidelity, SimRobotSpec},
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

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct JointStateSnapshot {
    pub id: String,
    pub position: f64,
    pub velocity: f64,
    pub is_prismatic: bool,
}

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
        );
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
    ) -> Self {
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
    ) -> Self {
        let (motors, sensors) = Self::devices(&robot, start_pose);
        let parts = field_impl.components();
        if let Some(c) = parts {
            c.place(&mut field_spec, seed);
        }
        let mut engine = world::PhysicsScene::new(&field_spec, parts);
        let robot_physics =
            robot::RobotPhysics::insert(&mut engine.sim, &robot, start_pose, &mut hulls);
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
            sensors,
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
        world
    }

    fn devices(
        robot: &SimRobotSpec,
        start_pose: (f64, f64, f64),
    ) -> ([MotorState; 21], SensorSnapshot) {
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
        let mut sensors = SensorSnapshot::default();
        for s in &robot.sensors {
            match s.kind {
                SensorKind::Imu => {
                    sensors.imus.insert(
                        s.port,
                        ImuSensorState {
                            port: s.port,
                            heading_zero_rad: start_pose.2,
                            sampled_heading_rad: start_pose.2,
                            calib_until_ms: 0,
                            ready_timestamp_ms: 1,
                            pitch_rad: 0.0,
                            roll_rad: 0.0,
                            gyro_dps: [0.0; 3],
                            accel_g: [0.0, 0.0, 1.0],
                        },
                    );
                }
                SensorKind::Distance => {
                    sensors.distances.insert(
                        s.port,
                        DistanceSensorState {
                            port: s.port,
                            distance_mm: 9999,
                            confidence: 0,
                            object_size: -1,
                            status: 0x82,
                            timestamp_ms: 1,
                        },
                    );
                }
                SensorKind::Rotation { .. } => {
                    sensors.rotations.insert(
                        s.port,
                        RotationSensorState {
                            port: s.port,
                            timestamp_ms: 1,
                            ..RotationSensorState::default()
                        },
                    );
                }
                SensorKind::Radio => {}
            }
        }
        (motors, sensors)
    }

    /// Apply an external world-frame impulse `(Fx*dt, Fy*dt, Fz*dt)` (N*s) to the robot chassis CoM
    /// (e.g. for testing lateral pushing on omniwheel rollers or robot-robot contact forces).
    pub fn apply_chassis_impulse_world(&mut self, impulse_ns: [f64; 3]) {
        self.finish_step();
        self.engine.contacts_initialized = false;
        self.engine.sim.bodies[self.robot_physics.chassis].apply_impulse(impulse_ns.into(), true);
    }

    pub fn set_physics_params(&mut self, params: PhysicsParams) {
        self.finish_step();
        self.robot.physics = params;
        self.robot_physics
            .update_mass(&mut self.engine.sim, &self.robot);
        self.sync_mechanical_encoders();
        for m in &mut self.motors {
            m.calibrate(&params);
            if !params.fidelity.thermal_simulation {
                m.cool_down();
            }
        }
        self.apply_solver_settings();
        if !params.fidelity.battery_simulation {
            self.recharge_battery();
        }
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
        for band in self.robot_physics.rubber_bands.values() {
            self.engine.sim.remove_soft_body(band.handle());
        }
        for &handle in self.robot_physics.links.values() {
            self.engine.sim.remove_body(handle);
        }
        self.spawn_robot((x_m, y_m, heading_rad));
        self.initialize_robot();
        self.refresh_judging_robot();
        Ok(())
    }

    fn spawn_robot(&mut self, pose: (f64, f64, f64)) {
        (self.motors, self.sensors) = Self::devices(&self.robot, pose);
        self.adi = Default::default();
        self.battery = BatteryComponent::from_spec(self.robot.battery.as_ref());
        self.brain = BrainComponent::from_spec(self.robot.brain.as_ref(), &self.battery);
        self.robot_physics =
            robot::RobotPhysics::insert(&mut self.engine.sim, &self.robot, pose, &mut self.hulls);
        self.chassis = ChassisTruth {
            heading_rad: pose.2,
            ..Default::default()
        };
    }

    pub fn reset_world(&mut self, start_pose: (f64, f64, f64)) -> Result<(), crate::SpecError> {
        let next = world::PhysicsScene::new(&self.field_spec, self.field_impl.components());
        self.validate_placement(&next, start_pose)?;
        self.validate_preload(&next, start_pose, false)?;
        self.sim_time_s = 0.0;
        self.rng = SimRng::new(self.seed);
        self.engine = next;
        self.spawn_robot(start_pose);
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
