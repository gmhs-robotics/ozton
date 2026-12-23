//! Rapier 3D rigid-body physics world facade (`PhysicsWorld`) for VEX V5 robots & fields.

mod contacts;
mod mechanics;
mod robot;
mod robot_joints;
mod rubber_bands;
mod sensors;
#[cfg(test)]
mod tests;
pub(crate) mod world;
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
pub(crate) use world::pose;

use crate::{
    components::{BatteryComponent, BrainComponent},
    field::{
        Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldRegistry,
        FieldSpec, RobotScorePose, ScoreBreakdown,
    },
    motor::{MotorGearset, MotorState},
    protocol::{BodyPose, MotorStats, ScreenPlane, TruthSnapshot, WireJoint, WirePiece},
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
pub struct DistanceSensorState {
    pub port: u8,
    pub distance_mm: u32,
    pub confidence: u32,
    pub object_size: i32,
    pub status: u32,
    pub timestamp_ms: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ImuSensorState {
    pub port: u8,
    pub heading_zero_rad: f64,
    pub sampled_heading_rad: f64,
    pub calib_until_ms: u32,
    pub ready_timestamp_ms: u32,
    pub pitch_rad: f64,
    pub roll_rad: f64,
    pub gyro_dps: [f64; 3],
    pub accel_g: [f64; 3],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RotationSensorState {
    pub port: u8,
    pub position_cdeg: i32,
    pub velocity_cdeg_s: i32,
    pub offset_cdeg: f64,
    pub reverse: bool,
    pub timestamp_ms: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AdiPortState {
    pub config: u32,
    pub value: i32,
}

#[derive(Clone, Debug, Default)]
pub struct SensorSnapshot {
    pub encoders: BTreeMap<u8, crate::motor::encoder::EncoderSample>,
    pub imus: BTreeMap<u8, ImuSensorState>,
    pub distances: BTreeMap<u8, DistanceSensorState>,
    pub rotations: BTreeMap<u8, RotationSensorState>,
}

/// Complete 3D physics world backed by Rapier 3D (`rapier3d-f64`).
pub struct PhysicsWorld {
    pub robot: SimRobotSpec,
    pub field_spec: FieldSpec,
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
    pub battery_v: f64,
    pub battery_current_a: f64,
    pub rng: SimRng,
    pub alliance: Alliance,
    engine: world::PhysicsScene,
    robot_physics: robot::RobotPhysics,
    seed: u64,
}

impl PhysicsWorld {
    pub fn new(
        robot: SimRobotSpec,
        field_id_or_path: &str,
        start_pose: (f64, f64, f64),
        seed: u64,
    ) -> Result<Self, String> {
        robot.validate().map_err(|e| e.to_string())?;
        let (field_impl, field_spec) = FieldRegistry::resolve(field_id_or_path)?;
        Ok(Self::from_parts(
            robot, field_impl, field_spec, start_pose, seed,
        ))
    }

    pub fn from_parts(
        robot: SimRobotSpec,
        field_impl: Box<dyn CompetitionField>,
        mut field_spec: FieldSpec,
        start_pose: (f64, f64, f64),
        seed: u64,
    ) -> Self {
        let (motors, sensors) = Self::devices(&robot, start_pose);
        let parts = field_impl.components();
        if let Some(c) = parts {
            c.place(&mut field_spec, seed);
        }
        let mut engine = world::PhysicsScene::new(&field_spec, parts);
        let robot_physics = robot::RobotPhysics::insert(&mut engine.sim, &robot, start_pose);
        let battery = BatteryComponent::from_spec(robot.battery.as_ref());
        let brain = BrainComponent::from_spec(robot.brain.as_ref(), &battery);
        let battery_v = battery.terminal_v;
        let battery_current_a = battery.current_a;
        let mut world = Self {
            engine,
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
                    (start_pose.2 * 0.5).sin(),
                    (start_pose.2 * 0.5).cos(),
                ],
                ..ChassisTruth::default()
            },
            joints: Vec::new(),
            pieces: Vec::new(),
            toggles: Vec::new(),
            battery_v,
            battery_current_a,
            rng: SimRng::new(seed),
            alliance: Alliance::Blue,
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
                st.mounted_reversed = m.reversed;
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
                            reverse: s.reversed,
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
        self.engine.sim.bodies[self.robot_physics.chassis].apply_impulse(impulse_ns.into(), true);
    }

    /// Advance the 3D Rapier physics world, explicit gear network, anisotropic wheel contacts,
    /// real V5 battery discharge, and sensors by fixed step `dt_s`.
    pub fn step(&mut self, dt_s: f64, disabled: bool) {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return;
        }
        self.brain.sync_power(&self.battery);
        if disabled || !self.brain.is_powered {
            for m in &mut self.motors {
                m.mode = crate::motor::MotorControlMode::Off;
                m.target_voltage_mv = 0;
                m.target_velocity_rpm = 0;
            }
        }
        let steps = (dt_s / 0.0005).ceil() as usize;
        let dt = dt_s / steps as f64;
        for _ in 0..steps {
            self.step_mechanics(dt);
            self.robot_physics
                .step_rubber_bands(&mut self.engine.sim.bodies, dt);
            self.engine.step(dt);
            self.step_contact_surfaces(dt);
            self.read_chassis();
            self.read_field();
            self.read_joints();
            self.step_power(dt);
            self.sim_time_s += dt;
            self.sample_sensors(dt);
        }
    }

    pub fn set_physics_params(&mut self, params: PhysicsParams) {
        self.robot.physics = params;
        self.robot_physics
            .update_mass(&mut self.engine.sim, &self.robot);
        for m in &mut self.motors {
            m.calibrate(&params);
            if !params.fidelity.thermal_simulation {
                m.cool_down();
            }
        }
        if !params.fidelity.battery_simulation {
            self.battery.recharge();
            self.brain.sync_power(&self.battery);
            self.battery_v = self.battery.terminal_v;
            self.battery_current_a = self.battery.current_a;
        }
    }

    pub fn set_fidelity(&mut self, fidelity: SimFidelity) {
        self.robot.physics.fidelity = fidelity;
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
        self.battery_v = self.battery.terminal_v;
        self.battery_current_a = self.battery.current_a;
    }

    /// Reset all simulated motor temperatures back to ambient.
    pub fn cool_motors(&mut self) {
        for m in &mut self.motors {
            m.cool_down();
        }
    }

    /// Snapshot live telemetry for every configured robot motor.
    pub fn motor_stats(&self) -> Vec<MotorStats> {
        let mut stats: Vec<_> = self
            .robot
            .motors
            .iter()
            .filter(|m| (1..=21).contains(&m.port))
            .map(|spec| {
                let st = &self.motors[usize::from(spec.port - 1)];
                let power_w =
                    (st.torque_nm * st.velocity_rpm * core::f64::consts::TAU / 60.0).abs();
                MotorStats {
                    port: spec.port,
                    name: spec.name.clone(),
                    temperature_c: st.temperature_c,
                    thermal_level: st.thermal_level(),
                    current_a: st.current_a,
                    voltage_v: st.applied_voltage_v,
                    velocity_rpm: st.velocity_rpm,
                    power_w,
                    over_temp: st.over_temp_flag(),
                    current_limited: st.current_limit_flag(),
                }
            })
            .collect();
        stats.sort_unstable_by_key(|m| m.port);
        stats
    }

    pub fn reset_pose(&mut self, x_m: f64, y_m: f64, heading_rad: f64) {
        let pose = (x_m, y_m, heading_rad);
        (self.motors, self.sensors) = Self::devices(&self.robot, pose);
        self.adi = Default::default();
        self.battery = BatteryComponent::from_spec(self.robot.battery.as_ref());
        self.brain = BrainComponent::from_spec(self.robot.brain.as_ref(), &self.battery);
        self.battery_v = self.battery.terminal_v;
        self.battery_current_a = self.battery.current_a;
        self.engine = world::PhysicsScene::new(&self.field_spec, self.field_impl.components());
        self.robot_physics = robot::RobotPhysics::insert(&mut self.engine.sim, &self.robot, pose);
        self.chassis = ChassisTruth {
            heading_rad,
            ..Default::default()
        };
        self.initialize_state();
    }

    pub fn reset_world(&mut self, start_pose: (f64, f64, f64)) {
        self.sim_time_s = 0.0;
        self.rng = SimRng::new(self.seed);
        self.reset_pose(start_pose.0, start_pose.1, start_pose.2);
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

    pub fn set_rotation_position_cdeg(&mut self, port_1based: u8, cdeg: i32) {
        if let Some(rot) = self.sensors.rotations.get_mut(&port_1based) {
            let delta = f64::from(cdeg) - f64::from(rot.position_cdeg);
            rot.offset_cdeg += delta;
            rot.position_cdeg = cdeg;
        }
    }

    pub fn set_rotation_reverse(&mut self, port_1based: u8, reverse: bool) {
        if let Some(rot) = self.sensors.rotations.get_mut(&port_1based) {
            rot.reverse = reverse;
        }
    }

    pub fn evaluate_score(&self, auton_phase: bool) -> ScoreBreakdown {
        let (left, right, rear, front) = self.robot.footprint.tracking_bounds_m();
        let (s, c) = self.chassis.heading_rad.sin_cos();
        let (x, y) = ((left + right) * 0.5, (rear + front) * 0.5);
        let robot_pose = RobotScorePose {
            alliance: self.alliance,
            x_m: self.chassis.x_m + c * x - s * y,
            y_m: self.chassis.y_m + s * x + c * y,
            heading_rad: self.chassis.heading_rad,
            footprint_half_extents_m: [
                self.robot.footprint.width_m() * 0.5,
                self.robot.footprint.length_m() * 0.5,
            ],
            touching_perimeter: self.chassis.touching_perimeter,
        };
        self.field_impl.evaluate_score(
            &self.field_spec,
            &self.pieces,
            &self.toggles,
            &[robot_pose],
            auton_phase,
        )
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

    pub fn truth_snapshot(&self, time_us: u64, comp_status: u32) -> TruthSnapshot {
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
            comp_status,
            lift_deg: 0.0,
            pivot_deg: 0.0,
            z_m: self.chassis.z_m,
            pitch_rad: self.chassis.pitch_rad,
            roll_rad: self.chassis.roll_rad,
            battery_v: self.battery_v,
            battery_current_a: self.battery_current_a,
            battery_capacity_pct: self.battery.capacity_pct(),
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
