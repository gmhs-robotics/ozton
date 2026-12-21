//! Rapier 3D rigid-body physics world facade (`PhysicsWorld`) for VEX V5 robots & fields.

mod world;
mod mechanics;
mod contacts;
mod sensors;
#[cfg(test)]
mod tests;

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::{
    field::{
        Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, FieldRegistry,
        FieldSpec, RobotScorePose, ScoreBreakdown,
    },
    motor::{MotorGearset, MotorState},
    pneumatics::PneumaticSystemState,
    protocol::{BodyPose, ScreenPlane, TruthSnapshot, WireJoint, WirePiece},
    rng::SimRng,
    spec::{PhysicsParams, SensorKind, SimRobotSpec},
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
pub struct OpticalSensorState {
    pub port: u8,
    pub hue_deg: f64,
    pub saturation: f64,
    pub brightness: f64,
    pub proximity: u32,
    pub led_pwm: i32,
    pub timestamp_ms: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GpsSensorState {
    pub port: u8,
    pub x_m: f64,
    pub y_m: f64,
    pub heading_deg: f64,
    pub status: u32,
    pub timestamp_ms: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct AdiPortState {
    pub config: u32,
    pub value: i32,
}

#[derive(Clone, Debug, Default)]
pub struct SensorSnapshot {
    pub imu: Option<ImuSensorState>,
    pub distances: BTreeMap<u8, DistanceSensorState>,
    pub rotations: BTreeMap<u8, RotationSensorState>,
    pub opticals: BTreeMap<u8, OpticalSensorState>,
    pub gps: BTreeMap<u8, GpsSensorState>,
}

/// Complete 3D physics world backed by Rapier 3D (`rapier3d-f64`).
pub struct PhysicsWorld {
    pub robot: SimRobotSpec,
    pub field_spec: FieldSpec,
    field_impl: Box<dyn CompetitionField>,
    pub sim_time_s: f64,
    pub motors: [MotorState; 21],
    pub adi: [AdiPortState; 8],
    pub pneumatics: PneumaticSystemState,
    pub sensors: SensorSnapshot,
    pub chassis: ChassisTruth,
    pub joints: Vec<JointStateSnapshot>,
    pub pieces: Vec<DynamicPieceState>,
    pub toggles: Vec<DynamicToggleState>,
    pub battery_v: f64,
    pub battery_current_a: f64,
    pub rng: SimRng,
    pub alliance: Alliance,
    engine: world::Engine,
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
        Ok(Self::from_parts(robot, field_impl, field_spec, start_pose, seed))
    }

    pub fn from_parts(
        robot: SimRobotSpec,
        field_impl: Box<dyn CompetitionField>,
        field_spec: FieldSpec,
        start_pose: (f64, f64, f64),
        seed: u64,
    ) -> Self {
        let (motors,pneumatics,sensors)=Self::devices(&robot,start_pose);
        let engine=world::Engine::new(&robot,&field_spec,start_pose);
        let battery_v = robot.physics.battery_nominal_v;
        let mut world=Self {
            engine,seed,
            robot,
            field_spec,
            field_impl,
            sim_time_s: 0.0,
            motors,
            adi: [AdiPortState::default(); 8],
            pneumatics,
            sensors,
            chassis: ChassisTruth {
                x_m: start_pose.0,
                y_m: start_pose.1,
                z_m: 0.0,
                heading_rad: start_pose.2,
                quat_xyzw: [0.0, 0.0, (start_pose.2 * 0.5).sin(), (start_pose.2 * 0.5).cos()],
                ..ChassisTruth::default()
            },
            joints: Vec::new(),
            pieces: Vec::new(),
            toggles: Vec::new(),
            battery_v,
            battery_current_a: 1.0,
            rng: SimRng::new(seed),
            alliance: Alliance::Blue,
        };
        world.initialize_state();
        world
    }

    fn devices(robot:&SimRobotSpec,start_pose:(f64,f64,f64))->([MotorState;21],PneumaticSystemState,SensorSnapshot){
        let mut motors = core::array::from_fn(|_| MotorState::new(MotorGearset::Green));
        for m in &robot.motors {
            if (1..=21).contains(&m.port) {
                let mut st = MotorState::new(m.gearset);
                st.mounted_reversed = m.reversed;
                st.reverse = m.reversed;
                st.torque_scale = robot.physics.motor_torque_scale;
                st.speed_scale = robot.physics.motor_speed_scale;
                motors[(m.port - 1) as usize] = st;
            }
        }
        let pneumatics = PneumaticSystemState::new(robot.pneumatics.clone());
        let mut sensors = SensorSnapshot::default();
        for s in &robot.sensors {
            match s.kind {
                SensorKind::Imu => {
                    sensors.imu = Some(ImuSensorState {
                        port: s.port,
                        heading_zero_rad: start_pose.2,
                        sampled_heading_rad: start_pose.2,
                        calib_until_ms: 0,
                        ready_timestamp_ms: 1,
                        pitch_rad: 0.0,
                        roll_rad: 0.0,
                        gyro_dps: [0.0; 3],
                        accel_g: [0.0, 0.0, 1.0],
                    });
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
                SensorKind::Optical => {
                    sensors.opticals.insert(
                        s.port,
                        OpticalSensorState {
                            port: s.port,
                            timestamp_ms: 1,
                            ..OpticalSensorState::default()
                        },
                    );
                }
                SensorKind::Gps => {
                    sensors.gps.insert(
                        s.port,
                        GpsSensorState {
                            port: s.port,
                            x_m: start_pose.0,
                            y_m: start_pose.1,
                            heading_deg: (-start_pose.2.to_degrees()).rem_euclid(360.0),
                            status: 1,
                            timestamp_ms: 1,
                        },
                    );
                }
                _ => {}
            }
        }
        (motors,pneumatics,sensors)
    }

    /// Advance the 3D Rapier physics world, mechanical network, contact surfaces,
    /// pneumatics, game pieces, and sensors by fixed step `dt_s` (typically 0.001 s).
    pub fn step(&mut self, dt_s: f64, disabled: bool) {
        if !dt_s.is_finite() || dt_s<=0. {return}
        if disabled {
            for m in &mut self.motors {
                m.mode = crate::motor::MotorControlMode::Off;
                m.target_voltage_mv = 0;
                m.target_velocity_rpm = 0;
            }
        }
        // 0.5 ms internal substeps keep revolute wheel joints, gear couplings, and anisotropic
        // contact manifolds unconditionally smooth and deterministic.
        let steps=(dt_s/0.0005).ceil() as usize;
        let dt=dt_s/steps as f64;
        for _ in 0..steps {
            self.pneumatics.step(dt);
            self.prepare_step();
            self.step_mechanics(dt);
            self.engine.sim.integration_parameters.dt=dt;
            self.engine.sim.step();
            self.step_contact_surfaces(dt);
            self.read_world(dt);
            self.read_joints();
            self.sample_sensors(dt);
            self.sim_time_s+=dt;
        }
    }

    pub fn set_physics_params(&mut self, params: PhysicsParams) {
        self.robot.physics = params;
        self.engine.update_mass(&self.robot);
        for m in &mut self.motors {
            m.torque_scale = params.motor_torque_scale;
            m.speed_scale = params.motor_speed_scale;
        }
    }

    pub fn reset_pose(&mut self, x_m: f64, y_m: f64, heading_rad: f64) {
        let pose=(x_m,y_m,heading_rad);
        (self.motors,self.pneumatics,self.sensors)=Self::devices(&self.robot,pose);
        self.adi=Default::default();
        self.engine=world::Engine::new(&self.robot,&self.field_spec,pose);
        self.chassis=ChassisTruth{heading_rad,..Default::default()};
        self.battery_v=self.robot.physics.battery_nominal_v;
        self.battery_current_a=1.;
        self.initialize_state();
    }

    pub fn reset_world(&mut self, start_pose: (f64, f64, f64)) {
        self.sim_time_s=0.;
        self.rng=SimRng::new(self.seed);
        self.reset_pose(start_pose.0,start_pose.1,start_pose.2);
    }

    pub fn start_imu_calibration(&mut self, now_ms: u32) {
        let h = self.chassis.heading_rad;
        if let Some(imu) = &mut self.sensors.imu {
            imu.calib_until_ms = now_ms.saturating_add(60);
            imu.heading_zero_rad = h;
            imu.sampled_heading_rad = h;
        }
    }

    pub fn zero_imu_heading(&mut self, heading_rad: f64) {
        if let Some(imu) = &mut self.sensors.imu {
            imu.heading_zero_rad = heading_rad;
            imu.sampled_heading_rad = heading_rad;
        }
    }

    pub fn set_adi_value(&mut self, port_1based: u8, value: i32) {
        if (1..=8).contains(&port_1based) {
            self.adi[(port_1based - 1) as usize].value = value;
            self.pneumatics.set_adi_solenoid(port_1based, value != 0);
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
        let (left,right,rear,front)=self.robot.footprint.tracking_bounds_m();
        let (s,c)=self.chassis.heading_rad.sin_cos();
        let (x,y)=((left+right)*0.5,(rear+front)*0.5);
        let robot_pose = RobotScorePose {
            alliance: self.alliance,
            x_m: self.chassis.x_m+c*x-s*y,
            y_m: self.chassis.y_m+s*x+c*y,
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
        self.engine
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
        let screen = self.robot.brain_screen.as_ref()?;
        let body = self
            .engine
            .sim
            .bodies
            .get(*self.engine.links.get(&screen.body_id)?)?;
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
        let lift_deg = self
            .joints
            .iter()
            .find(|j| j.id.contains("lift"))
            .map_or(0.0, |j| j.position * 3600.0);
        let pivot_deg = self
            .joints
            .iter()
            .find(|j| j.id.contains("pivot"))
            .map_or(0.0, |j| j.position.to_degrees());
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
            lift_deg,
            pivot_deg,
            z_m: self.chassis.z_m,
            pitch_rad: self.chassis.pitch_rad,
            roll_rad: self.chassis.roll_rad,
            battery_v: self.battery_v,
            battery_current_a: self.battery_current_a,
            pneumatic_psi: self.pneumatics.reservoir_pressure_psi,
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
                is_prismatic: j.is_prismatic,
            })
            .collect()
    }
}
