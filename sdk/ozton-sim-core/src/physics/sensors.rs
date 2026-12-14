//! 3D Sensor simulation: 100 Hz synced IMU with mount transport acceleration,
//! 33 ms staggered Rapier 3D Distance raycasts, 100 Hz Rotation sensors, 20 ms Optical & GPS,
//! and realistic battery voltage sag.

use core::f64::consts::{PI, TAU};
use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{
    world::{G, PIECE},
    PhysicsWorld,
};
use crate::{
    field::{GamePieceKind, PinHalfColor},
    spec::{RotationTarget, SensorKind, SimRobotSpec},
};

#[derive(Clone, Debug, Default)]
pub(super) struct Sampling {
    pub last_imu_ms: u32,
    pub last_rot_ms: u32,
    pub last_opt_ms: u32,
    pub last_gps_ms: u32,
    pub dist_next_ms: BTreeMap<u8, f64>,
    pub tracking_travel_m: BTreeMap<u8, f64>,
}

impl Sampling {
    pub fn new(robot: &SimRobotSpec) -> Self {
        let mut s = Self::default();
        let mut dist_idx = 0usize;
        for sensor in &robot.sensors {
            match sensor.kind {
                SensorKind::Distance => {
                    // Hardware VL53L1X staggered ~33 ms cadence
                    s.dist_next_ms
                        .insert(sensor.port, 10.0 + (dist_idx as f64) * 8.0);
                    dist_idx += 1;
                }
                SensorKind::Rotation { .. } => {
                    s.tracking_travel_m.insert(sensor.port, 0.0);
                }
                _ => {}
            }
        }
        s
    }
}

impl PhysicsWorld {
    pub(super) fn sample_sensors(&mut self, dt: f64) {
        let now_ms = self.sim_time_s * 1000.0;
        let now_u32 = (now_ms as u32).max(1);

        // 0. Battery sag from real total motor current draw.
        let total_a: f64 = 1.0 + self.motors.iter().map(|m| m.current_a).sum::<f64>();
        self.battery_current_a = total_a;
        let nom = self.robot.physics.battery_nominal_v;
        let r_int = self.robot.physics.battery_internal_r_ohm;
        self.battery_v = (nom - total_a * r_int).clamp(10.5, 13.0);

        // Continuously integrate tracking wheels at 1000 Hz so 100 Hz reads have zero drift.
        for s in &self.robot.sensors {
            if let SensorKind::Rotation {
                target: RotationTarget::TrackingWheel { axis_xy, .. },
            } = s.kind
            {
                let d_len = axis_xy[0].hypot(axis_xy[1]).max(1e-9);
                let ux = axis_xy[0] / d_len;
                let uy = axis_xy[1] / d_len;
                // Velocity at tracking wheel mount in chassis frame:
                // v_r = v_orig_r - omega * mount_f, v_f = v_orig_f + omega * mount_r
                let vr = self.chassis.v_right_mps - self.chassis.omega_radps * s.mount_m[1];
                let vf = self.chassis.v_fwd_mps + self.chassis.omega_radps * s.mount_m[0];
                let v_along = vr * ux + vf * uy;
                if let Some(travel) = self.engine.sensors.tracking_travel_m.get_mut(&s.port) {
                    *travel += v_along * dt;
                }
            }
        }

        // A built-in limit switch closes toward the nearer joint endpoint.
        // Unbounded joints use the increasing direction. Reversed inverts the signal.
        for sensor in &self.robot.sensors {
            let (0, Some(port @ 1..=8), SensorKind::AdiLimit {
                joint_id: Some(id), trigger_position,
            }) = (sensor.port, sensor.adi_port, &sensor.kind) else {
                continue;
            };
            let Some(index) = self.robot.joints.iter().position(|j| &j.id == id) else {
                continue;
            };
            let limits = match self.robot.joints[index].kind {
                crate::JointKind::Revolute { limits_rad, .. } => limits_rad,
                crate::JointKind::Prismatic { limits_m, .. } => limits_m,
                crate::JointKind::Cylindrical { linear_limits_m, .. } => linear_limits_m,
                _ => None,
            };
            let low = limits.is_some_and(|[lo, hi]| *trigger_position < (lo + hi) * 0.5);
            let pos = self.joints[index].position;
            let pressed = if low { pos <= *trigger_position } else { pos >= *trigger_position };
            self.adi[usize::from(port - 1)].value = i32::from(pressed ^ sensor.reversed);
        }

        // 1. IMU sampled at 100 Hz (heading, attitude, gyro, and transport accel on same tick!).
        if now_u32 >= self.engine.sensors.last_imu_ms.saturating_add(10) {
            self.engine.sensors.last_imu_ms = now_u32;
            let imu_mount = self
                .robot
                .sensors
                .iter()
                .find(|s| matches!(s.kind, SensorKind::Imu))
                .map_or([0.0; 3], |s| s.mount_m);
            let noise_dps = self.robot.physics.imu_gyro_noise_dps;
            let n_x = if noise_dps > 0.0 { self.rng.next_gaussian() * noise_dps } else { 0.0 };
            let n_y = if noise_dps > 0.0 { self.rng.next_gaussian() * noise_dps } else { 0.0 };
            let n_z = if noise_dps > 0.0 { self.rng.next_gaussian() * noise_dps } else { 0.0 };

            let body = &self.engine.sim.bodies[self.engine.chassis];
            let rot = body.position().rotation;
            let w_local = rot.inverse() * body.angvel();
            let a_orig = Vector::from(self.engine.accel_body);
            let alpha = Vector::from(self.engine.alpha_body);
            let r_m = Vector::from(imu_mount);
            // Specific force at IMU mount: a_sensor = a_origin + alpha x r + w x (w x r) + g_local
            let g_local = rot.inverse() * Vector::new(0.0, 0.0, G);
            let a_sensor = a_orig + alpha.cross(r_m) + w_local.cross(w_local.cross(r_m)) + g_local;

            if let Some(imu) = &mut self.sensors.imu {
                imu.ready_timestamp_ms = now_u32;
                imu.sampled_heading_rad = self.chassis.heading_rad;
                imu.pitch_rad = self.chassis.pitch_rad;
                imu.roll_rad = self.chassis.roll_rad;
                imu.gyro_dps = [
                    w_local.x.to_degrees() + n_x,
                    w_local.y.to_degrees() + n_y,
                    w_local.z.to_degrees() + n_z,
                ];
                imu.accel_g = [a_sensor.x / G, a_sensor.y / G, a_sensor.z / G];
            }
        }

        // 2. Rotation sensors at 100 Hz.
        if now_u32 >= self.engine.sensors.last_rot_ms.saturating_add(10) {
            self.engine.sensors.last_rot_ms = now_u32;
            for s in &self.robot.sensors {
                let SensorKind::Rotation { ref target } = s.kind else {
                    continue;
                };
                let (raw_cdeg, raw_vel_cdeg_s) = match target {
                    RotationTarget::TrackingWheel {
                        axis_xy,
                        wheel_diameter_m,
                    } => {
                        let circ = (PI * wheel_diameter_m).max(1e-6);
                        let travel = self
                            .engine
                            .sensors
                            .tracking_travel_m
                            .get(&s.port)
                            .copied()
                            .unwrap_or(0.0);
                        let d_len = axis_xy[0].hypot(axis_xy[1]).max(1e-9);
                        let vr = self.chassis.v_right_mps - self.chassis.omega_radps * s.mount_m[1];
                        let vf = self.chassis.v_fwd_mps + self.chassis.omega_radps * s.mount_m[0];
                        let v_along = (vr * axis_xy[0] + vf * axis_xy[1]) / d_len;
                        ((travel / circ) * 36000.0, (v_along / circ) * 36000.0)
                    }
                    RotationTarget::Joint {
                        joint_id,
                        revs_per_unit,
                    } => {
                        if let Some(j) = self.joints.iter().find(|j| &j.id == joint_id) {
                            (j.position * revs_per_unit * 36000.0, j.velocity * revs_per_unit * 36000.0)
                        } else {
                            (0.0, 0.0)
                        }
                    }
                    RotationTarget::MotorPort { motor_port, ratio } => {
                        if (1..=21).contains(motor_port) {
                            let m = &self.motors[(*motor_port - 1) as usize];
                            (
                                m.shaft_position_rev() * ratio * 36000.0,
                                (m.shaft_velocity_rpm() / 60.0) * ratio * 36000.0,
                            )
                        } else {
                            (0.0, 0.0)
                        }
                    }
                    RotationTarget::WheelGroup { group, ratio } => {
                        if let Some(sh) = self.engine.drive.groups.get(group) {
                            (
                                (sh.angle_rad / TAU) * ratio * 36000.0,
                                (sh.omega_radps / TAU) * ratio * 36000.0,
                            )
                        } else {
                            (0.0, 0.0)
                        }
                    }
                };
                if let Some(rot) = self.sensors.rotations.get_mut(&s.port) {
                    let sign = if rot.reverse { -1.0 } else { 1.0 };
                    rot.position_cdeg = (sign * raw_cdeg + rot.offset_cdeg).round() as i32;
                    rot.velocity_cdeg_s = (sign * raw_vel_cdeg_s).round() as i32;
                    rot.timestamp_ms = now_u32;
                }
            }
        }

        // 3. Distance sensors (VL53L1X 33 ms staggered cadence) using real 3D Rapier raycasts!
        let dist_noise = self.robot.physics.distance_noise_m;
        let distance_sensors: Vec<(u8, String, [f64; 3], [f64; 3])> = self
            .robot
            .sensors
            .iter()
            .filter(|s| matches!(s.kind, SensorKind::Distance))
            .map(|s| (s.port, s.body_id.clone(), s.mount_m, s.mount_rpy_rad))
            .collect();

        for (port, body_id, mount_m, rpy) in distance_sensors {
            let next_ms = self
                .engine
                .sensors
                .dist_next_ms
                .get(&port)
                .copied()
                .unwrap_or(0.0);
            if now_ms < next_ms {
                continue;
            }
            self.engine.sensors.dist_next_ms.insert(port, now_ms + 33.0);

            let Some(&bh) = self.engine.links.get(&body_id).or(Some(&self.engine.chassis)) else {
                continue;
            };
            let body_pose = *self.engine.sim.bodies[bh].position();
            let origin = body_pose.transform_point(Vector::from(mount_m));
            // Beam points along +Y in mount frame (yaw=0 -> forward, +yaw -> CCW left).
            let mount_rot = Rotation::from_rotation_z(rpy[2])
                * Rotation::from_rotation_y(rpy[1])
                * Rotation::from_rotation_x(rpy[0]);
            let dir = (body_pose.rotation * (mount_rot * Vector::Y)).normalize_or(Vector::Y);

            let ray = Ray::new(origin, dir);
            let filter = QueryFilter::default().groups(InteractionGroups::new(
                Group::ALL,
                !Group::GROUP_1,
                InteractionTestMode::And,
            ));

            let hit = self
                .engine
                .sim
                .cast_ray_and_get_normal(&ray, 2.05, false, filter);

            let noise = if dist_noise > 0.0 {
                self.rng.next_gaussian() * dist_noise
            } else {
                0.0
            };

            if let Some(out) = self.sensors.distances.get_mut(&port) {
                out.timestamp_ms = now_u32;
                if let Some((col_h, hit_info)) = hit {
                    let dist_m = hit_info.time_of_impact + noise;
                    if (0.02..=2.0).contains(&dist_m) {
                        let cos_inc = (-dir.dot(hit_info.normal)).abs().clamp(0.0, 1.0);
                        let is_piece = self
                            .engine
                            .sim
                            .colliders
                            .get(col_h)
                            .is_some_and(|c| c.user_data >= PIECE);
                        let range_factor = ((dist_m - 0.5) / 1.5).clamp(0.0, 1.0);
                        let conf = (63.0 - 16.0 * range_factor - 12.0 * (1.0 - cos_inc))
                            .round()
                            .clamp(32.0, 63.0) as u32;
                        out.distance_mm = (dist_m * 1000.0).round().clamp(20.0, 2000.0) as u32;
                        out.confidence = conf;
                        out.object_size = if is_piece { 75 } else { 140 };
                        out.status = 0x86;
                    } else {
                        out.distance_mm = 9999;
                        out.confidence = 0;
                        out.object_size = -1;
                        out.status = 0x82;
                    }
                } else {
                    out.distance_mm = 9999;
                    out.confidence = 0;
                    out.object_size = -1;
                    out.status = 0x82;
                }
            }
        }

        // 4. Optical sensors (20 ms cadence) detecting nearby game piece color & proximity.
        if now_u32 >= self.engine.sensors.last_opt_ms.saturating_add(20) {
            self.engine.sensors.last_opt_ms = now_u32;
            let opt_sensors: Vec<(u8, String, [f64; 3], [f64; 3])> = self
                .robot
                .sensors
                .iter()
                .filter(|s| matches!(s.kind, SensorKind::Optical))
                .map(|s| (s.port, s.body_id.clone(), s.mount_m, s.mount_rpy_rad))
                .collect();
            for (port, body_id, mount_m, rpy) in opt_sensors {
                let Some(&bh) = self.engine.links.get(&body_id).or(Some(&self.engine.chassis)) else {
                    continue;
                };
                let body_pose = *self.engine.sim.bodies[bh].position();
                let origin = body_pose.transform_point(Vector::from(mount_m));
                let mount_rot = Rotation::from_rotation_z(rpy[2])
                    * Rotation::from_rotation_y(rpy[1])
                    * Rotation::from_rotation_x(rpy[0]);
                let dir = (body_pose.rotation * (mount_rot * Vector::Y)).normalize_or(Vector::Y);
                let ray = Ray::new(origin, dir);
                let filter = QueryFilter::default().groups(InteractionGroups::new(
                    Group::ALL,
                    !Group::GROUP_1,
                    InteractionTestMode::And,
                ));
                let hit = self.engine.sim.cast_ray(&ray, 0.20, false, filter);
                if let Some(opt) = self.sensors.opticals.get_mut(&port) {
                    opt.timestamp_ms = now_u32;
                    if let Some((ch, toi)) = hit {
                        let prox = ((1.0 - (toi / 0.20).clamp(0.0, 1.0)) * 255.0).round() as u32;
                        opt.proximity = prox;
                        let ud = self
                            .engine
                            .sim
                            .colliders
                            .get(ch)
                            .map_or(0, |c| c.user_data);
                        if ud >= PIECE && ((ud - PIECE) as usize) < self.pieces.len() {
                            let p = &self.pieces[(ud - PIECE) as usize];
                            let (h, s, b) = piece_hsv(p);
                            opt.hue_deg = h;
                            opt.saturation = s;
                            opt.brightness = b;
                        } else {
                            opt.hue_deg = 0.0;
                            opt.saturation = 0.0;
                            opt.brightness = 0.35;
                        }
                    } else {
                        opt.proximity = 0;
                        opt.hue_deg = 0.0;
                        opt.saturation = 0.0;
                        opt.brightness = 0.05;
                    }
                }
            }
        }

        // 5. GPS sensors (20 ms cadence).
        if now_u32 >= self.engine.sensors.last_gps_ms.saturating_add(20) {
            self.engine.sensors.last_gps_ms = now_u32;
            let (s, c) = self.chassis.heading_rad.sin_cos();
            for sensor in &self.robot.sensors {
                if !matches!(sensor.kind, SensorKind::Gps) {
                    continue;
                }
                if let Some(gps) = self.sensors.gps.get_mut(&sensor.port) {
                    let [mr, mf, _] = sensor.mount_m;
                    gps.x_m = self.chassis.x_m + mr * c - mf * s;
                    gps.y_m = self.chassis.y_m + mr * s + mf * c;
                    gps.heading_deg =
                        (-(self.chassis.heading_rad + sensor.mount_rpy_rad[2]).to_degrees())
                            .rem_euclid(360.0);
                    gps.status = 1;
                    gps.timestamp_ms = now_u32;
                }
            }
        }

    }
}

fn piece_hsv(p: &crate::field::DynamicPieceState) -> (f64, f64, f64) {
    match p.kind {
        GamePieceKind::Pin => match p.pin_halves.map(|h| h[0]) {
            Some(PinHalfColor::Red) => (4.0, 0.92, 0.85),
            Some(PinHalfColor::Blue) => (215.0, 0.90, 0.85),
            Some(PinHalfColor::Yellow) => (54.0, 0.92, 0.92),
            None => (54.0, 0.5, 0.5),
        },
        GamePieceKind::Cup => (0.0, 0.05, 0.55),
        GamePieceKind::Custom(_) => (120.0, 0.5, 0.6),
    }
}
