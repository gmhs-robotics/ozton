//! 3D Sensor simulation & real V5 Smart Battery discharge stepping:
//! - Real LiFePO4 battery discharge, sag, heating, and dead-battery cutoff
//! - 100 Hz IMU with mount transport acceleration
//! - 100 Hz high-precision Rotation sensors (reading explicit revolute joints directly; supports
//!   sharing a shaft/revolute joint with a motor simultaneously)
//! - 33 ms staggered Rapier 3D raycast Distance sensors

use std::collections::BTreeMap;

use rapier3d_f64::prelude::*;

use super::{
    PhysicsWorld,
    world::{G, PIECE},
};
use crate::spec::{SensorKind, SimRobotSpec};

#[derive(Clone, Debug, Default)]
pub(super) struct Sampling {
    pub last_imu_ms: u32,
    pub last_rot_ms: u32,
    pub dist_next_ms: BTreeMap<u8, f64>,
}

impl Sampling {
    pub fn new(robot: &SimRobotSpec) -> Self {
        let mut s = Self::default();
        let mut dist_idx = 0usize;
        for sensor in &robot.sensors {
            if matches!(sensor.kind, SensorKind::Distance) {
                s.dist_next_ms
                    .insert(sensor.port, 10.0 + (dist_idx as f64) * 8.0);
                dist_idx += 1;
            }
        }
        s
    }
}

impl PhysicsWorld {
    pub(super) fn sample_sensors(&mut self, dt: f64) {
        let now_ms = self.sim_time_s * 1000.0;
        let now_u32 = (now_ms as u32).max(1);

        // 0. Real V5 LiFePO4 battery discharge, sag, heating, and dead-battery shutdown,
        //    aggregating Brain idle draw + motor current + Smart Port sensor current.
        let fidelity = self.robot.physics.fidelity;
        let motor_a: f64 = self.motors.iter().map(|m| m.current_a).sum();
        let sensor_a = self.brain.sensor_bus_draw_a(&self.robot.sensors);
        self.battery.step_with_fidelity(
            motor_a + sensor_a,
            dt,
            fidelity.battery_simulation,
            fidelity.thermal_simulation,
        );
        self.brain.sync_power(&self.battery);
        self.battery_v = self.battery.terminal_v;
        self.battery_current_a = self.battery.current_a;
        if !self.brain.is_powered {
            return;
        }

        // 1. IMU sampled at 100 Hz.
        if now_u32 >= self.engine.sensors.last_imu_ms.saturating_add(10) {
            self.engine.sensors.last_imu_ms = now_u32;
            let imu_mount = self
                .robot
                .sensors
                .iter()
                .find(|s| matches!(s.kind, SensorKind::Imu))
                .map_or([0.0; 3], |s| s.mount_m);
            let noise_dps = if fidelity.sensor_noise {
                self.robot.physics.imu_gyro_noise_dps
            } else {
                0.0
            };
            let n_x = if noise_dps > 0.0 {
                self.rng.next_gaussian() * noise_dps
            } else {
                0.0
            };
            let n_y = if noise_dps > 0.0 {
                self.rng.next_gaussian() * noise_dps
            } else {
                0.0
            };
            let n_z = if noise_dps > 0.0 {
                self.rng.next_gaussian() * noise_dps
            } else {
                0.0
            };

            let body = &self.engine.sim.bodies[self.engine.chassis];
            let rot = body.position().rotation;
            let w_local = rot.inverse() * body.angvel();
            let a_orig = Vector::from(self.engine.accel_body);
            let alpha = Vector::from(self.engine.alpha_body);
            let r_m = Vector::from(imu_mount);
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

        // 2. High-precision Rotation sensors at 100 Hz (0.088 deg / 4096 counts/rev resolution),
        //    reading their explicitly mated revolute joint directly (compatible with a motor on the same joint).
        if now_u32 >= self.engine.sensors.last_rot_ms.saturating_add(10) {
            self.engine.sensors.last_rot_ms = now_u32;
            const CDEG_STEP: f64 = 36_000.0 / 4096.0;
            for s in &self.robot.sensors {
                let SensorKind::Rotation {
                    ref joint_id,
                    revs_per_rad,
                } = s.kind
                else {
                    continue;
                };
                let (raw_cdeg, raw_vel_cdeg_s) = self
                    .joints
                    .iter()
                    .find(|j| &j.id == joint_id)
                    .map_or((0.0, 0.0), |j| {
                        let q_pos = ((j.position * revs_per_rad * 36_000.0) / CDEG_STEP).round()
                            * CDEG_STEP;
                        (q_pos, j.velocity * revs_per_rad * 36_000.0)
                    });
                if let Some(rot) = self.sensors.rotations.get_mut(&s.port) {
                    let sign = if rot.reverse { -1.0 } else { 1.0 };
                    rot.position_cdeg = (sign * raw_cdeg + rot.offset_cdeg).round() as i32;
                    rot.velocity_cdeg_s = (sign * raw_vel_cdeg_s).round() as i32;
                    rot.timestamp_ms = now_u32;
                }
            }
        }

        // 3. Distance sensors (VL53L1X 33 ms staggered cadence) via 3D Rapier raycasts.
        let dist_noise = if fidelity.sensor_noise {
            self.robot.physics.distance_noise_m
        } else {
            0.0
        };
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

            let Some(&bh) = self
                .engine
                .links
                .get(&body_id)
                .or(Some(&self.engine.chassis))
            else {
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
    }
}
