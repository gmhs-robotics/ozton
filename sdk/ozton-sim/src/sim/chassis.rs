//! 1000 Hz 2D rigid-body drivetrain dynamics for a ~14 lb VEX V5 robot:
//! CoM-referenced inertia, 6-wheel dynamic weight transfer, Stribeck/brush tire traction,
//! foam-tile lateral scrub, and transmission efficiency/stiction.

use super::{
    config::{
        COM_FORWARD_M, COM_HEIGHT_M, COM_RIGHT_M, DRIVETRAIN_EFFICIENCY, DRIVETRAIN_STICTION_NM,
        GRAVITY, IMU_MOUNT_FORWARD_M, IMU_MOUNT_RIGHT_M, LATERAL_MOUNT_FORWARD_M,
        LEFT_DRIVE_PORTS, MU_LATERAL_CENTER, MU_LATERAL_OMNI, MU_LONG_PEAK, MU_LONG_SLIDE,
        RIGHT_DRIVE_PORTS, ROBOT_INERTIA_Z, ROBOT_MASS_KG, ROLLING_DRAG_N, TRACK_WIDTH_M,
        VISCOUS_LIN_DRAG, VISCOUS_YAW_DRAG, WHEELBASE_M, WHEEL_RADIUS_M, WHEEL_SIDE_INERTIA,
        YAW_SCRUB_TORQUE_NM,
    },
    motor::MotorState,
};

/// Smooth Stribeck / brush longitudinal traction curve (N per N of normal load).
fn longitudinal_mu(v_slip: f64) -> f64 {
    const V_PEAK: f64 = 0.055;
    let abs_s = v_slip.abs();
    if abs_s < 1e-6 {
        return 0.0;
    }
    let ratio = abs_s / V_PEAK;
    let mu_mag = if ratio <= 1.0 {
        // Smooth rise to peak traction: 2r/(1+r^2)
        MU_LONG_PEAK * (2.0 * ratio / (1.0 + ratio * ratio))
    } else {
        // Gentle Stribeck drop from peak grip to kinetic foam-tile slide
        let excess = ratio - 1.0;
        MU_LONG_SLIDE + (MU_LONG_PEAK - MU_LONG_SLIDE) * (-0.9 * excess).exp()
    };
    v_slip.signum() * mu_mag
}

#[derive(Clone, Debug)]
pub struct ChassisState {
    /// Tracking-origin world pose (field +X East, +Y North; heading 0 = North, +CCW).
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    /// Tracking-origin world velocity (m/s) and angular velocity (rad/s, CCW).
    pub vx_world: f64,
    pub vy_world: f64,
    pub omega: f64,
    /// Body-frame velocities at tracking origin (right, forward) in m/s.
    pub v_right: f64,
    pub v_fwd: f64,
    /// True body-frame inertial acceleration at tracking origin (right, forward) in m/s^2.
    pub accel_right: f64,
    pub accel_fwd: f64,
    pub alpha: f64,
    /// Filtered body accelerations for smooth pitch/roll weight transfer (m/s^2).
    load_accel_right: f64,
    load_accel_fwd: f64,
    /// Left & right wheel angular velocities (rad/s) and integrated wheel angles (rad).
    pub wheel_omega_left: f64,
    pub wheel_omega_right: f64,
    pub wheel_angle_left: f64,
    pub wheel_angle_right: f64,
    /// Lateral tracking wheel integrated travel (m).
    pub lateral_travel_m: f64,
    pub lateral_vel_mps: f64,
    /// Diagnostics: slip velocity (m/s) and hard structural collision flag (walls/goals).
    pub slip_left_mps: f64,
    pub slip_right_mps: f64,
    pub colliding: bool,
}

impl ChassisState {
    pub fn at_pose(x: f64, y: f64, heading: f64) -> Self {
        Self {
            x,
            y,
            heading,
            vx_world: 0.0,
            vy_world: 0.0,
            omega: 0.0,
            v_right: 0.0,
            v_fwd: 0.0,
            accel_right: 0.0,
            accel_fwd: 0.0,
            alpha: 0.0,
            load_accel_right: 0.0,
            load_accel_fwd: 0.0,
            wheel_omega_left: 0.0,
            wheel_omega_right: 0.0,
            wheel_angle_left: 0.0,
            wheel_angle_right: 0.0,
            lateral_travel_m: 0.0,
            lateral_vel_mps: 0.0,
            slip_left_mps: 0.0,
            slip_right_mps: 0.0,
            colliding: false,
        }
    }

    pub fn reset_pose(&mut self, x: f64, y: f64, heading: f64) {
        self.x = x;
        self.y = y;
        self.heading = heading;
        self.vx_world = 0.0;
        self.vy_world = 0.0;
        self.omega = 0.0;
        self.v_right = 0.0;
        self.v_fwd = 0.0;
        self.accel_right = 0.0;
        self.accel_fwd = 0.0;
        self.alpha = 0.0;
        self.load_accel_right = 0.0;
        self.load_accel_fwd = 0.0;
        self.wheel_omega_left = 0.0;
        self.wheel_omega_right = 0.0;
        self.slip_left_mps = 0.0;
        self.slip_right_mps = 0.0;
        self.colliding = false;
    }

    /// World position of the robot Center of Mass (m).
    pub fn com_world(&self) -> (f64, f64) {
        let (s, c) = self.heading.sin_cos();
        (
            self.x + COM_RIGHT_M * c - COM_FORWARD_M * s,
            self.y + COM_RIGHT_M * s + COM_FORWARD_M * c,
        )
    }

    /// Advance free rigid-body & drivetrain dynamics by `dt` before collision resolution.
    /// Returns pre-step `(vx_world, vy_world, omega)` for post-collision IMU acceleration.
    pub fn integrate_drive(
        &mut self,
        motors: &mut [MotorState; 21],
        battery_v: f64,
        dt: f64,
    ) -> (f64, f64, f64) {
        let prev_vel = (self.vx_world, self.vy_world, self.omega);

        let half_t = TRACK_WIDTH_M * 0.5;
        let half_l = WHEELBASE_M * 0.5;
        let total_weight = ROBOT_MASS_KG * GRAVITY;

        // 1. Sum left & right drive torques reflected through gears with mechanical efficiency.
        let mut tau_left = 0.0;
        for (port, ratio) in LEFT_DRIVE_PORTS {
            let motor_rpm = (self.wheel_omega_left / ratio) * (60.0 / core::f64::consts::TAU);
            let m_tau = motors[port - 1].compute_torque(motor_rpm, battery_v, dt);
            let eff = if m_tau * self.wheel_omega_left >= 0.0 {
                DRIVETRAIN_EFFICIENCY
            } else {
                1.0 / DRIVETRAIN_EFFICIENCY.max(0.5)
            };
            tau_left += (m_tau / ratio) * eff.min(1.0);
        }
        let mut tau_right = 0.0;
        for (port, ratio) in RIGHT_DRIVE_PORTS {
            let motor_rpm = (self.wheel_omega_right / ratio) * (60.0 / core::f64::consts::TAU);
            let m_tau = motors[port - 1].compute_torque(motor_rpm, battery_v, dt);
            let eff = if m_tau * self.wheel_omega_right >= 0.0 {
                DRIVETRAIN_EFFICIENCY
            } else {
                1.0 / DRIVETRAIN_EFFICIENCY.max(0.5)
            };
            tau_right += (m_tau / ratio) * eff.min(1.0);
        }

        // 2. Compute CoM velocity in body frame (right, forward).
        let (s, c) = self.heading.sin_cos();
        let v_orig_r = self.vx_world * c + self.vy_world * s;
        let v_orig_f = -self.vx_world * s + self.vy_world * c;
        let v_com_r = v_orig_r - self.omega * COM_FORWARD_M;
        let v_com_f = v_orig_f + self.omega * COM_RIGHT_M;

        // 3. Dynamic normal load distribution across 6 contact patches (front/center/rear x L/R).
        // Longitudinal load transfer shifts weight rearward under forward acceleration.
        let d_n_long = ((ROBOT_MASS_KG * self.load_accel_fwd * COM_HEIGHT_M) / WHEELBASE_M)
            .clamp(-0.22 * total_weight, 0.22 * total_weight);
        // Lateral load transfer shifts weight to the outside wheels during cornering.
        let d_n_lat = ((ROBOT_MASS_KG * self.load_accel_right * COM_HEIGHT_M) / TRACK_WIDTH_M)
            .clamp(-0.22 * total_weight, 0.22 * total_weight);
        // Static longitudinal bias from CoM forward offset relative to wheel center.
        let static_front_bias = (COM_FORWARD_M / WHEELBASE_M).clamp(-0.08, 0.08);

        let left_frac = (0.5 - d_n_lat / total_weight).clamp(0.18, 0.82);
        let right_frac = 1.0 - left_frac;
        let front_frac = (0.30 + static_front_bias - d_n_long / total_weight).clamp(0.10, 0.50);
        let rear_frac = (0.30 - static_front_bias + d_n_long / total_weight).clamp(0.10, 0.50);
        let center_frac = (1.0 - front_frac - rear_frac).max(0.20);
        let norm_sum = front_frac + center_frac + rear_frac;
        let f_w = front_frac / norm_sum;
        let c_w = center_frac / norm_sum;
        let r_w = rear_frac / norm_sum;

        // Wheel positions relative to tracking origin (centered near geometric center y_mid = COM_FORWARD_M)
        let y_mid = COM_FORWARD_M;
        let patches: [(f64, f64, f64, f64, bool); 6] = [
            (-half_t, y_mid + half_l, total_weight * left_frac * f_w, MU_LATERAL_OMNI, true),
            (-half_t, y_mid, total_weight * left_frac * c_w, MU_LATERAL_CENTER, true),
            (-half_t, y_mid - half_l, total_weight * left_frac * r_w, MU_LATERAL_OMNI, true),
            (half_t, y_mid + half_l, total_weight * right_frac * f_w, MU_LATERAL_OMNI, false),
            (half_t, y_mid, total_weight * right_frac * c_w, MU_LATERAL_CENTER, false),
            (half_t, y_mid - half_l, total_weight * right_frac * r_w, MU_LATERAL_OMNI, false),
        ];

        // Substep wheel spin and tire forces twice per 1 ms for smooth traction-circle stability.
        let sub_dt = dt * 0.5;
        let mut f_right_acc = 0.0;
        let mut f_fwd_acc = 0.0;
        let mut tau_com_acc = 0.0;

        for _ in 0..2 {
            let mut f_r = 0.0;
            let mut f_f = 0.0;
            let mut tau_z = 0.0;
            let mut f_tire_left = 0.0;
            let mut f_tire_right = 0.0;

            for (px, py, n_i, mu_lat, is_left) in patches {
                let rx = px - COM_RIGHT_M;
                let ry = py - COM_FORWARD_M;
                let w_wheel = if is_left {
                    self.wheel_omega_left
                } else {
                    self.wheel_omega_right
                };

                // Patch velocity relative to ground in body frame
                let v_patch_r = v_com_r - self.omega * ry;
                let v_patch_f = v_com_f + self.omega * rx;
                let v_slip_f = w_wheel * WHEEL_RADIUS_M - v_patch_f;

                let f_long_cap = (MU_LONG_PEAK * n_i).max(1e-4);
                let f_lat_cap = (mu_lat * n_i).max(1e-4);

                // Nonlinear brush/Stribeck longitudinal force & smooth foam-tile lateral scrub
                let mut fy = longitudinal_mu(v_slip_f) * n_i;
                let mut fx = -f_lat_cap * (v_patch_r / 0.10).tanh();

                // Combined elliptical friction circle
                let norm = ((fx / f_lat_cap).powi(2) + (fy / f_long_cap).powi(2)).sqrt();
                if norm > 1.0 {
                    fx /= norm;
                    fy /= norm;
                }

                f_r += fx;
                f_f += fy;
                tau_z += rx * fy - ry * fx;
                if is_left {
                    f_tire_left += fy;
                } else {
                    f_tire_right += fy;
                }
            }

            // Gearbox/shaft stiction + viscous bearing drag + reflected wheel inertia
            let b_wheel = 0.0007;
            let stiction_l = DRIVETRAIN_STICTION_NM * (self.wheel_omega_left / 1.5).tanh();
            let stiction_r = DRIVETRAIN_STICTION_NM * (self.wheel_omega_right / 1.5).tanh();
            let alpha_wl = (tau_left
                - f_tire_left * WHEEL_RADIUS_M
                - b_wheel * self.wheel_omega_left
                - stiction_l)
                / WHEEL_SIDE_INERTIA;
            let alpha_wr = (tau_right
                - f_tire_right * WHEEL_RADIUS_M
                - b_wheel * self.wheel_omega_right
                - stiction_r)
                / WHEEL_SIDE_INERTIA;

            self.wheel_omega_left = (self.wheel_omega_left + alpha_wl * sub_dt).clamp(-65.0, 65.0);
            self.wheel_omega_right = (self.wheel_omega_right + alpha_wr * sub_dt).clamp(-65.0, 65.0);
            self.wheel_angle_left += self.wheel_omega_left * sub_dt;
            self.wheel_angle_right += self.wheel_omega_right * sub_dt;

            f_right_acc += f_r * 0.5;
            f_fwd_acc += f_f * 0.5;
            tau_com_acc += tau_z * 0.5;
        }

        // Rolling resistance on foam tiles + viscous chassis & yaw scrub damping
        let speed = v_com_r.hypot(v_com_f);
        if speed > 1e-4 {
            let drag = ROLLING_DRAG_N * (speed / 0.05).min(1.0);
            f_right_acc -= drag * (v_com_r / speed);
            f_fwd_acc -= drag * (v_com_f / speed);
        }
        f_right_acc -= VISCOUS_LIN_DRAG * v_com_r;
        f_fwd_acc -= VISCOUS_LIN_DRAG * v_com_f;
        tau_com_acc -= VISCOUS_YAW_DRAG * self.omega;
        tau_com_acc -= YAW_SCRUB_TORQUE_NM * (self.omega / 0.35).tanh();

        // Track wheel slip velocity for telemetry
        let v_gnd_l = v_com_f - self.omega * half_t;
        let v_gnd_r = v_com_f + self.omega * half_t;
        self.slip_left_mps = self.wheel_omega_left * WHEEL_RADIUS_M - v_gnd_l;
        self.slip_right_mps = self.wheel_omega_right * WHEEL_RADIUS_M - v_gnd_r;

        // 4. Integrate rigid body about Center of Mass in world frame (symplectic Euler)
        let (mut com_x, mut com_y) = self.com_world();
        let mut vx_com = v_com_r * c - v_com_f * s;
        let mut vy_com = v_com_r * s + v_com_f * c;

        let ax_world = (f_right_acc * c - f_fwd_acc * s) / ROBOT_MASS_KG;
        let ay_world = (f_right_acc * s + f_fwd_acc * c) / ROBOT_MASS_KG;
        let alpha_yaw = tau_com_acc / ROBOT_INERTIA_Z;

        vx_com += ax_world * dt;
        vy_com += ay_world * dt;
        self.omega += alpha_yaw * dt;
        com_x += vx_com * dt;
        com_y += vy_com * dt;
        self.heading += self.omega * dt;

        // Convert CoM pose & velocity back to tracking origin
        let (s2, c2) = self.heading.sin_cos();
        let rx_w = COM_RIGHT_M * c2 - COM_FORWARD_M * s2;
        let ry_w = COM_RIGHT_M * s2 + COM_FORWARD_M * c2;
        self.x = com_x - rx_w;
        self.y = com_y - ry_w;
        // v_origin = v_com - omega x r_com = (vx_com + omega*ry_w, vy_com - omega*rx_w)
        self.vx_world = vx_com + self.omega * ry_w;
        self.vy_world = vy_com - self.omega * rx_w;

        prev_vel
    }

    /// Recompute body velocities, true IMU accelerations, encoders, and lateral tracking wheel
    /// after collision resolution completes for this substep.
    pub fn sync_post_collision(
        &mut self,
        motors: &mut [MotorState; 21],
        prev_vel: (f64, f64, f64),
        dt: f64,
    ) {
        let (prev_vx, prev_vy, prev_omega) = prev_vel;
        let (s2, c2) = self.heading.sin_cos();
        self.v_right = self.vx_world * c2 + self.vy_world * s2;
        self.v_fwd = -self.vx_world * s2 + self.vy_world * c2;

        let real_ax_w = (self.vx_world - prev_vx) / dt;
        let real_ay_w = (self.vy_world - prev_vy) / dt;
        // Clamp impact spike to realistic V5 IMU accelerometer range (+-8 G)
        self.accel_right = (real_ax_w * c2 + real_ay_w * s2).clamp(-60.0, 60.0);
        self.accel_fwd = (-real_ax_w * s2 + real_ay_w * c2).clamp(-60.0, 60.0);
        self.alpha = ((self.omega - prev_omega) / dt).clamp(-80.0, 80.0);

        // Low-pass filter chassis acceleration for smooth pitch/roll weight transfer (~25 ms)
        let load_alpha = (dt / 0.025).min(1.0);
        self.load_accel_right += (self.accel_right.clamp(-15.0, 15.0) - self.load_accel_right) * load_alpha;
        self.load_accel_fwd += (self.accel_fwd.clamp(-15.0, 15.0) - self.load_accel_fwd) * load_alpha;

        // Sync drivetrain motor encoders from wheel shafts
        for (port, ratio) in LEFT_DRIVE_PORTS {
            let m = &mut motors[port - 1];
            m.position_rev = (self.wheel_angle_left / ratio) / core::f64::consts::TAU;
            m.velocity_rpm = (self.wheel_omega_left / ratio) * (60.0 / core::f64::consts::TAU);
        }
        for (port, ratio) in RIGHT_DRIVE_PORTS {
            let m = &mut motors[port - 1];
            m.position_rev = (self.wheel_angle_right / ratio) / core::f64::consts::TAU;
            m.velocity_rpm = (self.wheel_omega_right / ratio) * (60.0 / core::f64::consts::TAU);
        }

        // Integrate lateral tracking wheel (mounted at yaw = -90 deg -> axis = +right)
        let v_lat_wheel = self.v_right - self.omega * LATERAL_MOUNT_FORWARD_M;
        self.lateral_vel_mps = v_lat_wheel;
        self.lateral_travel_m += v_lat_wheel * dt;
    }

    /// Body-frame specific force at the IMU mount in G's (right, forward, up).
    pub fn imu_sensor_accel_g(&self) -> (f64, f64, f64) {
        // Rigid-body transport: a_sensor = a_origin + alpha x r + omega x (omega x r)
        let ax = self.accel_right
            - self.alpha * IMU_MOUNT_FORWARD_M
            - self.omega * self.omega * IMU_MOUNT_RIGHT_M;
        let ay = self.accel_fwd
            + self.alpha * IMU_MOUNT_RIGHT_M
            - self.omega * self.omega * IMU_MOUNT_FORWARD_M;
        (ax / GRAVITY, ay / GRAVITY, 1.0)
    }
}
