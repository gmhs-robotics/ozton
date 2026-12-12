//! Rigid-body dynamics for Override's pins and cups:
//! true mass, rotational inertia, gravity, tipping mechanics, anisotropic rolling/sliding
//! foam-tile friction, and nested cup-pin coupling/dislodging.

use core::f64::consts::FRAC_PI_2;

use super::{
    config::GRAVITY,
    pieces_layout::{INITIAL_CUPS, INITIAL_PINS},
};

// Physical dimensions derived from official Override CAD (`pin.glb`, `cup.glb`, `field.glb`).
pub const CUP_RADIUS_M: f64 = 0.0398;
pub const CUP_HALF_HEIGHT_M: f64 = 0.0825;
pub const CUP_MASS_KG: f64 = 0.115;

pub const PIN_RADIUS_M: f64 = 0.0390;
pub const PIN_HALF_LEN_M: f64 = 0.0775;
pub const PIN_MASS_KG: f64 = 0.085;
pub const NESTED_PIN_Z_OFFSET_M: f64 = 0.085;

const MU_SLIDE_FOAM: f64 = 0.42;
const MU_ROLL_FOAM: f64 = 0.048;
const YAW_FRICTION_DAMP: f64 = 2.8;
const ROLL_VISCOUS_DAMP: f64 = 0.35;
const FLOOR_RESTITUTION: f64 = 0.18;
const SLEEP_LIN_EPS: f64 = 0.004;
const SLEEP_ANG_EPS: f64 = 0.03;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PieceKind {
    Pin = 0,
    Cup = 1,
}

#[derive(Clone, Debug)]
pub struct PieceBody {
    pub kind: PieceKind,
    pub variant: u8,
    pub active: bool,
    pub static_body: bool,
    /// Center-of-mass pose in Field coordinates (+X East, +Y North, +Z Up).
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// Linear velocity in m/s.
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    /// Heading yaw around world +Z (rad, 0 = North, +CCW).
    /// When tilted, the piece's local +Y axis tilts toward `(-sin(yaw), cos(yaw))`.
    pub yaw: f64,
    pub omega_z: f64,
    /// Tilt from vertical +Z (0 = upright, PI/2 = lying flat on floor).
    pub tilt: f64,
    pub omega_tilt: f64,
    /// Axial roll spin around the piece's own symmetry axis (rad).
    pub roll: f64,
    pub omega_roll: f64,
    /// Physical inertia & cylinder/capsule dimensions.
    pub mass: f64,
    pub radius: f64,
    pub half_len: f64,
    /// If `Some(cup_idx)`, this pin is currently nested upright inside that cup.
    pub nested_in: Option<usize>,
    /// Starting position for diagnostic displacement tracking.
    pub init_x: f64,
    pub init_y: f64,
}

impl PieceBody {
    fn new_pin(x: f64, y: f64, z: f64, yaw: f64, lying: bool, variant: u8, static_body: bool) -> Self {
        Self {
            kind: PieceKind::Pin,
            variant,
            active: true,
            static_body,
            x,
            y,
            z,
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
            yaw,
            omega_z: 0.0,
            tilt: if lying { FRAC_PI_2 } else { 0.0 },
            omega_tilt: 0.0,
            roll: 0.0,
            omega_roll: 0.0,
            mass: PIN_MASS_KG,
            radius: PIN_RADIUS_M,
            half_len: PIN_HALF_LEN_M,
            nested_in: None,
            init_x: x,
            init_y: y,
        }
    }

    fn new_cup(x: f64, y: f64, yaw: f64, variant: u8) -> Self {
        Self {
            kind: PieceKind::Cup,
            variant,
            active: true,
            static_body: false,
            x,
            y,
            z: CUP_HALF_HEIGHT_M,
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
            yaw,
            omega_z: 0.0,
            tilt: 0.0,
            omega_tilt: 0.0,
            roll: 0.0,
            omega_roll: 0.0,
            mass: CUP_MASS_KG,
            radius: CUP_RADIUS_M,
            half_len: CUP_HALF_HEIGHT_M,
            nested_in: None,
            init_x: x,
            init_y: y,
        }
    }

    /// True if the piece is dynamic (free to move under forces and collisions).
    pub fn is_dynamic(&self) -> bool {
        self.active && !self.static_body && self.nested_in.is_none()
    }

    /// True if the piece currently has zero linear/angular/tipping motion on the floor.
    pub fn is_at_rest(&self) -> bool {
        self.vx == 0.0
            && self.vy == 0.0
            && self.vz == 0.0
            && self.omega_z == 0.0
            && self.omega_tilt == 0.0
            && self.omega_roll == 0.0
    }

    /// Inverse mass (0 for static/inactive bodies).
    pub fn inv_mass(&self) -> f64 {
        if self.is_dynamic() {
            1.0 / self.mass
        } else {
            0.0
        }
    }

    /// Current yaw moment of inertia about world +Z (interpolated between upright and lying).
    pub fn inertia_z(&self) -> f64 {
        let i_upright = 0.65 * self.mass * self.radius * self.radius;
        let len = 2.0 * self.half_len;
        let i_lying = self.mass * (len * len / 12.0 + self.radius * self.radius * 0.25);
        let s2 = self.tilt.sin().powi(2);
        i_upright * (1.0 - s2) + i_lying * s2
    }

    pub fn inv_inertia_z(&self) -> f64 {
        if self.is_dynamic() {
            1.0 / self.inertia_z().max(1e-6)
        } else {
            0.0
        }
    }

    /// Tipping moment of inertia about horizontal transverse axis through CoM.
    pub fn inertia_tip(&self) -> f64 {
        let len = 2.0 * self.half_len;
        self.mass * (len * len / 12.0 + self.radius * self.radius * 0.25)
    }

    /// Axial rolling moment of inertia about the cylinder's longitudinal symmetry axis.
    pub fn inertia_roll(&self) -> f64 {
        0.65 * self.mass * self.radius * self.radius
    }

    /// Unit longitudinal axis in Field XY when tilted: `(-sin(yaw), cos(yaw))`.
    pub fn axis_xy(&self) -> (f64, f64) {
        let (s, c) = self.yaw.sin_cos();
        (-s, c)
    }

    /// Projected 2D capsule segment half-length in the XY plane (0 when upright = circle).
    pub fn capsule_half_seg(&self) -> f64 {
        (self.half_len - self.radius).max(0.0) * self.tilt.sin().abs()
    }

    /// Endpoints `(A, B)` of the 2D collision capsule spine in Field XY.
    pub fn capsule_endpoints(&self) -> ((f64, f64), (f64, f64)) {
        let hs = self.capsule_half_seg();
        if hs <= 1e-6 {
            return ((self.x, self.y), (self.x, self.y));
        }
        let (ux, uy) = self.axis_xy();
        (
            (self.x - ux * hs, self.y - uy * hs),
            (self.x + ux * hs, self.y + uy * hs),
        )
    }

    /// Bounding radius in XY for fast broadphase rejection.
    pub fn bound_radius_xy(&self) -> f64 {
        self.capsule_half_seg() + self.radius
    }

    /// Minimum center-of-mass Z height supported by the floor at current tilt.
    pub fn floor_support_z(&self) -> f64 {
        self.half_len * self.tilt.cos().abs() + self.radius * self.tilt.sin().abs()
    }

    /// Live vertical extent `(z_min, z_max)` for 3D collision & distance sensor height filtering.
    pub fn z_bounds(&self) -> (f64, f64) {
        let half_z = self.floor_support_z();
        ((self.z - half_z).max(0.0), self.z + half_z)
    }

    /// Orientation quaternion `[qx, qy, qz, qw]` in Macroquad space (`R_y(yaw) * R_x(-tilt) * R_y(roll)`).
    pub fn quat_mq(&self) -> [f32; 4] {
        let (sy, cy) = (self.yaw * 0.5).sin_cos();
        let (st, ct) = (-self.tilt * 0.5).sin_cos();
        let (sr, cr) = (self.roll * 0.5).sin_cos();

        // q1 = q_y(yaw) * q_x(-tilt)
        let x1 = cy * st;
        let y1 = sy * ct;
        let z1 = -sy * st;
        let w1 = cy * ct;

        // q = q1 * q_y(roll)
        let qx = x1 * cr - z1 * sr;
        let qy = w1 * sr + y1 * cr;
        let qz = z1 * cr + x1 * sr;
        let qw = w1 * cr - y1 * sr;
        [qx as f32, qy as f32, qz as f32, qw as f32]
    }

    /// Apply a horizontal tipping kick when an upright piece is struck along `(nx, ny)`
    /// with normal impulse magnitude `jn` at contact height `h_hit`.
    pub fn apply_tipping_impulse(&mut self, nx: f64, ny: f64, jn: f64, h_hit: f64) {
        if !self.is_dynamic() || self.tilt > 1.35 || jn <= 0.0 {
            return;
        }
        // Align tipping direction along impact push direction `(nx, ny)` when nearly upright.
        // Remember axis_xy = (-sin(yaw), cos(yaw)) => yaw = atan2(-nx, ny).
        if self.tilt < 0.15 {
            self.yaw = (-nx).atan2(ny);
        }
        // Net overturning angular impulse about CoM from hit height + base floor friction reaction.
        let lever_top = (h_hit - self.z).max(0.0);
        let floor_grip_j = (MU_SLIDE_FOAM * self.mass * GRAVITY * 0.012).min(0.65 * jn);
        let angular_impulse = jn * lever_top + floor_grip_j * self.half_len;
        let i_edge = self.inertia_tip() + self.mass * (self.half_len * self.half_len + self.radius * self.radius);
        // Require impact torque to overcome static stability margin before tilting significantly.
        let d_omega = angular_impulse / i_edge;
        if d_omega > 0.35 || self.tilt > 0.04 {
            self.omega_tilt += d_omega;
        }
    }

    /// Displacement from initial starting position (m).
    pub fn displacement_m(&self) -> f64 {
        (self.x - self.init_x).hypot(self.y - self.init_y)
    }
}

pub struct PieceWorld {
    pub bodies: Vec<PieceBody>,
}

impl PieceWorld {
    pub fn new(include_goal_pins: bool) -> Self {
        let mut bodies = Vec::with_capacity(INITIAL_CUPS.len() + INITIAL_PINS.len() + 16);

        // 1. Spawn the 36 cups first so nested pin indices stay stable.
        let mut nested_spawns = Vec::new();
        for (cup_idx, c) in INITIAL_CUPS.iter().enumerate() {
            bodies.push(PieceBody::new_cup(c.x_m, c.y_m, c.yaw, c.variant));
            if let Some(pin_var) = c.nested_pin_variant {
                nested_spawns.push((cup_idx, c.x_m, c.y_m, c.yaw, pin_var));
            }
        }

        // 2. Spawn the 16 pins nested upright inside their starting cups.
        for (cup_idx, cx, cy, cyaw, pin_var) in nested_spawns {
            let mut pin = PieceBody::new_pin(
                cx,
                cy,
                CUP_HALF_HEIGHT_M + NESTED_PIN_Z_OFFSET_M,
                cyaw,
                false,
                pin_var,
                false,
            );
            pin.nested_in = Some(cup_idx);
            bodies.push(pin);
        }

        // 3. Spawn the 16 lying floor pins and 5 goal pins.
        for p in &INITIAL_PINS {
            let z = if p.goal {
                if p.x_m.abs() < 1e-4 && p.y_m.abs() < 1e-4 {
                    0.2227
                } else {
                    0.1465
                }
            } else {
                PIN_RADIUS_M
            };
            let mut pin = PieceBody::new_pin(p.x_m, p.y_m, z, p.yaw, p.lying, p.variant, p.goal);
            if p.goal && !include_goal_pins {
                pin.active = false;
            }
            bodies.push(pin);
        }

        Self { bodies }
    }

    /// Reset all pieces to their starting arrangement.
    pub fn reset(&mut self, include_goal_pins: bool) {
        *self = Self::new(include_goal_pins);
    }

    /// Count how many pieces have been displaced by more than 1.5 cm from start.
    pub fn moved_count(&self) -> usize {
        self.bodies
            .iter()
            .filter(|b| b.active && !b.static_body && b.displacement_m() > 0.015)
            .count()
    }

    /// Advance free rigid-body dynamics (gravity, tipping, foam-tile rolling/sliding friction)
    /// and update or dislodge nested pins.
    pub fn integrate_free(&mut self, dt: f64) {
        // First update dynamic pieces.
        for b in &mut self.bodies {
            if !b.is_dynamic() {
                continue;
            }

            // 1. Vertical gravity & floor contact
            let support_z = b.floor_support_z();
            let on_floor = b.z <= support_z + 0.002;
            if !on_floor || b.vz > 0.0 {
                b.vz -= GRAVITY * dt;
                b.z += b.vz * dt;
                if b.z <= support_z {
                    b.z = support_z;
                    if b.vz < -0.15 {
                        b.vz = -b.vz * FLOOR_RESTITUTION;
                    } else {
                        b.vz = 0.0;
                    }
                }
            } else {
                b.z = support_z;
                b.vz = 0.0;
            }

            // 2. Tipping rigid-body dynamics:
            // Restoring/overturning gravitational torque about base rim:
            // dh_cm/dtheta = -H*sin(theta) + R*cos(theta) => tau_g = m*g*(H*sin - R*cos)
            if b.tilt > 1e-4 || b.omega_tilt.abs() > 1e-4 {
                let (st, ct) = b.tilt.sin_cos();
                let tau_g = b.mass * GRAVITY * (b.half_len * st - b.radius * ct);
                let i_tip = b.inertia_tip()
                    + b.mass * (b.half_len * b.half_len + b.radius * b.radius) * 0.45;
                let damp = -0.35 * b.omega_tilt * i_tip;
                b.omega_tilt += ((tau_g + damp) / i_tip) * dt;
                b.tilt += b.omega_tilt * dt;

                if b.tilt <= 0.0 {
                    b.tilt = 0.0;
                    if b.omega_tilt < -0.4 {
                        b.omega_tilt = -b.omega_tilt * 0.12;
                    } else {
                        b.omega_tilt = 0.0;
                    }
                } else if b.tilt >= FRAC_PI_2 {
                    b.tilt = FRAC_PI_2;
                    if b.omega_tilt > 0.6 {
                        b.omega_tilt = -b.omega_tilt * FLOOR_RESTITUTION;
                    } else {
                        b.omega_tilt = 0.0;
                    }
                }
                let new_support = b.floor_support_z();
                if b.z < new_support {
                    b.z = new_support;
                }
            }

            // 3. Foam-tile ground friction (anisotropic rolling vs sliding when lying flat!)
            if on_floor {
                let lying_factor = b.tilt.sin().powi(2);
                if lying_factor > 0.75 {
                    // Lying cylinder/capsule: slides along axis `u`, rolls along transverse `w`
                    let (ux, uy) = b.axis_xy();
                    let wx = uy; // (cos(yaw), sin(yaw)) = (uy, -ux) -> verify: u=(-s,c), w=(c,s)=(uy, -ux)
                    let wy = -ux;

                    let v_axial = b.vx * ux + b.vy * uy;
                    let v_trans = b.vx * wx + b.vy * wy;

                    // Axial sliding Coulomb friction
                    let max_dv_axial = MU_SLIDE_FOAM * GRAVITY * dt;
                    let new_v_axial = if v_axial.abs() <= max_dv_axial {
                        0.0
                    } else {
                        v_axial - v_axial.signum() * max_dv_axial
                    };

                    // Transverse contact patch slip: v_patch = v_trans - omega_roll * R
                    let v_patch = v_trans - b.omega_roll * b.radius;
                    let inv_eff = 1.0 / b.mass + (b.radius * b.radius) / b.inertia_roll();
                    let j_no_slip = -v_patch / inv_eff;
                    let j_max = MU_SLIDE_FOAM * b.mass * GRAVITY * dt;
                    let j_slip = j_no_slip.clamp(-j_max, j_max);

                    let mut new_v_trans = v_trans + j_slip / b.mass;
                    b.omega_roll -= (j_slip * b.radius) / b.inertia_roll();

                    // Rolling resistance on EVA foam tiles
                    let dv_roll = MU_ROLL_FOAM * GRAVITY * dt;
                    if new_v_trans.abs() <= dv_roll {
                        new_v_trans = 0.0;
                    } else {
                        new_v_trans -= new_v_trans.signum() * dv_roll;
                    }
                    b.omega_roll *= (1.0 - ROLL_VISCOUS_DAMP * dt).max(0.0);
                    if new_v_trans.abs() < SLEEP_LIN_EPS && b.omega_roll.abs() < 0.15 {
                        b.omega_roll = 0.0;
                    }

                    b.vx = new_v_axial * ux + new_v_trans * wx;
                    b.vy = new_v_axial * uy + new_v_trans * wy;
                } else {
                    // Upright sliding Coulomb friction on foam tiles
                    let speed = b.vx.hypot(b.vy);
                    let max_dv = MU_SLIDE_FOAM * GRAVITY * dt;
                    if speed <= max_dv {
                        b.vx = 0.0;
                        b.vy = 0.0;
                    } else {
                        let scale = (speed - max_dv) / speed;
                        b.vx *= scale;
                        b.vy *= scale;
                    }
                }

                // Yaw spin friction against foam tile
                let max_dw = YAW_FRICTION_DAMP * dt;
                if b.omega_z.abs() <= max_dw {
                    b.omega_z = 0.0;
                } else {
                    b.omega_z -= b.omega_z.signum() * max_dw;
                }
            }

            // 4. Sleep tiny numerical drift so resting pieces sit rock-still
            if b.vx.hypot(b.vy) < SLEEP_LIN_EPS && on_floor {
                b.vx = 0.0;
                b.vy = 0.0;
            }
            if b.omega_z.abs() < SLEEP_ANG_EPS && on_floor {
                b.omega_z = 0.0;
            }

            // 5. Integrate planar position & angles
            b.x += b.vx * dt;
            b.y += b.vy * dt;
            b.yaw += b.omega_z * dt;
            b.roll += b.omega_roll * dt;
        }

        // Sync nested pins to their parent cups, or dislodge them if the cup tipped / got jolted!
        let n = self.bodies.len();
        for i in 0..n {
            let Some(cup_idx) = self.bodies[i].nested_in else {
                continue;
            };
            let cup_x = self.bodies[cup_idx].x;
            let cup_y = self.bodies[cup_idx].y;
            let cup_z = self.bodies[cup_idx].z;
            let cup_vx = self.bodies[cup_idx].vx;
            let cup_vy = self.bodies[cup_idx].vy;
            let cup_yaw = self.bodies[cup_idx].yaw;
            let cup_omega_z = self.bodies[cup_idx].omega_z;
            let cup_tilt = self.bodies[cup_idx].tilt;
            let cup_omega_tilt = self.bodies[cup_idx].omega_tilt;

            let speed = cup_vx.hypot(cup_vy);
            if cup_tilt > 0.22 || cup_omega_tilt.abs() > 1.8 || speed > 0.42 {
                // Dislodge pin from cup! It pops slightly upward and tilts outward as it falls.
                let (ux, uy) = self.bodies[cup_idx].axis_xy();
                let pin = &mut self.bodies[i];
                pin.nested_in = None;
                pin.x = cup_x + ux * (NESTED_PIN_Z_OFFSET_M * cup_tilt.sin());
                pin.y = cup_y + uy * (NESTED_PIN_Z_OFFSET_M * cup_tilt.sin());
                pin.z = cup_z + NESTED_PIN_Z_OFFSET_M * cup_tilt.cos();
                pin.vx = cup_vx * 1.15 + ux * 0.14;
                pin.vy = cup_vy * 1.15 + uy * 0.14;
                pin.vz = 0.25;
                pin.yaw = if speed > 0.05 {
                    (-cup_vx).atan2(cup_vy)
                } else {
                    cup_yaw
                };
                pin.tilt = cup_tilt.max(0.32);
                pin.omega_tilt = cup_omega_tilt.abs().max(2.2);
                pin.omega_z = cup_omega_z;
            } else {
                // Follow gently sliding parent cup
                let (ux, uy) = self.bodies[cup_idx].axis_xy();
                let pin = &mut self.bodies[i];
                pin.x = cup_x + ux * (NESTED_PIN_Z_OFFSET_M * cup_tilt.sin());
                pin.y = cup_y + uy * (NESTED_PIN_Z_OFFSET_M * cup_tilt.sin());
                pin.z = cup_z + NESTED_PIN_Z_OFFSET_M * cup_tilt.cos();
                pin.vx = cup_vx;
                pin.vy = cup_vy;
                pin.yaw = cup_yaw;
                pin.tilt = cup_tilt;
                pin.omega_z = cup_omega_z;
            }
        }
    }
}
