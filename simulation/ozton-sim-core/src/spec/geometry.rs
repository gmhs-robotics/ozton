use super::*;

/// Separate drivetrain/localization origin expressed relative to the Onshape assembly origin `(0, 0, 0)`.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct DrivetrainOrigin {
    /// Drivetrain origin position `[x, y, z]` (m) relative to Onshape origin `(0, 0, 0)`.
    pub position_in_onshape_m: [f64; 3],
    /// Yaw angle (rad, CCW around +Z) of the drivetrain +Y forward axis relative to Onshape +Y.
    pub yaw_in_onshape_rad: f64,
    /// True when the user explicitly overrode the auto-computed wheel-center origin.
    pub manual_override: bool,
}

impl DrivetrainOrigin {
    /// Map a point from Onshape assembly origin `(0, 0, 0)` into drivetrain origin coordinates.
    pub fn point_to_drivetrain(self, p_onshape: [f64; 3]) -> [f64; 3] {
        let dx = p_onshape[0] - self.position_in_onshape_m[0];
        let dy = p_onshape[1] - self.position_in_onshape_m[1];
        let dz = p_onshape[2] - self.position_in_onshape_m[2];
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [c * dx + s * dy, -s * dx + c * dy, dz]
    }

    /// Map a point from drivetrain origin coordinates back to Onshape origin `(0, 0, 0)`.
    pub fn point_to_onshape(self, p_drive: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [
            self.position_in_onshape_m[0] + c * p_drive[0] - s * p_drive[1],
            self.position_in_onshape_m[1] + s * p_drive[0] + c * p_drive[1],
            self.position_in_onshape_m[2] + p_drive[2],
        ]
    }

    /// Rotate a direction vector from Onshape coordinates into drivetrain coordinates.
    pub fn vector_to_drivetrain(self, v_onshape: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [
            c * v_onshape[0] + s * v_onshape[1],
            -s * v_onshape[0] + c * v_onshape[1],
            v_onshape[2],
        ]
    }

    /// Quaternion rotating from Onshape frame to drivetrain frame (`Rz(-yaw)`).
    pub fn rotation_to_drivetrain_xyzw(self) -> [f64; 4] {
        let half = -0.5 * self.yaw_in_onshape_rad;
        [0.0, 0.0, half.sin(), half.cos()]
    }

    /// Rotate a quaternion from Onshape coordinates into drivetrain coordinates.
    pub fn quat_to_drivetrain(self, q_onshape: [f64; 4]) -> [f64; 4] {
        quat_mul(self.rotation_to_drivetrain_xyzw(), q_onshape)
    }

    /// Rigid transform `(translation_m, rotation_xyzw)` mapping Onshape points into drivetrain frame:
    /// `p_drive = R(rotation) * p_onshape + translation`.
    pub fn onshape_to_drivetrain_transform(self) -> ([f64; 3], [f64; 4]) {
        let rot = self.rotation_to_drivetrain_xyzw();
        let neg_origin = self.vector_to_drivetrain([
            -self.position_in_onshape_m[0],
            -self.position_in_onshape_m[1],
            -self.position_in_onshape_m[2],
        ]);
        (neg_origin, rot)
    }
}

pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let q = [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ];
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
        .sqrt()
        .max(1e-12);
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct FootprintSpec {
    pub left_m: f64,
    pub right_m: f64,
    pub rear_m: f64,
    pub front_m: f64,
    pub height_m: f64,
    /// Tracking origin offset `[right, forward, up]` relative to drivetrain origin.
    pub tracking_origin_m: [f64; 3],
}

impl Default for FootprintSpec {
    fn default() -> Self {
        Self {
            left_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            right_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            rear_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            front_m: crate::engineering::chassis::FOOTPRINT_HALF_WIDTH_IN * INCH_M,
            height_m: crate::engineering::chassis::FOOTPRINT_HEIGHT_M,
            tracking_origin_m: [0.0; 3],
        }
    }
}

impl FootprintSpec {
    pub fn tracking_bounds_m(&self) -> (f64, f64, f64, f64) {
        (
            -self.left_m - self.tracking_origin_m[0],
            self.right_m - self.tracking_origin_m[0],
            -self.rear_m - self.tracking_origin_m[1],
            self.front_m - self.tracking_origin_m[1],
        )
    }

    pub fn width_m(&self) -> f64 {
        self.left_m + self.right_m
    }

    pub fn length_m(&self) -> f64 {
        self.rear_m + self.front_m
    }
}

/// Quaternion rotating local +Z `[0, 0, 1]` onto unit vector `target`.
pub fn quat_from_z_to(target: [f64; 3]) -> [f64; 4] {
    let dot = target[2].clamp(-1.0, 1.0);
    if dot > 0.999_999 {
        return identity_quat();
    }
    if dot < -0.999_999 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let cx = -target[1];
    let cy = target[0];
    let w = 1.0 + dot;
    let n = (cx * cx + cy * cy + w * w).sqrt().max(1e-12);
    [cx / n, cy / n, 0.0, w / n]
}

pub(crate) fn identity_quat() -> [f64; 4] {
    [0.0, 0.0, 0.0, 1.0]
}
