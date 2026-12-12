//! Exact geometric raycasts for V5 Distance Sensors against the simulated field
//! (static perimeter walls, exact Override octagonal goal housings, and live rigid-body
//! pins & cups) plus clean IMU kinematics.

use super::{
    chassis::ChassisState,
    config::{
        DISTANCE_MOUNTS, DistanceMount, FIELD_HALF_M, GOALS, GOAL_HOUSING_HALF_M,
        GOAL_UPPER_HALF_M, WALL_HEIGHT_M,
    },
    pieces::PieceWorld,
};

#[derive(Clone, Copy, Debug)]
pub struct DistanceReading {
    pub port: usize,
    pub distance_mm: u32,
    pub confidence: u32,
    pub object_size: i32,
    pub status: u32,
    pub timestamp_ms: u32,
    pub next_update_ms: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct ImuReading {
    pub heading_zero_rad: f64,
    pub calib_until_ms: u32,
    pub ready_timestamp_ms: u32,
    pub pitch_rad: f64,
    pub roll_rad: f64,
    pub gyro_z_dps: f64,
    pub accel_g: [f64; 3],
}

pub struct SensorBank {
    pub distances: [DistanceReading; 4],
    pub imu: ImuReading,
    last_imu_ms: u32,
}

impl SensorBank {
    pub fn new(initial_heading: f64) -> Self {
        let distances = core::array::from_fn(|i| DistanceReading {
            port: DISTANCE_MOUNTS[i].port,
            distance_mm: 9999,
            confidence: 0,
            object_size: -1,
            // 0x82 = initialized & ready (no object); 0x86 = initialized & object detected.
            status: 0x82,
            timestamp_ms: 1,
            // Hardware VL53L1X cadence (~33 ms staggered per sensor)
            next_update_ms: 10.0 + (i as f64) * 8.0,
        });
        Self {
            distances,
            imu: ImuReading {
                heading_zero_rad: initial_heading,
                calib_until_ms: 0,
                ready_timestamp_ms: 1,
                pitch_rad: 0.0,
                roll_rad: 0.0,
                gyro_z_dps: 0.0,
                accel_g: [0.0, 0.0, 1.0],
            },
            last_imu_ms: 0,
        }
    }

    pub fn start_imu_calibration(&mut self, now_ms: u32, current_heading: f64) {
        self.imu.calib_until_ms = now_ms.saturating_add(60);
        self.imu.heading_zero_rad = current_heading;
    }

    pub fn zero_imu_heading(&mut self, current_heading: f64) {
        self.imu.heading_zero_rad = current_heading;
    }

    pub fn distance_for_port(&self, port: usize) -> Option<&DistanceReading> {
        self.distances.iter().find(|d| d.port == port)
    }

    pub fn update(&mut self, now_ms: f64, chassis: &ChassisState, pieces: &PieceWorld) {
        let now_u32 = now_ms as u32;

        // 1. Update IMU at 100 Hz (every 10 ms) from true rigid-body kinematics
        if now_u32 >= self.last_imu_ms.saturating_add(10) {
            self.last_imu_ms = now_u32;
            self.imu.ready_timestamp_ms = now_u32.max(1);
            self.imu.gyro_z_dps = chassis.omega.to_degrees();
            self.imu.pitch_rad = 0.0;
            self.imu.roll_rad = 0.0;
            let (ax, ay, az) = chassis.imu_sensor_accel_g();
            self.imu.accel_g = [ax, ay, az];
        }

        // 2. Update each VL53L1X distance sensor on its ~33 ms hardware clock using exact raycasts
        for (idx, mount) in DISTANCE_MOUNTS.iter().enumerate() {
            if now_ms < self.distances[idx].next_update_ms {
                continue;
            }
            self.distances[idx].next_update_ms = now_ms + 33.0;
            self.distances[idx].timestamp_ms = now_u32.max(1);
            sample_distance_sensor(&mut self.distances[idx], mount, chassis, pieces);
        }
    }
}

/// Exact geometric raycast for one VL53L1X sensor against the simulated field bodies.
/// Out-of-spec distances (< 20 mm or > 2000 mm) cleanly report no object (`9999 mm`).
fn sample_distance_sensor(
    out: &mut DistanceReading,
    mount: &DistanceMount,
    chassis: &ChassisState,
    pieces: &PieceWorld,
) {
    let (s, c) = chassis.heading.sin_cos();
    let ox = chassis.x + mount.right_m * c - mount.forward_m * s;
    let oy = chassis.y + mount.right_m * s + mount.forward_m * c;
    let beam_heading = chassis.heading + mount.yaw_rad;
    let (bs, bc) = beam_heading.sin_cos();
    let dx = -bs;
    let dy = bc;

    let Some((dist_m, cos_inc, is_piece)) = raycast_field(ox, oy, dx, dy, mount.up_m, pieces) else {
        out.distance_mm = 9999;
        out.confidence = 0;
        out.object_size = -1;
        out.status = 0x82;
        return;
    };

    // Strict V5 Distance Sensor spec: 20 mm .. 2000 mm
    if !(0.02..=2.0).contains(&dist_m) {
        out.distance_mm = 9999;
        out.confidence = 0;
        out.object_size = -1;
        out.status = 0x82;
        return;
    }

    // Exact physical distance in mm; confidence reflects pure range/incidence geometry
    let range_factor = ((dist_m - 0.5) / 1.5).clamp(0.0, 1.0);
    let conf = (63.0 - 16.0 * range_factor - 12.0 * (1.0 - cos_inc))
        .round()
        .clamp(32.0, 63.0) as u32;

    out.distance_mm = (dist_m * 1000.0).round().clamp(20.0, 2000.0) as u32;
    out.confidence = conf;
    out.object_size = if is_piece { 75 } else { 140 };
    out.status = 0x86;
}

/// Exact raycast against:
/// 1. Static field perimeter walls (solid outer boundary so rays never escape the field)
/// 2. Exact octagonal edges of all 9 Override goal housings (height-filtered)
/// 3. All live rigid-body pins and cups (exact height-filtered capsule/cylinder raycasts)
pub(crate) fn raycast_field(
    ox: f64,
    oy: f64,
    dx: f64,
    dy: f64,
    z_m: f64,
    pieces: &PieceWorld,
) -> Option<(f64, f64, bool)> {
    let mut best_t = f64::INFINITY;
    let mut best_cos = 1.0;
    let mut best_is_piece = false;

    // 1. Static perimeter wall enclosure (always present as solid outer field boundary)
    if z_m <= WALL_HEIGHT_M {
        let walls = [
            (FIELD_HALF_M, -FIELD_HALF_M, FIELD_HALF_M, FIELD_HALF_M, -1.0, 0.0),
            (-FIELD_HALF_M, FIELD_HALF_M, -FIELD_HALF_M, -FIELD_HALF_M, 1.0, 0.0),
            (-FIELD_HALF_M, FIELD_HALF_M, FIELD_HALF_M, FIELD_HALF_M, 0.0, -1.0),
            (FIELD_HALF_M, -FIELD_HALF_M, -FIELD_HALF_M, -FIELD_HALF_M, 0.0, 1.0),
        ];
        for (ax, ay, bx, by, nx, ny) in walls {
            if let Some((t, cos_inc)) = ray_segment(ox, oy, dx, dy, ax, ay, bx, by, nx, ny)
                && t < best_t
            {
                best_t = t;
                best_cos = cos_inc;
                best_is_piece = false;
            }
        }
    }

    // 2. Exact Override goal octagons (height-filtered like OverrideField::surface_map)
    for goal in &GOALS {
        let half = if z_m >= goal.riser_m && z_m <= goal.top_m {
            Some(GOAL_UPPER_HALF_M)
        } else if z_m < goal.riser_m {
            Some(GOAL_HOUSING_HALF_M)
        } else {
            None
        };
        if let Some(a) = half {
            let b = a * (core::f64::consts::SQRT_2 - 1.0);
            let verts = [
                (goal.x_m + a, goal.y_m + b),
                (goal.x_m + b, goal.y_m + a),
                (goal.x_m - b, goal.y_m + a),
                (goal.x_m - a, goal.y_m + b),
                (goal.x_m - a, goal.y_m - b),
                (goal.x_m - b, goal.y_m - a),
                (goal.x_m + b, goal.y_m - a),
                (goal.x_m + a, goal.y_m - b),
            ];
            for i in 0..8 {
                let (ax, ay) = verts[i];
                let (bx, by) = verts[(i + 1) % 8];
                let ex = bx - ax;
                let ey = by - ay;
                let len = ex.hypot(ey).max(1e-9);
                let nx = ey / len;
                let ny = -ex / len;
                if let Some((t, cos_inc)) = ray_segment(ox, oy, dx, dy, ax, ay, bx, by, nx, ny)
                    && t < best_t
                {
                    best_t = t;
                    best_cos = cos_inc;
                    best_is_piece = false;
                }
            }
        }
    }

    // 3. Live rigid-body pins and cups (including goal pins, nested pins, cups, & lying pins)
    for piece in &pieces.bodies {
        if !piece.active {
            continue;
        }
        let (z_min, z_max) = piece.z_bounds();
        if z_m < z_min || z_m > z_max {
            continue;
        }
        let (a, b) = piece.capsule_endpoints();
        if let Some((t, cos_inc)) = ray_capsule(ox, oy, dx, dy, a, b, piece.radius)
            && t < best_t
        {
            best_t = t;
            best_cos = cos_inc;
            best_is_piece = !piece.static_body;
        }
    }

    best_t.is_finite().then_some((best_t, best_cos, best_is_piece))
}

fn ray_segment(
    ox: f64,
    oy: f64,
    dx: f64,
    dy: f64,
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    nx: f64,
    ny: f64,
) -> Option<(f64, f64)> {
    let sx = bx - ax;
    let sy = by - ay;
    let denom = dx * sy - dy * sx;
    if denom.abs() < 1e-9 {
        return None;
    }
    let qx = ax - ox;
    let qy = ay - oy;
    let t = (qx * sy - qy * sx) / denom;
    let u = (qx * dy - qy * dx) / denom;
    if t > 0.005 && (0.0..=1.0).contains(&u) {
        let cos_inc = (-(dx * nx + dy * ny)).abs().clamp(0.0, 1.0);
        Some((t, cos_inc))
    } else {
        None
    }
}

fn ray_capsule(
    ox: f64,
    oy: f64,
    dx: f64,
    dy: f64,
    a: (f64, f64),
    b: (f64, f64),
    r: f64,
) -> Option<(f64, f64)> {
    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let len = abx.hypot(aby);
    if len <= 1e-6 {
        return ray_circle(ox, oy, dx, dy, a.0, a.1, r);
    }

    let mut best: Option<(f64, f64)> = None;
    let mut consider = |cand: Option<(f64, f64)>| {
        if let Some((t, cos_i)) = cand
            && best.is_none_or(|(bt, _)| t < bt)
        {
            best = Some((t, cos_i));
        }
    };

    consider(ray_circle(ox, oy, dx, dy, a.0, a.1, r));
    consider(ray_circle(ox, oy, dx, dy, b.0, b.1, r));

    let ux = abx / len;
    let uy = aby / len;
    let nx0 = -uy;
    let ny0 = ux;
    for sign in [-1.0, 1.0] {
        let nx = nx0 * sign;
        let ny = ny0 * sign;
        let denom = dx * nx + dy * ny;
        if denom < -1e-6 {
            let px = a.0 + nx * r;
            let py = a.1 + ny * r;
            let t = ((px - ox) * nx + (py - oy) * ny) / denom;
            if t > 0.005 {
                let hx = ox + dx * t;
                let hy = oy + dy * t;
                let proj = (hx - a.0) * ux + (hy - a.1) * uy;
                if proj >= 0.0 && proj <= len {
                    consider(Some((t, (-denom).clamp(0.0, 1.0))));
                }
            }
        }
    }
    best
}

fn ray_circle(
    ox: f64,
    oy: f64,
    dx: f64,
    dy: f64,
    cx: f64,
    cy: f64,
    r: f64,
) -> Option<(f64, f64)> {
    let fx = ox - cx;
    let fy = oy - cy;
    let b = fx * dx + fy * dy;
    let c = fx * fx + fy * fy - r * r;
    let disc = b * b - c;
    if disc < 0.0 {
        return None;
    }
    let t = -b - disc.sqrt();
    if t <= 0.005 {
        return None;
    }
    let hx = ox + dx * t - cx;
    let hy = oy + dy * t - cy;
    let inv_r = 1.0 / r.max(1e-6);
    let nx = hx * inv_r;
    let ny = hy * inv_r;
    let cos_inc = (-(dx * nx + dy * ny)).clamp(0.0, 1.0);
    Some((t, cos_inc))
}
