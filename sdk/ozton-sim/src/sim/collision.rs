//! 2D OBB vs. perimeter walls & Override's 9 octagonal goal housings (SAT + impulse solver).

use super::{
    collision_pieces::resolve_piece_collisions,
    config::{
        COM_FORWARD_M, COM_RIGHT_M, FIELD_HALF_M, FOOTPRINT_FRONT_M, FOOTPRINT_LEFT_M,
        FOOTPRINT_REAR_M, FOOTPRINT_RIGHT_M, GOALS, GOAL_HOUSING_HALF_M, INCH, ROBOT_INERTIA_Z,
        ROBOT_MASS_KG,
    },
    pieces::PieceWorld,
};

const RESTITUTION: f64 = 0.08;
const BRACKET_RESTITUTION: f64 = 0.01;
const WALL_FRICTION: f64 = 0.28;
const BRACKET_FRICTION: f64 = 0.035;
/// Continuous 3-polygon 45-degree V-cradle alignment bracket chassis geometry:
/// Main body behind bracket stops goal center at `5.60 in + 2.805 in = 8.405 in = FOOTPRINT_FRONT_M - 0.3 in`,
/// while flared V-cheeks cradle the octagonal goal from `±1.55 in` at `5.60 in` out to `±4.75 in`
/// at `FOOTPRINT_FRONT_M` (`8.70 in`), physically funneling off-center approaches smoothly to center.
const BRACKET_BACK_M: f64 = 5.60 * INCH;
const BRACKET_POCKET_HALF_M: f64 = 1.55 * INCH;
const BRACKET_MOUTH_HALF_M: f64 = 4.75 * INCH;

/// Convex local-frame robot hull parts `(vertices_ccw, is_bracket_cheek)` in metres `(right, forward)`.
pub(crate) const ROBOT_HULL_POLYS: [([(f64, f64); 4], bool); 3] = [
    // Main chassis behind the front alignment bracket pocket
    (
        [
            (FOOTPRINT_LEFT_M, FOOTPRINT_REAR_M),
            (FOOTPRINT_RIGHT_M, FOOTPRINT_REAR_M),
            (FOOTPRINT_RIGHT_M, BRACKET_BACK_M),
            (FOOTPRINT_LEFT_M, BRACKET_BACK_M),
        ],
        false,
    ),
    // Left flared alignment bracket cheek
    (
        [
            (FOOTPRINT_LEFT_M, BRACKET_BACK_M),
            (-BRACKET_POCKET_HALF_M, BRACKET_BACK_M),
            (-BRACKET_MOUTH_HALF_M, FOOTPRINT_FRONT_M),
            (FOOTPRINT_LEFT_M, FOOTPRINT_FRONT_M),
        ],
        true,
    ),
    // Right flared alignment bracket cheek
    (
        [
            (BRACKET_POCKET_HALF_M, BRACKET_BACK_M),
            (FOOTPRINT_RIGHT_M, BRACKET_BACK_M),
            (FOOTPRINT_RIGHT_M, FOOTPRINT_FRONT_M),
            (BRACKET_MOUTH_HALF_M, FOOTPRINT_FRONT_M),
        ],
        true,
    ),
];

pub struct BodyMotion<'a> {
    pub x: &'a mut f64,
    pub y: &'a mut f64,
    pub heading: &'a mut f64,
    pub vx_world: &'a mut f64,
    pub vy_world: &'a mut f64,
    pub omega: &'a mut f64,
}

impl BodyMotion<'_> {
    /// World offset from tracking origin to robot Center of Mass.
    pub fn com_offset_world(&self) -> (f64, f64) {
        let (s, c) = self.heading.sin_cos();
        (
            COM_RIGHT_M * c - COM_FORWARD_M * s,
            COM_RIGHT_M * s + COM_FORWARD_M * c,
        )
    }

    pub fn com_world(&self) -> (f64, f64) {
        let (ox, oy) = self.com_offset_world();
        (*self.x + ox, *self.y + oy)
    }

    pub fn com_velocity(&self) -> (f64, f64) {
        let (ox, oy) = self.com_offset_world();
        (*self.vx_world - *self.omega * oy, *self.vy_world + *self.omega * ox)
    }

    /// Apply a world impulse `(jx, jy)` at world contact point `(cx, cy)` about true CoM.
    pub fn apply_world_impulse(&mut self, jx: f64, jy: f64, cx: f64, cy: f64) {
        let (ox, oy) = self.com_offset_world();
        let rx = cx - (*self.x + ox);
        let ry = cy - (*self.y + oy);
        let inv_m = 1.0 / ROBOT_MASS_KG;
        let inv_i = 1.0 / ROBOT_INERTIA_Z;
        let d_omega = (rx * jy - ry * jx) * inv_i;
        *self.omega += d_omega;
        // dv_origin = dv_com - d_omega x r_com_offset
        *self.vx_world += jx * inv_m + d_omega * oy;
        *self.vy_world += jy * inv_m - d_omega * ox;
    }
}

/// Resolve all collisions: robot vs walls & goals, robot vs pins & cups,
/// piece vs piece, and pieces vs walls & goals.
/// Returns `true` if any structural robot collision (wall or goal) occurred.
pub fn resolve_all(body: &mut BodyMotion<'_>, pieces: &mut PieceWorld) -> bool {
    let mut structural_hit = false;
    for _ in 0..3 {
        if resolve_perimeter(body) {
            structural_hit = true;
        }
        for goal in &GOALS {
            if resolve_goal_octagon(body, goal.x_m, goal.y_m) {
                structural_hit = true;
            }
        }
        resolve_piece_collisions(body, pieces);
    }
    structural_hit
}

fn box_corners(x: f64, y: f64, heading: f64, l: f64, r: f64, rear: f64, front: f64) -> [(f64, f64); 4] {
    let (s, c) = heading.sin_cos();
    let local = [(l, rear), (r, rear), (r, front), (l, front)];
    local.map(|(rx, fy)| (x + rx * c - fy * s, y + rx * s + fy * c))
}

fn robot_corners(x: f64, y: f64, heading: f64) -> [(f64, f64); 4] {
    box_corners(
        x,
        y,
        heading,
        FOOTPRINT_LEFT_M,
        FOOTPRINT_RIGHT_M,
        FOOTPRINT_REAR_M,
        FOOTPRINT_FRONT_M,
    )
}

fn resolve_perimeter(body: &mut BodyMotion<'_>) -> bool {
    let mut hit = false;
    let walls: [(f64, f64, f64); 4] = [
        (-1.0, 0.0, FIELD_HALF_M), // East wall (+X): inward normal (-1, 0)
        (1.0, 0.0, FIELD_HALF_M),  // West wall (-X): inward normal (+1, 0)
        (0.0, -1.0, FIELD_HALF_M), // North wall (+Y): inward normal (0, -1)
        (0.0, 1.0, FIELD_HALF_M),  // South wall (-Y): inward normal (0, +1)
    ];

    for (nx, ny, limit) in walls {
        let corners = robot_corners(*body.x, *body.y, *body.heading);
        let mut worst_pen = 0.0;
        let mut sum_cx = 0.0;
        let mut sum_cy = 0.0;
        let mut count = 0;
        for (cx, cy) in corners {
            // Distance past wall: -(cx*nx + cy*ny) - limit
            let pen = -(cx * nx + cy * ny) - limit;
            if pen > 0.0 {
                if pen > worst_pen {
                    worst_pen = pen;
                }
                sum_cx += cx;
                sum_cy += cy;
                count += 1;
            }
        }
        if count > 0 {
            hit = true;
            let contact_x = sum_cx / f64::from(count);
            let contact_y = sum_cy / f64::from(count);
            apply_contact(body, nx, ny, worst_pen, contact_x, contact_y);
        }
    }
    hit
}

pub(crate) fn goal_octagon(gx: f64, gy: f64) -> [(f64, f64); 8] {
    let a = GOAL_HOUSING_HALF_M;
    let b = a * (core::f64::consts::SQRT_2 - 1.0);
    [
        (gx + a, gy + b),
        (gx + b, gy + a),
        (gx - b, gy + a),
        (gx - a, gy + b),
        (gx - a, gy - b),
        (gx - b, gy - a),
        (gx + b, gy - a),
        (gx + a, gy - b),
    ]
}

fn project(poly: &[(f64, f64)], ax: f64, ay: f64) -> (f64, f64) {
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    for &(px, py) in poly {
        let d = px * ax + py * ay;
        if d < min {
            min = d;
        }
        if d > max {
            max = d;
        }
    }
    (min, max)
}

fn resolve_goal_octagon(body: &mut BodyMotion<'_>, gx: f64, gy: f64) -> bool {
    // Broadphase circle reject
    let dx = *body.x - gx;
    let dy = *body.y - gy;
    if dx * dx + dy * dy > 0.42 * 0.42 {
        return false;
    }

    let g_corners = goal_octagon(gx, gy);
    let (s, c) = body.heading.sin_cos();
    let mut any_hit = false;
    for (local_poly, is_cheek) in ROBOT_HULL_POLYS {
        let r_corners = local_poly.map(|(rx, fy)| (*body.x + rx * c - fy * s, *body.y + rx * s + fy * c));
        let (restitution, friction) = if is_cheek {
            (BRACKET_RESTITUTION, BRACKET_FRICTION)
        } else {
            (RESTITUTION, WALL_FRICTION)
        };
        if resolve_poly_vs_goal(body, &r_corners, &g_corners, restitution, friction) {
            any_hit = true;
        }
    }
    any_hit
}

fn resolve_poly_vs_goal(
    body: &mut BodyMotion<'_>,
    r_corners: &[(f64, f64); 4],
    g_corners: &[(f64, f64); 8],
    restitution: f64,
    friction: f64,
) -> bool {
    let d = core::f64::consts::FRAC_1_SQRT_2;

    // 4 polygon edge normals + 4 unique octagon axes
    let mut axes = [(0.0, 0.0); 8];
    for i in 0..4 {
        let a = r_corners[i];
        let b = r_corners[(i + 1) % 4];
        let ex = b.0 - a.0;
        let ey = b.1 - a.1;
        let len = ex.hypot(ey).max(1e-9);
        axes[i] = (ey / len, -ex / len);
    }
    axes[4] = (1.0, 0.0);
    axes[5] = (0.0, 1.0);
    axes[6] = (d, d);
    axes[7] = (-d, d);

    let mut min_overlap = f64::INFINITY;
    let mut best_nx = 0.0;
    let mut best_ny = 0.0;

    for (ax, ay) in axes {
        let (r_min, r_max) = project(r_corners, ax, ay);
        let (g_min, g_max) = project(g_corners, ax, ay);
        let overlap = r_max.min(g_max) - r_min.max(g_min);
        if overlap <= 0.0 {
            return false;
        }
        if overlap < min_overlap {
            min_overlap = overlap;
            let r_mid = 0.5 * (r_min + r_max);
            let g_mid = 0.5 * (g_min + g_max);
            let sign = if r_mid >= g_mid { 1.0 } else { -1.0 };
            best_nx = ax * sign;
            best_ny = ay * sign;
        }
    }

    // Contact point is the centroid of goal vertices furthest toward the robot along +best_n.
    let mut best_proj = f64::NEG_INFINITY;
    for &(gx, gy) in g_corners {
        let p = gx * best_nx + gy * best_ny;
        if p > best_proj {
            best_proj = p;
        }
    }
    let mut sum_x = 0.0;
    let mut sum_y = 0.0;
    let mut count = 0;
    for &(gx, gy) in g_corners {
        if gx * best_nx + gy * best_ny >= best_proj - 1e-3 {
            sum_x += gx;
            sum_y += gy;
            count += 1;
        }
    }
    let contact = if count > 0 {
        (sum_x / f64::from(count), sum_y / f64::from(count))
    } else {
        g_corners[0]
    };

    apply_contact_params(
        body,
        best_nx,
        best_ny,
        min_overlap,
        contact.0,
        contact.1,
        restitution,
        friction,
    );
    true
}

fn apply_contact(
    body: &mut BodyMotion<'_>,
    nx: f64,
    ny: f64,
    penetration: f64,
    contact_x: f64,
    contact_y: f64,
) {
    apply_contact_params(
        body,
        nx,
        ny,
        penetration,
        contact_x,
        contact_y,
        RESTITUTION,
        WALL_FRICTION,
    );
}

#[allow(clippy::too_many_arguments)]
fn apply_contact_params(
    body: &mut BodyMotion<'_>,
    nx: f64,
    ny: f64,
    penetration: f64,
    contact_x: f64,
    contact_y: f64,
    restitution: f64,
    friction: f64,
) {
    // Positional projection out of obstacle
    *body.x += nx * penetration;
    *body.y += ny * penetration;

    let (com_x, com_y) = body.com_world();
    let rx = contact_x - com_x;
    let ry = contact_y - com_y;
    let (vx_com, vy_com) = body.com_velocity();
    // Contact point velocity: v_com + omega x r = (vx_com - omega*ry, vy_com + omega*rx)
    let vcx = vx_com - *body.omega * ry;
    let vcy = vy_com + *body.omega * rx;
    let vn = vcx * nx + vcy * ny;
    if vn >= 0.0 {
        return;
    }

    let inv_m = 1.0 / ROBOT_MASS_KG;
    let inv_i = 1.0 / ROBOT_INERTIA_Z;
    let r_cross_n = rx * ny - ry * nx;
    let denom_n = inv_m + r_cross_n * r_cross_n * inv_i;
    let jn = -(1.0 + restitution) * vn / denom_n;

    body.apply_world_impulse(jn * nx, jn * ny, contact_x, contact_y);

    // Tangential Coulomb friction
    let tx = -ny;
    let ty = nx;
    let (vx_com2, vy_com2) = body.com_velocity();
    let vcx2 = vx_com2 - *body.omega * ry;
    let vcy2 = vy_com2 + *body.omega * rx;
    let vt = vcx2 * tx + vcy2 * ty;
    let r_cross_t = rx * ty - ry * tx;
    let denom_t = inv_m + r_cross_t * r_cross_t * inv_i;
    let jt = (-vt / denom_t).clamp(-friction * jn, friction * jn);

    body.apply_world_impulse(jt * tx, jt * ty, contact_x, contact_y);
}
