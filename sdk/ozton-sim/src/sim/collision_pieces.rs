//! Rigid-body collision detection and two-way impulse resolution for Override's
//! pins and cups against the robot OBB, each other, perimeter walls, and octagonal goals.

use super::{
    collision::{BodyMotion, ROBOT_HULL_POLYS, goal_octagon},
    config::{
        FIELD_HALF_M, GOALS, GOAL_HOUSING_HALF_M, ROBOT_HEIGHT_M, ROBOT_INERTIA_Z, ROBOT_MASS_KG,
    },
    pieces::{PieceBody, PieceWorld},
};

const PIECE_ROBOT_RESTITUTION: f64 = 0.22;
const PIECE_ROBOT_FRICTION: f64 = 0.32;
const PIECE_PIECE_RESTITUTION: f64 = 0.30;
const PIECE_PIECE_FRICTION: f64 = 0.28;
const PIECE_WALL_RESTITUTION: f64 = 0.25;
const PIECE_WALL_FRICTION: f64 = 0.30;
/// Robot bumper / skirt nominal contact height for tipping upright cups (m).
const ROBOT_BUMPER_HIT_Z: f64 = 0.105;

/// Resolve robot-vs-piece, piece-vs-piece, piece-vs-wall, and piece-vs-goal collisions.
pub fn resolve_piece_collisions(robot: &mut BodyMotion<'_>, pieces: &mut PieceWorld) {
    let n = pieces.bodies.len();

    // 1. Robot OBB vs dynamic pieces (two-way impulse + mass-weighted separation)
    for i in 0..n {
        if !pieces.bodies[i].is_dynamic() {
            continue;
        }
        resolve_robot_vs_piece(robot, &mut pieces.bodies[i]);
    }

    // 2. Piece vs piece (capsule-capsule with vertical overlap check)
    for i in 0..n {
        if !pieces.bodies[i].active || pieces.bodies[i].nested_in.is_some() {
            continue;
        }
        let i_dyn = pieces.bodies[i].is_dynamic();
        let i_rest = pieces.bodies[i].is_at_rest();
        for j in (i + 1)..n {
            if !pieces.bodies[j].active || pieces.bodies[j].nested_in.is_some() {
                continue;
            }
            let j_dyn = pieces.bodies[j].is_dynamic();
            if !i_dyn && !j_dyn {
                continue;
            }
            if i_rest && pieces.bodies[j].is_at_rest() {
                continue;
            }
            let (left, right) = pieces.bodies.split_at_mut(j);
            resolve_piece_vs_piece(&mut left[i], &mut right[0]);
        }
    }

    // 3. Dynamic pieces vs perimeter walls & 9 octagonal goals
    for b in &mut pieces.bodies {
        if !b.is_dynamic() || b.is_at_rest() {
            continue;
        }
        resolve_piece_vs_walls(b);
        for goal in &GOALS {
            resolve_piece_vs_goal(b, goal.x_m, goal.y_m, goal.top_m);
        }
    }
}

/// Closest point on 2D segment `a..b` to point `p`.
fn closest_point_on_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let abx = b.0 - a.0;
    let aby = b.1 - a.1;
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-12 {
        return a;
    }
    let t = (((p.0 - a.0) * abx + (p.1 - a.1) * aby) / len_sq).clamp(0.0, 1.0);
    (a.0 + abx * t, a.1 + aby * t)
}

/// Closest point pair `(p1, p2)` between 2D segments `a1..b1` and `a2..b2`.
fn closest_points_segments(
    a1: (f64, f64),
    b1: (f64, f64),
    a2: (f64, f64),
    b2: (f64, f64),
) -> ((f64, f64), (f64, f64)) {
    // Check degenerate point cases first (upright circles have a == b)
    let d1x = b1.0 - a1.0;
    let d1y = b1.1 - a1.1;
    let d2x = b2.0 - a2.0;
    let d2y = b2.1 - a2.1;
    let a = d1x * d1x + d1y * d1y;
    let e = d2x * d2x + d2y * d2y;
    if a <= 1e-12 && e <= 1e-12 {
        return (a1, a2);
    }
    if a <= 1e-12 {
        return (a1, closest_point_on_segment(a1, a2, b2));
    }
    if e <= 1e-12 {
        return (closest_point_on_segment(a2, a1, b1), a2);
    }

    // Standard Ericson segment-segment closest points in 2D
    let rx = a1.0 - a2.0;
    let ry = a1.1 - a2.1;
    let f = d2x * rx + d2y * ry;
    let c = d1x * rx + d1y * ry;
    let b = d1x * d2x + d1y * d2y;
    let denom = a * e - b * b;

    let mut s = if denom.abs() > 1e-12 {
        ((b * f - c * e) / denom).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut t = (b * s + f) / e;
    if t < 0.0 {
        t = 0.0;
        s = (-c / a).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((b - c) / a).clamp(0.0, 1.0);
    }
    ((a1.0 + d1x * s, a1.1 + d1y * s), (a2.0 + d2x * t, a2.1 + d2y * t))
}

/// Closest point pair `(p_seg, p_poly)` and outward edge normal if spine is inside a CCW convex polygon.
fn closest_segment_to_convex_poly(
    a: (f64, f64),
    b: (f64, f64),
    poly: &[(f64, f64); 4],
) -> ((f64, f64), (f64, f64), Option<(f64, f64, f64)>) {
    let mut best_d2 = f64::INFINITY;
    let mut best_pair = (a, poly[0]);
    for k in 0..4 {
        let (ps, pp) = closest_points_segments(a, b, poly[k], poly[(k + 1) % 4]);
        let d2 = (ps.0 - pp.0).powi(2) + (ps.1 - pp.1).powi(2);
        if d2 < best_d2 {
            best_d2 = d2;
            best_pair = (ps, pp);
        }
    }

    // Check if the closest spine point is inside the CCW convex polygon (if so, push out along nearest edge)
    let p = best_pair.0;
    let mut min_depth = f64::INFINITY;
    let mut best_edge = (0.0, 1.0, poly[0]);
    let mut inside = true;
    for k in 0..4 {
        let e0 = poly[k];
        let e1 = poly[(k + 1) % 4];
        let ex = e1.0 - e0.0;
        let ey = e1.1 - e0.1;
        let len = ex.hypot(ey).max(1e-9);
        // Outward normal for CCW polygon edge (e0 -> e1)
        let nx = ey / len;
        let ny = -ex / len;
        let signed_dist = (p.0 - e0.0) * nx + (p.1 - e0.1) * ny;
        if signed_dist > 0.0 {
            inside = false;
            break;
        }
        let depth = -signed_dist;
        if depth < min_depth {
            min_depth = depth;
            best_edge = (nx, ny, (p.0 + nx * depth, p.1 + ny * depth));
        }
    }

    if inside {
        (p, best_edge.2, Some((best_edge.0, best_edge.1, min_depth)))
    } else {
        (best_pair.0, best_pair.1, None)
    }
}

fn resolve_robot_vs_piece(robot: &mut BodyMotion<'_>, piece: &mut PieceBody) {
    // Vertical height overlap check
    let (pz_min, pz_max) = piece.z_bounds();
    if pz_min > ROBOT_HEIGHT_M || pz_max < 0.0 {
        return;
    }

    // Broadphase circle reject
    let bound = 0.34 + piece.bound_radius_xy();
    let bdx = piece.x - *robot.x;
    let bdy = piece.y - *robot.y;
    if bdx * bdx + bdy * bdy > bound * bound {
        return;
    }

    for (poly, _) in ROBOT_HULL_POLYS {
        resolve_robot_poly_vs_piece(robot, piece, &poly);
    }
}

fn resolve_robot_poly_vs_piece(
    robot: &mut BodyMotion<'_>,
    piece: &mut PieceBody,
    poly: &[(f64, f64); 4],
) {
    // Transform piece capsule endpoints into robot local (right, forward) frame
    let (s, c) = robot.heading.sin_cos();
    let to_local = |(wx, wy): (f64, f64)| {
        let rx = wx - *robot.x;
        let ry = wy - *robot.y;
        (rx * c + ry * s, -rx * s + ry * c)
    };
    let to_world = |(lr, lf): (f64, f64)| (*robot.x + lr * c - lf * s, *robot.y + lr * s + lf * c);

    let (wa, wb) = piece.capsule_endpoints();
    let la = to_local(wa);
    let lb = to_local(wb);

    let (p_seg, p_poly, inside_edge) = closest_segment_to_convex_poly(la, lb, poly);

    let (lnx, lny, pen, local_contact) = if let Some((nx, ny, depth)) = inside_edge {
        (nx, ny, piece.radius + depth, p_poly)
    } else {
        let dx = p_seg.0 - p_poly.0;
        let dy = p_seg.1 - p_poly.1;
        let dist_sq = dx * dx + dy * dy;
        if dist_sq >= piece.radius * piece.radius {
            return;
        }
        let dist = dist_sq.sqrt();
        if dist > 1e-9 {
            (dx / dist, dy / dist, piece.radius - dist, p_poly)
        } else {
            (0.0, 1.0, piece.radius, p_poly)
        }
    };

    // Normal in world frame pointing from robot -> piece
    let nx = lnx * c - lny * s;
    let ny = lnx * s + lny * c;
    let (cx, cy) = to_world(local_contact);

    let inv_mr = 1.0 / ROBOT_MASS_KG;
    let inv_ir = 1.0 / ROBOT_INERTIA_Z;
    let inv_mp = piece.inv_mass();
    let inv_ip = piece.inv_inertia_z();
    let inv_sum = inv_mr + inv_mp;

    // Mass-weighted positional separation (light piece moves ~98.5%, 14 lb robot ~1.5%)
    let corr_r = pen * (inv_mr / inv_sum);
    let corr_p = pen * (inv_mp / inv_sum);
    *robot.x -= nx * corr_r;
    *robot.y -= ny * corr_r;
    piece.x += nx * corr_p;
    piece.y += ny * corr_p;

    // Relative velocity at contact point (piece - robot)
    let (com_x, com_y) = robot.com_world();
    let rr_x = cx - com_x;
    let rr_y = cy - com_y;
    let rp_x = cx - piece.x;
    let rp_y = cy - piece.y;

    let (vx_com, vy_com) = robot.com_velocity();
    let vr_x = vx_com - *robot.omega * rr_y;
    let vr_y = vy_com + *robot.omega * rr_x;
    let vp_x = piece.vx - piece.omega_z * rp_y;
    let vp_y = piece.vy + piece.omega_z * rp_x;

    let rvx = vp_x - vr_x;
    let rvy = vp_y - vr_y;
    let vn = rvx * nx + rvy * ny;
    if vn >= 0.0 {
        return;
    }

    let rr_cross_n = rr_x * ny - rr_y * nx;
    let rp_cross_n = rp_x * ny - rp_y * nx;
    let denom_n = inv_sum + rr_cross_n * rr_cross_n * inv_ir + rp_cross_n * rp_cross_n * inv_ip;
    let jn = -(1.0 + PIECE_ROBOT_RESTITUTION) * vn / denom_n;

    // Apply normal impulse (+jn to piece, -jn to robot)
    robot.apply_world_impulse(-jn * nx, -jn * ny, cx, cy);
    piece.vx += jn * nx * inv_mp;
    piece.vy += jn * ny * inv_mp;
    piece.omega_z += rp_cross_n * jn * inv_ip;

    // Tip upright cups/pins when struck briskly by the robot bumper
    piece.apply_tipping_impulse(nx, ny, jn, ROBOT_BUMPER_HIT_Z);

    // Tangential Coulomb friction impulse
    let tx = -ny;
    let ty = nx;
    let (vx_com2, vy_com2) = robot.com_velocity();
    let vr_x2 = vx_com2 - *robot.omega * rr_y;
    let vr_y2 = vy_com2 + *robot.omega * rr_x;
    let vp_x2 = piece.vx - piece.omega_z * rp_y;
    let vp_y2 = piece.vy + piece.omega_z * rp_x;
    let vt = (vp_x2 - vr_x2) * tx + (vp_y2 - vr_y2) * ty;

    let rr_cross_t = rr_x * ty - rr_y * tx;
    let rp_cross_t = rp_x * ty - rp_y * tx;
    let denom_t = inv_sum + rr_cross_t * rr_cross_t * inv_ir + rp_cross_t * rp_cross_t * inv_ip;
    let jt = (-vt / denom_t).clamp(-PIECE_ROBOT_FRICTION * jn, PIECE_ROBOT_FRICTION * jn);

    robot.apply_world_impulse(-jt * tx, -jt * ty, cx, cy);
    piece.vx += jt * tx * inv_mp;
    piece.vy += jt * ty * inv_mp;
    piece.omega_z += rp_cross_t * jt * inv_ip;
}

fn resolve_piece_vs_piece(a: &mut PieceBody, b: &mut PieceBody) {
    // Broadphase XY & Z reject
    let r_sum_bound = a.bound_radius_xy() + b.bound_radius_xy();
    let dx0 = b.x - a.x;
    let dy0 = b.y - a.y;
    if dx0 * dx0 + dy0 * dy0 > r_sum_bound * r_sum_bound {
        return;
    }
    let (az_min, az_max) = a.z_bounds();
    let (bz_min, bz_max) = b.z_bounds();
    if az_max < bz_min || bz_max < az_min {
        return;
    }

    let (a0, a1) = a.capsule_endpoints();
    let (b0, b1) = b.capsule_endpoints();
    let (pa, pb) = closest_points_segments(a0, a1, b0, b1);

    let dx = pb.0 - pa.0;
    let dy = pb.1 - pa.1;
    let dist_sq = dx * dx + dy * dy;
    let r_sum = a.radius + b.radius;
    if dist_sq >= r_sum * r_sum {
        return;
    }

    let (nx, ny, dist) = if dist_sq > 1e-12 {
        let d = dist_sq.sqrt();
        (dx / d, dy / d, d)
    } else {
        (1.0, 0.0, 0.0)
    };
    let pen = r_sum - dist;

    let inv_ma = a.inv_mass();
    let inv_mb = b.inv_mass();
    let inv_ia = a.inv_inertia_z();
    let inv_ib = b.inv_inertia_z();
    let inv_sum = inv_ma + inv_mb;
    if inv_sum <= 0.0 {
        return;
    }

    // Mass-weighted positional separation
    let sep_a = pen * (inv_ma / inv_sum);
    let sep_b = pen * (inv_mb / inv_sum);
    a.x -= nx * sep_a;
    a.y -= ny * sep_a;
    b.x += nx * sep_b;
    b.y += ny * sep_b;

    let cx = pa.0 + nx * a.radius;
    let cy = pa.1 + ny * a.radius;
    let ra_x = cx - a.x;
    let ra_y = cy - a.y;
    let rb_x = cx - b.x;
    let rb_y = cy - b.y;

    let va_x = a.vx - a.omega_z * ra_y;
    let va_y = a.vy + a.omega_z * ra_x;
    let vb_x = b.vx - b.omega_z * rb_y;
    let vb_y = b.vy + b.omega_z * rb_x;

    let vn = (vb_x - va_x) * nx + (vb_y - va_y) * ny;
    if vn >= 0.0 {
        return;
    }

    let ra_cross_n = ra_x * ny - ra_y * nx;
    let rb_cross_n = rb_x * ny - rb_y * nx;
    let denom_n = inv_sum + ra_cross_n * ra_cross_n * inv_ia + rb_cross_n * rb_cross_n * inv_ib;
    let jn = -(1.0 + PIECE_PIECE_RESTITUTION) * vn / denom_n;

    a.vx -= jn * nx * inv_ma;
    a.vy -= jn * ny * inv_ma;
    a.omega_z -= ra_cross_n * jn * inv_ia;
    b.vx += jn * nx * inv_mb;
    b.vy += jn * ny * inv_mb;
    b.omega_z += rb_cross_n * jn * inv_ib;

    let hit_z = 0.5 * (az_min.max(bz_min) + az_max.min(bz_max));
    a.apply_tipping_impulse(-nx, -ny, jn, hit_z);
    b.apply_tipping_impulse(nx, ny, jn, hit_z);

    // Tangential friction
    let tx = -ny;
    let ty = nx;
    let va_x2 = a.vx - a.omega_z * ra_y;
    let va_y2 = a.vy + a.omega_z * ra_x;
    let vb_x2 = b.vx - b.omega_z * rb_y;
    let vb_y2 = b.vy + b.omega_z * rb_x;
    let vt = (vb_x2 - va_x2) * tx + (vb_y2 - va_y2) * ty;
    let ra_cross_t = ra_x * ty - ra_y * tx;
    let rb_cross_t = rb_x * ty - rb_y * tx;
    let denom_t = inv_sum + ra_cross_t * ra_cross_t * inv_ia + rb_cross_t * rb_cross_t * inv_ib;
    let jt = (-vt / denom_t).clamp(-PIECE_PIECE_FRICTION * jn, PIECE_PIECE_FRICTION * jn);

    a.vx -= jt * tx * inv_ma;
    a.vy -= jt * ty * inv_ma;
    a.omega_z -= ra_cross_t * jt * inv_ia;
    b.vx += jt * tx * inv_mb;
    b.vy += jt * ty * inv_mb;
    b.omega_z += rb_cross_t * jt * inv_ib;
}

fn resolve_piece_vs_walls(piece: &mut PieceBody) {
    let walls: [(f64, f64, f64); 4] = [
        (-1.0, 0.0, FIELD_HALF_M),
        (1.0, 0.0, FIELD_HALF_M),
        (0.0, -1.0, FIELD_HALF_M),
        (0.0, 1.0, FIELD_HALF_M),
    ];
    for (nx, ny, limit) in walls {
        let (a, b) = piece.capsule_endpoints();
        let pen_a = -(a.0 * nx + a.1 * ny) + piece.radius - limit;
        let pen_b = -(b.0 * nx + b.1 * ny) + piece.radius - limit;
        let (pen, pt) = if pen_a >= pen_b { (pen_a, a) } else { (pen_b, b) };
        if pen > 0.0 {
            let cx = pt.0 - nx * piece.radius;
            let cy = pt.1 - ny * piece.radius;
            apply_piece_static_contact(piece, nx, ny, pen, cx, cy);
        }
    }
}

fn resolve_piece_vs_goal(piece: &mut PieceBody, gx: f64, gy: f64, goal_top_m: f64) {
    let (pz_min, _) = piece.z_bounds();
    if pz_min > goal_top_m {
        return;
    }
    let bound = GOAL_HOUSING_HALF_M * 1.12 + piece.bound_radius_xy();
    let dx = piece.x - gx;
    let dy = piece.y - gy;
    if dx * dx + dy * dy > bound * bound {
        return;
    }

    let (a, b) = piece.capsule_endpoints();
    let oct = goal_octagon(gx, gy);

    // Find closest point between piece capsule spine and the 8 goal octagon edges
    let mut best_d2 = f64::INFINITY;
    let mut best_p_seg = a;
    let mut best_p_oct = oct[0];
    for k in 0..8 {
        let (ps, po) = closest_points_segments(a, b, oct[k], oct[(k + 1) % 8]);
        let d2 = (ps.0 - po.0).powi(2) + (ps.1 - po.1).powi(2);
        if d2 < best_d2 {
            best_d2 = d2;
            best_p_seg = ps;
            best_p_oct = po;
        }
    }

    // Check if the closest spine point is inside the octagon (all 8 edge half-spaces)
    let inside = (0..8).all(|k| {
        let e0 = oct[k];
        let e1 = oct[(k + 1) % 8];
        // Octagon vertices in `goal_octagon` are CCW: interior is to the left of e1 - e0
        (e1.0 - e0.0) * (best_p_seg.1 - e0.1) - (e1.1 - e0.1) * (best_p_seg.0 - e0.0) >= 0.0
    });

    if inside {
        let d = best_d2.sqrt();
        let (nx, ny) = if d > 1e-9 {
            ((best_p_oct.0 - best_p_seg.0) / d, (best_p_oct.1 - best_p_seg.1) / d)
        } else {
            let l = dx.hypot(dy).max(1e-6);
            (dx / l, dy / l)
        };
        apply_piece_static_contact(piece, nx, ny, piece.radius + d, best_p_oct.0, best_p_oct.1);
    } else if best_d2 < piece.radius * piece.radius {
        let d = best_d2.sqrt();
        let (nx, ny) = if d > 1e-9 {
            ((best_p_seg.0 - best_p_oct.0) / d, (best_p_seg.1 - best_p_oct.1) / d)
        } else {
            let l = dx.hypot(dy).max(1e-6);
            (dx / l, dy / l)
        };
        apply_piece_static_contact(piece, nx, ny, piece.radius - d, best_p_oct.0, best_p_oct.1);
    }
}

fn apply_piece_static_contact(
    piece: &mut PieceBody,
    nx: f64,
    ny: f64,
    pen: f64,
    cx: f64,
    cy: f64,
) {
    piece.x += nx * pen;
    piece.y += ny * pen;

    let rx = cx - piece.x;
    let ry = cy - piece.y;
    let vcx = piece.vx - piece.omega_z * ry;
    let vcy = piece.vy + piece.omega_z * rx;
    let vn = vcx * nx + vcy * ny;
    if vn >= 0.0 {
        return;
    }

    let inv_m = piece.inv_mass();
    let inv_i = piece.inv_inertia_z();
    let r_cross_n = rx * ny - ry * nx;
    let denom_n = inv_m + r_cross_n * r_cross_n * inv_i;
    let jn = -(1.0 + PIECE_WALL_RESTITUTION) * vn / denom_n;

    piece.vx += jn * nx * inv_m;
    piece.vy += jn * ny * inv_m;
    piece.omega_z += r_cross_n * jn * inv_i;

    let tx = -ny;
    let ty = nx;
    let vcx2 = piece.vx - piece.omega_z * ry;
    let vcy2 = piece.vy + piece.omega_z * rx;
    let vt = vcx2 * tx + vcy2 * ty;
    let r_cross_t = rx * ty - ry * tx;
    let denom_t = inv_m + r_cross_t * r_cross_t * inv_i;
    let jt = (-vt / denom_t).clamp(-PIECE_WALL_FRICTION * jn, PIECE_WALL_FRICTION * jn);

    piece.vx += jt * tx * inv_m;
    piece.vy += jt * ty * inv_m;
    piece.omega_z += r_cross_t * jt * inv_i;
}
