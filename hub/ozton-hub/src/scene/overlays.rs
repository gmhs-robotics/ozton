//! Shared anti-aliased field overlays: rounded footprints, swept arrows, dashed paths, and markers.
use crate::render3d::{draw_line_styled, draw_overlay_tri, draw_underlay_line, vec3, Color, Vec3};

pub(super) fn halo(alpha: f32) -> Color {
    Color::new(0.03, 0.04, 0.06, (alpha * 0.52).clamp(0.0, 0.60))
}

pub(super) fn stroke(a: Vec3, b: Vec3, width_px: f32, color: Color, with_halo: bool) {
    stroke_grad(a, b, width_px, color, color, with_halo);
}

pub(super) fn stroke_grad(a: Vec3, b: Vec3, width_px: f32, ca: Color, cb: Color, with_halo: bool) {
    if with_halo {
        let ha = halo(ca.a);
        let hb = halo(cb.a);
        draw_underlay_line(a, b, width_px + 2.1, ha, hb);
    }
    draw_line_styled(a, b, width_px, ca, cb);
}

/// Crisp camera-facing anti-aliased dot rendered via zero-length SDF capsule.
pub(super) fn dot(pos: Vec3, diameter_px: f32, color: Color, with_halo: bool) {
    if with_halo {
        let h = halo(color.a.max(0.85));
        draw_underlay_line(pos, pos, diameter_px + 2.6, h, h);
    }
    draw_line_styled(pos, pos, diameter_px, color, color);
}

/// Flat swept-dart chevron head in the plane spanned by `right` and `forward`.
/// Draws a subtle outer-only dark rim behind the bright fill to stay crisp over any surface.
pub(super) fn dart_head(
    tip: Vec3,
    forward: Vec3,
    right: Vec3,
    length: f32,
    half_width: f32,
    color: Color,
    filled: bool,
) {
    let base = tip - forward * length;
    let left_wing = base - right * half_width;
    let right_wing = base + right * half_width;
    let notch = base + forward * (length * 0.28);

    if filled {
        // Outer dark rim slightly larger than the fill so edges pop against bright CAD metal.
        let rim = length * 0.09;
        let r_tip = tip + forward * rim;
        let r_left = left_wing - right * (rim * 1.15) - forward * (rim * 0.7);
        let r_right = right_wing + right * (rim * 1.15) - forward * (rim * 0.7);
        let r_notch = notch - forward * (rim * 0.55);
        let rim_col = halo(color.a.max(0.7));
        draw_overlay_tri(r_tip, r_left, r_notch, rim_col);
        draw_overlay_tri(r_tip, r_notch, r_right, rim_col);

        let fill = Color {
            a: (color.a * 0.90).clamp(0.0, 1.0),
            ..color
        };
        draw_overlay_tri(tip, left_wing, notch, fill);
        draw_overlay_tri(tip, notch, right_wing, fill);
    }

    let edge_w = 1.15;
    let edge_col = Color {
        a: color.a.clamp(0.0, 1.0),
        ..color
    };
    draw_line_styled(tip, left_wing, edge_w, edge_col, edge_col);
    draw_line_styled(left_wing, notch, edge_w, edge_col, edge_col);
    draw_line_styled(notch, right_wing, edge_w, edge_col, edge_col);
    draw_line_styled(right_wing, tip, edge_w, edge_col, edge_col);
}

/// Clean planar vector arrow with haloed shaft and proportionally sized swept-dart head.
pub(super) fn arrow(start: Vec3, end: Vec3, width_px: f32, head_len_max: f32, color: Color) {
    let delta = end - start;
    let len = delta.length();
    if len < 1e-4 {
        return;
    }
    let forward = delta / len;
    let mut right = forward.cross(Vec3::Y);
    if right.length_squared() < 1e-6 {
        right = vec3(1.0, 0.0, 0.0);
    } else {
        right = right.normalize();
    }
    let head_len = head_len_max.min(len * 0.45);
    let head_hw = head_len * 0.58;
    let shaft_end = end - forward * (head_len * 0.72);
    if len > head_len * 0.78 {
        stroke(start, shaft_end, width_px, color, true);
    }
    dart_head(end, forward, right, head_len, head_hw, color, true);
}

/// Rounded-rectangle robot footprint + sleek front-edge accent + swept heading dart.
/// `project(right_m, forward_m)` maps local robot planar offsets into world space at height `h`.
#[allow(clippy::too_many_arguments)]
pub(super) fn footprint(
    project: impl Fn(f32, f32) -> Vec3,
    center_right: f32,
    center_forward: f32,
    half_w: f32,
    half_l: f32,
    color: Color,
    primary: bool,
) {
    let radius = 0.022_f32.min(half_w * 0.28).min(half_l * 0.28);
    let per_corner = 5usize;
    let corners = [
        (
            center_right + half_w - radius,
            center_forward + half_l - radius,
            0.0_f32,
        ),
        (
            center_right - half_w + radius,
            center_forward + half_l - radius,
            std::f32::consts::FRAC_PI_2,
        ),
        (
            center_right - half_w + radius,
            center_forward - half_l + radius,
            std::f32::consts::PI,
        ),
        (
            center_right + half_w - radius,
            center_forward - half_l + radius,
            std::f32::consts::PI * 1.5,
        ),
    ];
    let mut pts = Vec::with_capacity(corners.len() * (per_corner + 1));
    for (cx, cy, start_a) in corners {
        for step in 0..=per_corner {
            let t = step as f32 / per_corner as f32;
            let a = start_a + t * std::f32::consts::FRAC_PI_2;
            pts.push(project(cx + radius * a.cos(), cy + radius * a.sin()));
        }
    }

    let edge_w = if primary { 1.5 } else { 1.25 };
    let edge_col = Color {
        a: if primary {
            color.a * 0.80
        } else {
            color.a * 0.68
        },
        ..color
    };
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        stroke(a, b, edge_w, edge_col, primary);
    }

    // Highlight the front straight edge so robot facing reads immediately from every angle.
    if primary {
        let fl = project(center_right - half_w + radius, center_forward + half_l);
        let fr = project(center_right + half_w - radius, center_forward + half_l);
        stroke(fl, fr, 2.6, color, true);
    }

    // Sleek swept-dart heading indicator aligned with the geometric center forward axis.
    let front_mid = project(center_right, center_forward + half_l);
    let forward_dir =
        (project(center_right, center_forward + half_l + 1.0) - front_mid).normalize_or_zero();
    let right_dir =
        (project(center_right + 1.0, center_forward + half_l) - front_mid).normalize_or_zero();
    if forward_dir.length_squared() < 0.5 || right_dir.length_squared() < 0.5 {
        return;
    }

    let (gap, head_len, head_hw) = if primary {
        (0.016, 0.082, 0.042)
    } else {
        (0.012, 0.064, 0.032)
    };
    let stem_end = front_mid + forward_dir * (gap + head_len * 0.28);
    let tip = front_mid + forward_dir * (gap + head_len);
    stroke(
        front_mid,
        stem_end,
        if primary { 2.2 } else { 1.5 },
        color,
        primary,
    );
    dart_head(
        tip,
        forward_dir,
        right_dir,
        head_len,
        head_hw,
        color,
        primary,
    );
}

/// Center-of-rotation (origin) and geometric center markers with smooth connector.
pub(super) fn center_markers(origin: Vec3, center: Vec3, show_offset: bool) {
    let white = Color::new(0.95, 0.96, 0.98, 0.96);
    let gold = Color::new(0.96, 0.77, 0.09, 0.98);
    if show_offset {
        stroke(origin, center, 1.8, gold, true);
        dot(origin, 7.5, gold, true);
        dot(origin, 3.0, Color::new(0.08, 0.08, 0.10, 0.95), false);
    }
    dot(center, 7.5, white, true);
    dot(center, 3.0, Color::new(0.10, 0.11, 0.14, 0.90), false);
}

/// Smooth ringed target disc lying flat on the field (waypoints, endpoints, MCL candidate).
pub(super) fn target_ring(center: Vec3, radius_m: f32, color: Color) {
    const SEGS: usize = 28;
    let fill = Color {
        a: (color.a * 0.16).clamp(0.0, 0.28),
        ..color
    };
    for i in 0..SEGS {
        let a0 = i as f32 * std::f32::consts::TAU / SEGS as f32;
        let a1 = (i + 1) as f32 * std::f32::consts::TAU / SEGS as f32;
        let p0 = center + vec3(a0.cos() * radius_m, 0.0, a0.sin() * radius_m);
        let p1 = center + vec3(a1.cos() * radius_m, 0.0, a1.sin() * radius_m);
        draw_overlay_tri(center, p0, p1, fill);
        stroke(p0, p1, 1.6, color, true);
    }
    dot(center, 6.0, color, true);
}

/// Smooth covariance ellipse with soft translucent interior fill.
pub(super) fn ellipse(center: Vec3, r1: f32, r2: f32, angle_rad: f32, color: Color) {
    const SEGS: usize = 64;
    let (sa, ca) = angle_rad.sin_cos();
    let pt = |i: usize| {
        let t = i as f32 * std::f32::consts::TAU / SEGS as f32;
        let x = r1 * t.cos() * ca - r2 * t.sin() * sa;
        let y = r1 * t.cos() * sa + r2 * t.sin() * ca;
        center + vec3(x, 0.0, -y)
    };
    let fill = Color {
        a: (color.a * 0.10).clamp(0.0, 0.16),
        ..color
    };
    let ring = Color {
        a: (color.a * 0.80).clamp(0.0, 0.90),
        ..color
    };
    for i in 0..SEGS {
        let p0 = pt(i);
        let p1 = pt(i + 1);
        draw_overlay_tri(center, p0, p1, fill);
        stroke(p0, p1, 1.5, ring, true);
    }
}

/// Uniform arc-length dashed polyline with smooth rounded capsule pills.
pub(super) fn dashed_polyline(
    points: &[Vec3],
    dash_m: f32,
    gap_m: f32,
    width_px: f32,
    color: Color,
) {
    const EPS: f32 = 1e-5;
    let period = (dash_m + gap_m).max(1e-4);
    let mut dist = 0.0_f32;
    for pair in points.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let seg_len = a.distance(b);
        if seg_len < EPS {
            continue;
        }
        let mut s = 0.0_f32;
        while s + EPS < seg_len {
            let phase = (dist + s).rem_euclid(period);
            if phase + EPS < dash_m {
                let take = (dash_m - phase).min(seg_len - s);
                if take > EPS {
                    let p0 = a.lerp(b, s / seg_len);
                    let p1 = a.lerp(b, (s + take) / seg_len);
                    stroke(p0, p1, width_px, color, true);
                }
                s += take.max(EPS);
            } else {
                let skip = if phase >= period - EPS {
                    0.0
                } else {
                    period - phase
                };
                s += skip.max(EPS).min(seg_len - s);
            }
        }
        dist += seg_len;
    }
}

/// Live measured rangefinder beam with gradient opacity and crisp impact marker.
pub(super) fn range_beam(origin: Vec3, endpoint: Vec3, color: Color) {
    let start_col = Color {
        a: (color.a * 0.50).clamp(0.0, 1.0),
        ..color
    };
    let end_col = Color {
        a: (color.a * 0.96).clamp(0.0, 1.0),
        ..color
    };
    stroke_grad(origin, endpoint, 2.2, start_col, end_col, true);
    dot(origin, 5.5, start_col, true);
    dot(endpoint, 8.0, end_col, true);
    dot(endpoint, 3.2, Color::new(0.98, 0.99, 1.0, 0.92), false);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render3d::{set_camera, take_scene_pass, Camera3D, Effects};

    #[test]
    fn footprint_centers_heading_dart_on_offset_geometry() {
        set_camera(&Camera3D::default(), Effects::default());
        let off_r = 0.04_f32;
        let off_f = 0.06_f32;
        let half_w = 0.17_f32;
        let half_l = 0.18_f32;
        footprint(
            |r, f| vec3(r, 0.01, -f),
            off_r,
            off_f,
            half_w,
            half_l,
            Color::new(0.95, 0.96, 0.98, 1.0),
            true,
        );
        let pass = take_scene_pass().unwrap();
        assert!(
            !pass.overlay_tris.is_empty(),
            "primary dart should be filled"
        );
        assert!(
            !pass.underlay_lines.is_empty(),
            "primary outline should emit halo"
        );
        // Every dart rim/fill vertex should stay centered around X = off_r and ahead of front bumper.
        let front_z = -(off_f + half_l);
        for v in &pass.overlay_tris {
            assert!(
                v.pos[2] < front_z,
                "dart vertex {} should sit in front of bumper {}",
                v.pos[2],
                front_z
            );
        }
        let min_x = pass
            .overlay_tris
            .iter()
            .map(|v| v.pos[0])
            .fold(f32::INFINITY, f32::min);
        let max_x = pass
            .overlay_tris
            .iter()
            .map(|v| v.pos[0])
            .fold(f32::NEG_INFINITY, f32::max);
        let center_x = 0.5 * (min_x + max_x);
        assert!(
            (center_x - off_r).abs() < 1e-4,
            "dart center {center_x} should match center_right {off_r}"
        );
    }

    #[test]
    fn dashed_polyline_produces_even_arc_length_capsules() {
        set_camera(&Camera3D::default(), Effects::default());
        let pts = [
            vec3(0.0, 0.05, 0.0),
            vec3(0.05, 0.05, 0.0),
            vec3(0.20, 0.05, 0.0),
            vec3(0.40, 0.05, 0.0),
        ];
        dashed_polyline(&pts, 0.05, 0.05, 2.0, Color::new(1.0, 1.0, 1.0, 1.0));
        let pass = take_scene_pass().unwrap();
        // 0.40 m with 0.05 dash / 0.05 gap => 4 dashes (the 0.05+0.15 boundary splits dash 2 across vertex 1,
        // wait: [0.00..0.05], [0.10..0.15], [0.20..0.25], [0.30..0.35]).
        assert_eq!(pass.lines.len(), 4);
        assert_eq!(pass.underlay_lines.len(), 4);
    }

    #[test]
    fn dot_and_range_beam_emit_zero_length_caps_and_gradients() {
        set_camera(&Camera3D::default(), Effects::default());
        let a = vec3(0.0, 0.1, 0.0);
        let b = vec3(0.5, 0.1, 0.0);
        range_beam(a, b, Color::new(0.33, 0.80, 0.91, 1.0));
        let pass = take_scene_pass().unwrap();
        let beam = &pass.lines[0];
        assert!(
            beam.color_b[3] > beam.color_a[3],
            "beam should brighten toward hit"
        );
        assert!(
            pass.lines
                .iter()
                .any(|s| s.a == b.to_array() && s.b == b.to_array()),
            "endpoint should render as zero-length AA circle"
        );
    }
}
