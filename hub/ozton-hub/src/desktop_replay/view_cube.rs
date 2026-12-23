//! Onshape-style rounded 3D view cube rendered in GPUI canvas with projected labels.
use std::{
    f32::consts::{FRAC_PI_2, PI, TAU},
    sync::LazyLock,
};

use gpui::{
    canvas, div, point, prelude::*, px, rgb, size, Bounds, Div, PathBuilder, Point, Rgba,
    SharedString, TransformationMatrix,
};

use super::{
    navigation::{pick, FACES},
    Replay, Vec3,
};
use crate::theme::Palette;

pub(crate) const WIDGET_SIZE: f32 = 112.0;
const CENTER: f32 = WIDGET_SIZE * 0.5;
const UNIT: f32 = 22.0;

// Rounded cube parameters: Minkowski sum of [-CORE, CORE]^3 with sphere of RADIUS.
const CORE: f32 = 0.72;
const RADIUS: f32 = 0.28;
const SHELL_SEG: usize = 4;

const PANEL_HALF: f32 = 0.68;
const PANEL_CORNER_R: f32 = 0.19;
const CORNER_DISC_ANGLE: f32 = 0.58; // ~33° cap on corner sphere so it never overhangs silhouette
const LABEL_BOX: f32 = 44.0;

const AXIS_ORIGIN: f32 = -0.98;
const AXIS_LEN: f32 = 2.16;

const ARROW_RADIUS: f32 = 48.0;
const ARROW_HALF_BASE: f32 = 5.0;
const ARROW_HEIGHT: f32 = 6.0;
const ARROW_HIT_HALF: f32 = 10.0;

const ARROWS: [(i8, i8, f32, f32); 4] = [
    (0, 1, 0.0, -ARROW_RADIUS),  // Up (pitch +90°)
    (0, -1, 0.0, ARROW_RADIUS),  // Down (pitch -90°)
    (-1, 0, -ARROW_RADIUS, 0.0), // Left
    (1, 0, ARROW_RADIUS, 0.0),   // Right
];

/// Interactive region on the view cube widget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CubeHit {
    /// Face (1 nonzero), edge (2 nonzero), or corner (3 nonzero) orientation vector.
    Target([i8; 3]),
    /// Cardinal orbit arrow `(horizontal, vertical)`.
    Arrow(i8, i8),
}

struct ShellPoly {
    pts: [Vec3; 4],
    len: usize,
    normal: Vec3,
    center: Vec3,
}

impl ShellPoly {
    fn new(pts: &[Vec3]) -> Self {
        let len = pts.len();
        let mut buf = [Vec3::ZERO; 4];
        let mut center = Vec3::ZERO;
        for (i, &p) in pts.iter().enumerate() {
            buf[i] = p;
            center += p;
        }
        center /= len as f32;
        Self {
            pts: buf,
            len,
            normal: Vec3::ZERO,
            center,
        }
    }

    fn with_normal(mut self, normal: Vec3) -> Self {
        self.normal = normal.normalize();
        self
    }
}

static SHELL_MESH: LazyLock<Vec<ShellPoly>> = LazyLock::new(build_shell_mesh);

fn build_shell_mesh() -> Vec<ShellPoly> {
    let mut polys = Vec::with_capacity(6 + 12 * SHELL_SEG + 8 * SHELL_SEG * SHELL_SEG);
    // 6 flat faces
    for (normal, ..) in FACES {
        let (a, b) = face_tangent_basis(normal);
        let pts = [
            normal + (-a - b) * CORE,
            normal + (a - b) * CORE,
            normal + (a + b) * CORE,
            normal + (-a + b) * CORE,
        ];
        polys.push(ShellPoly::new(&pts).with_normal(normal));
    }
    // 12 quarter-cylinder edge bevels
    for axis in 0..3 {
        let u_ax = (axis + 1) % 3;
        let v_ax = (axis + 2) % 3;
        let t_dir = Vec3::from_array(unit_axis(axis));
        let u_dir = Vec3::from_array(unit_axis(u_ax));
        let v_dir = Vec3::from_array(unit_axis(v_ax));
        for su in [-1.0_f32, 1.0] {
            for sv in [-1.0_f32, 1.0] {
                let base = u_dir * (su * CORE) + v_dir * (sv * CORE);
                for s in 0..SHELL_SEG {
                    let a0 = (s as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                    let a1 = ((s + 1) as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                    let n0 = u_dir * (su * a0.cos()) + v_dir * (sv * a0.sin());
                    let n1 = u_dir * (su * a1.cos()) + v_dir * (sv * a1.sin());
                    let pts = [
                        base + n0 * RADIUS - t_dir * CORE,
                        base + n0 * RADIUS + t_dir * CORE,
                        base + n1 * RADIUS + t_dir * CORE,
                        base + n1 * RADIUS - t_dir * CORE,
                    ];
                    polys.push(ShellPoly::new(&pts).with_normal(n0 + n1));
                }
            }
        }
    }
    // 8 eighth-sphere corners
    for sx in [-1.0_f32, 1.0] {
        for sy in [-1.0_f32, 1.0] {
            for sz in [-1.0_f32, 1.0] {
                let base = Vec3::new(sx * CORE, sy * CORE, sz * CORE);
                let sphere_pt = |phi: f32, theta: f32| {
                    let n = Vec3::new(
                        sx * phi.cos() * theta.cos(),
                        sy * phi.sin(),
                        sz * phi.cos() * theta.sin(),
                    );
                    (base + n * RADIUS, n)
                };
                for i in 0..SHELL_SEG {
                    let p0 = (i as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                    let p1 = ((i + 1) as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                    let pole = i + 1 == SHELL_SEG;
                    for j in 0..SHELL_SEG {
                        let t0 = (j as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                        let t1 = ((j + 1) as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                        let (v00, n00) = sphere_pt(p0, t0);
                        let (v01, n01) = sphere_pt(p0, t1);
                        let (v10, n10) = sphere_pt(p1, t0);
                        if pole {
                            polys.push(
                                ShellPoly::new(&[v00, v01, v10]).with_normal(n00 + n01 + n10),
                            );
                        } else {
                            let (v11, n11) = sphere_pt(p1, t1);
                            polys.push(
                                ShellPoly::new(&[v00, v01, v11, v10])
                                    .with_normal(n00 + n01 + n11 + n10),
                            );
                        }
                    }
                }
            }
        }
    }
    polys
}

fn unit_axis(axis: usize) -> [f32; 3] {
    let mut a = [0.0; 3];
    a[axis] = 1.0;
    a
}

fn face_tangent_basis(normal: Vec3) -> (Vec3, Vec3) {
    let a = if normal.x.abs() > 0.5 {
        Vec3::Z
    } else {
        Vec3::X
    };
    let b = a.cross(normal);
    (a, b)
}

/// Reading-order `(u_right, v_down)` axes on each face so labels match the snapped view upright.
fn face_label_basis(normal: Vec3) -> (Vec3, Vec3) {
    if normal.x > 0.5 {
        (Vec3::NEG_Z, Vec3::NEG_Y) // Right
    } else if normal.x < -0.5 {
        (Vec3::Z, Vec3::NEG_Y) // Left
    } else if normal.y > 0.5 {
        (Vec3::X, Vec3::Z) // Top
    } else if normal.y < -0.5 {
        (Vec3::X, Vec3::NEG_Z) // Bottom
    } else if normal.z > 0.5 {
        (Vec3::X, Vec3::NEG_Y) // Front
    } else {
        (Vec3::NEG_X, Vec3::NEG_Y) // Back
    }
}

fn rounded_panel_points(normal: Vec3) -> [Vec3; 20] {
    let (a, b) = face_tangent_basis(normal);
    let s = PANEL_HALF - PANEL_CORNER_R;
    let corners = [
        (-s, -s, PI),
        (s, -s, -FRAC_PI_2),
        (s, s, 0.0),
        (-s, s, FRAC_PI_2),
    ];
    let mut out = [Vec3::ZERO; 20];
    let mut idx = 0;
    for (cx, cy, start) in corners {
        for k in 0..5 {
            let angle = start + (k as f32 / 4.0) * FRAC_PI_2;
            let x = cx + PANEL_CORNER_R * angle.cos();
            let y = cy + PANEL_CORNER_R * angle.sin();
            out[idx] = normal * 1.001 + a * x + b * y;
            idx += 1;
        }
    }
    out
}

fn corner_disc_points(sx: f32, sy: f32, sz: f32) -> ([Vec3; 16], Vec3) {
    let normal = Vec3::new(sx, sy, sz).normalize();
    let corner_center = Vec3::new(sx * CORE, sy * CORE, sz * CORE);
    let t1 = normal.cross(Vec3::Y).normalize();
    let t2 = normal.cross(t1).normalize();
    let r = RADIUS + 0.004;
    let (sin_a, cos_a) = CORNER_DISC_ANGLE.sin_cos();
    let mut out = [Vec3::ZERO; 16];
    for (i, slot) in out.iter_mut().enumerate() {
        let angle = (i as f32 / 16.0) * TAU;
        let dir = normal * cos_a + (t1 * angle.cos() + t2 * angle.sin()) * sin_a;
        *slot = corner_center + dir * r;
    }
    (out, normal)
}

fn scale_rgb(mut c: Rgba, factor: f32) -> Rgba {
    c.r = (c.r * factor).clamp(0.0, 1.0);
    c.g = (c.g * factor).clamp(0.0, 1.0);
    c.b = (c.b * factor).clamp(0.0, 1.0);
    c
}

fn blend_rgb(a: Rgba, b: Rgba, t: f32) -> Rgba {
    let u = 1.0 - t;
    Rgba {
        r: a.r * u + b.r * t,
        g: a.g * u + b.g * t,
        b: a.b * u + b.b * t,
        a: a.a * u + b.a * t,
    }
}

fn with_alpha(mut c: Rgba, a: f32) -> Rgba {
    c.a = a;
    c
}

fn fill_poly(
    w: &mut gpui::Window,
    origin: Point<gpui::Pixels>,
    pts: &[Point<gpui::Pixels>],
    fill: Rgba,
    stroke_px: f32,
) {
    if pts.len() < 3 {
        return;
    }
    let mut path = PathBuilder::fill();
    path.move_to(origin + pts[0]);
    for &p in &pts[1..] {
        path.line_to(origin + p);
    }
    path.close();
    if let Ok(built) = path.build() {
        w.paint_path(built, fill);
    }
    if stroke_px > 0.0 {
        let mut stroke = PathBuilder::stroke(px(stroke_px));
        stroke.move_to(origin + pts[0]);
        for &p in &pts[1..] {
            stroke.line_to(origin + p);
        }
        stroke.close();
        if let Ok(built) = stroke.build() {
            w.paint_path(built, fill);
        }
    }
}

fn stroke_poly(
    w: &mut gpui::Window,
    origin: Point<gpui::Pixels>,
    pts: &[Point<gpui::Pixels>],
    color: Rgba,
    width: f32,
) {
    if pts.len() < 3 {
        return;
    }
    let mut stroke = PathBuilder::stroke(px(width));
    stroke.move_to(origin + pts[0]);
    for &p in &pts[1..] {
        stroke.line_to(origin + p);
    }
    stroke.close();
    if let Ok(built) = stroke.build() {
        w.paint_path(built, color);
    }
}

fn label_svg(label: &'static str) -> (SharedString, Vec<u8>) {
    let font = crate::theme::ui_font();
    let key = SharedString::from(format!("ozton-view-cube-label/{label}"));
    let svg = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 44 44" width="44" height="44"><text x="22" y="25.3" text-anchor="middle" font-family="{font}, sans-serif" font-size="9.5" font-weight="600" fill="black">{label}</text></svg>"#
    );
    (key, svg.into_bytes())
}

fn label_assets() -> &'static [(SharedString, Vec<u8>); 6] {
    static ASSETS: LazyLock<[(SharedString, Vec<u8>); 6]> = LazyLock::new(|| {
        [
            label_svg(FACES[0].1),
            label_svg(FACES[1].1),
            label_svg(FACES[2].1),
            label_svg(FACES[3].1),
            label_svg(FACES[4].1),
            label_svg(FACES[5].1),
        ]
    });
    &ASSETS
}

fn dir_to_i8(v: Vec3) -> [i8; 3] {
    [
        if v.x.abs() > 0.1 {
            v.x.signum() as i8
        } else {
            0
        },
        if v.y.abs() > 0.1 {
            v.y.signum() as i8
        } else {
            0
        },
        if v.z.abs() > 0.1 {
            v.z.signum() as i8
        } else {
            0
        },
    ]
}

impl Replay {
    pub(crate) fn cube_hit(&self, offset: emath::Vec2) -> Option<CubeHit> {
        for (h, v, ax, ay) in ARROWS {
            if (offset.x - ax).abs() <= ARROW_HIT_HALF && (offset.y - ay).abs() <= ARROW_HIT_HALF {
                return Some(CubeHit::Arrow(h, v));
            }
        }
        let (right, up) = self.axes();
        let eye = right.cross(up);
        let dir = pick((right * offset.x - up * offset.y) / UNIT, eye)?;
        Some(CubeHit::Target(dir_to_i8(dir)))
    }

    pub(crate) fn cube(&self, p: Palette, hover: Option<CubeHit>) -> Div {
        let (right, up) = self.axes();
        let eye = right.cross(up);
        let dark = p.deep.r < 0.5;
        let shell_base = if dark { rgb(0x8e9197) } else { rgb(0xb8bec8) };
        let panel_base = if dark { rgb(0x26282c) } else { rgb(0xf4f6f9) };
        let corner_base = if dark { rgb(0x26282c) } else { rgb(0xdce1e8) };
        let arrow_base = if dark { rgb(0x8e9197) } else { rgb(0x6b7280) };
        let label_color = if dark { rgb(0xececee) } else { rgb(0x1b1f26) };
        let axis_colors = if dark {
            [rgb(0xe25d68), rgb(0x549af6), rgb(0x6bbd72)]
        } else {
            [rgb(0xd43c47), rgb(0x1f64e0), rgb(0x218739)]
        };
        let project = move |v: Vec3| {
            point(
                px(CENTER + v.dot(right) * UNIT),
                px(CENTER - v.dot(up) * UNIT),
            )
        };
        let light = (right * -0.35 + up * 0.65 + eye * 0.67).normalize();
        let labels = label_assets();

        div().relative().size(px(WIDGET_SIZE)).child(
            canvas(
                |_, _, _| (),
                move |bounds, _, w, cx| {
                    let origin = bounds.origin;

                    // 1. Rounded gray cube shell (backface-culled, painter-sorted).
                    let mut visible: Vec<(f32, &ShellPoly)> = SHELL_MESH
                        .iter()
                        .filter(|poly| poly.normal.dot(eye) > -0.02)
                        .map(|poly| (poly.center.dot(eye), poly))
                        .collect();
                    visible.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let mut scratch = [Point::default(); 4];
                    for (_, poly) in visible {
                        let ndl = poly.normal.dot(light).clamp(0.0, 1.0);
                        let shade = 0.85 + 0.17 * ndl;
                        for i in 0..poly.len {
                            scratch[i] = project(poly.pts[i]);
                        }
                        fill_poly(
                            w,
                            origin,
                            &scratch[..poly.len],
                            scale_rgb(shell_base, shade),
                            0.55,
                        );
                    }

                    // 2. Highlight hovered edge bevel strip.
                    if let Some(CubeHit::Target(edge)) = hover {
                        let nonzero = edge.iter().filter(|&&c| c != 0).count();
                        if nonzero == 2 {
                            let axes: Vec<usize> = (0..3).filter(|&i| edge[i] != 0).collect();
                            let t_ax = (0..3).find(|&i| edge[i] == 0).unwrap();
                            let u_dir = Vec3::from_array(unit_axis(axes[0]));
                            let v_dir = Vec3::from_array(unit_axis(axes[1]));
                            let t_dir = Vec3::from_array(unit_axis(t_ax));
                            let su = edge[axes[0]] as f32;
                            let sv = edge[axes[1]] as f32;
                            let base = u_dir * (su * CORE) + v_dir * (sv * CORE);
                            let hi = with_alpha(p.accent, 0.52);
                            for s in 0..SHELL_SEG {
                                let a0 = (s as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                                let a1 = ((s + 1) as f32 / SHELL_SEG as f32) * FRAC_PI_2;
                                let n0 = u_dir * (su * a0.cos()) + v_dir * (sv * a0.sin());
                                let n1 = u_dir * (su * a1.cos()) + v_dir * (sv * a1.sin());
                                if (n0 + n1).dot(eye) <= 0.0 {
                                    continue;
                                }
                                let pts = [
                                    project(base + n0 * (RADIUS + 0.004) - t_dir * 0.58),
                                    project(base + n0 * (RADIUS + 0.004) + t_dir * 0.58),
                                    project(base + n1 * (RADIUS + 0.004) + t_dir * 0.58),
                                    project(base + n1 * (RADIUS + 0.004) - t_dir * 0.58),
                                ];
                                fill_poly(w, origin, &pts, hi, 0.35);
                            }
                        }
                    }

                    // 3. Dark rounded-square face panels.
                    for (normal, ..) in FACES {
                        if normal.dot(eye) < 0.001 {
                            continue;
                        }
                        let pts = rounded_panel_points(normal).map(project);
                        let is_hover = hover == Some(CubeHit::Target(dir_to_i8(normal)));
                        let fill = if is_hover {
                            blend_rgb(panel_base, p.accent, 0.28)
                        } else {
                            panel_base
                        };
                        fill_poly(w, origin, &pts, fill, 0.0);
                        if is_hover {
                            stroke_poly(w, origin, &pts, with_alpha(p.accent, 0.85), 1.15);
                        }
                    }

                    // 4. Dark circular corner button discs.
                    for sx in [-1.0_f32, 1.0] {
                        for sy in [-1.0_f32, 1.0] {
                            for sz in [-1.0_f32, 1.0] {
                                let (pts3d, normal) = corner_disc_points(sx, sy, sz);
                                if normal.dot(eye) < 0.06 {
                                    continue;
                                }
                                let pts = pts3d.map(project);
                                let tag = [sx as i8, sy as i8, sz as i8];
                                let is_hover = hover == Some(CubeHit::Target(tag));
                                let fill = if is_hover {
                                    blend_rgb(corner_base, p.accent, 0.45)
                                } else {
                                    corner_base
                                };
                                fill_poly(w, origin, &pts, fill, 0.0);
                                if is_hover {
                                    stroke_poly(w, origin, &pts, with_alpha(p.accent, 0.9), 1.0);
                                }
                            }
                        }
                    }

                    // 5. Affine-projected SVG face labels matching the 3D face plane.
                    let scale_factor = w.scale_factor();
                    for (idx, (normal, ..)) in FACES.iter().enumerate() {
                        let depth = normal.dot(eye);
                        if depth < 0.08 {
                            continue;
                        }
                        let alpha = ((depth - 0.08) / 0.22).clamp(0.0, 1.0);
                        let (u3, v3) = face_label_basis(*normal);
                        let su = (u3.dot(right), -u3.dot(up));
                        let sv = (v3.dot(right), -v3.dot(up));
                        let center = origin + project(*normal * 1.005);
                        let label_bounds = Bounds {
                            origin: point(
                                center.x - px(LABEL_BOX * 0.5),
                                center.y - px(LABEL_BOX * 0.5),
                            ),
                            size: size(px(LABEL_BOX), px(LABEL_BOX)),
                        };
                        let center_scaled = center.scale(scale_factor);
                        let linear = TransformationMatrix {
                            rotation_scale: [[su.0, sv.0], [su.1, sv.1]],
                            translation: [0.0, 0.0],
                        };
                        let transform = TransformationMatrix::unit()
                            .translate(center_scaled)
                            .compose(linear)
                            .translate(center.scale(-scale_factor));
                        let (ref path_key, ref svg_bytes) = labels[idx];
                        let _ = w.paint_svg(
                            label_bounds,
                            path_key.clone(),
                            Some(svg_bytes.as_slice()),
                            transform,
                            with_alpha(label_color, alpha).into(),
                            cx,
                        );
                    }

                    // 6. RGB coordinate axis triad anchored at the minimum corner.
                    let triad_origin = Vec3::splat(AXIS_ORIGIN);
                    for (dir, color) in [
                        (Vec3::X, axis_colors[0]),
                        (Vec3::Y, axis_colors[1]),
                        (Vec3::Z, axis_colors[2]),
                    ] {
                        let p0 = origin + project(triad_origin);
                        let p1 = origin + project(triad_origin + dir * AXIS_LEN);
                        let mut line = PathBuilder::stroke(px(1.2));
                        line.move_to(p0);
                        line.line_to(p1);
                        if let Ok(built) = line.build() {
                            w.paint_path(built, with_alpha(color, 0.78));
                        }
                    }

                    // 7. Four triangular orbit arrows around the cube.
                    for (h, v, ax, ay) in ARROWS {
                        let (dx, dy) = (h as f32, -v as f32);
                        let (px_dir, py_dir) = (-dy, dx);
                        let cx_pt = px(CENTER + ax);
                        let cy_pt = px(CENTER + ay);
                        let tip = point(
                            cx_pt + px(dx * ARROW_HEIGHT * 0.55),
                            cy_pt + px(dy * ARROW_HEIGHT * 0.55),
                        );
                        let b0 = point(
                            cx_pt - px(dx * ARROW_HEIGHT * 0.45) + px(px_dir * ARROW_HALF_BASE),
                            cy_pt - px(dy * ARROW_HEIGHT * 0.45) + px(py_dir * ARROW_HALF_BASE),
                        );
                        let b1 = point(
                            cx_pt - px(dx * ARROW_HEIGHT * 0.45) - px(px_dir * ARROW_HALF_BASE),
                            cy_pt - px(dy * ARROW_HEIGHT * 0.45) - px(py_dir * ARROW_HALF_BASE),
                        );
                        let color = if hover == Some(CubeHit::Arrow(h, v)) {
                            p.text
                        } else {
                            arrow_base
                        };
                        fill_poly(w, origin, &[tip, b0, b1], color, 0.0);
                    }
                },
            )
            .absolute()
            .size_full(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_labels_are_right_handed_and_upright_when_snapped() {
        let mut view = Replay::default();
        for (normal, ..) in FACES {
            let (u, v_down) = face_label_basis(normal);
            assert!(
                u.cross(-v_down).abs_diff_eq(normal, 1e-5),
                "mirrored label basis for {normal:?}"
            );
            view.snap(normal);
            let (right, up) = view.axes();
            assert!(
                u.abs_diff_eq(right, 1e-5),
                "horizontal mismatch for {normal:?}"
            );
            assert!(
                (-v_down).abs_diff_eq(up, 1e-5),
                "vertical mismatch for {normal:?}"
            );
        }
    }

    #[test]
    fn cube_hit_detects_arrows_and_cube_regions() {
        let mut view = Replay::default();
        view.snap(Vec3::Z); // Front
        assert_eq!(
            view.cube_hit(emath::vec2(0., -ARROW_RADIUS)),
            Some(CubeHit::Arrow(0, 1))
        );
        assert_eq!(
            view.cube_hit(emath::vec2(0., ARROW_RADIUS)),
            Some(CubeHit::Arrow(0, -1))
        );
        assert_eq!(
            view.cube_hit(emath::vec2(-ARROW_RADIUS, 0.)),
            Some(CubeHit::Arrow(-1, 0))
        );
        assert_eq!(
            view.cube_hit(emath::vec2(ARROW_RADIUS, 0.)),
            Some(CubeHit::Arrow(1, 0))
        );
        assert_eq!(
            view.cube_hit(emath::vec2(0., 0.)),
            Some(CubeHit::Target([0, 0, 1]))
        );
        assert_eq!(
            view.cube_hit(emath::vec2(UNIT * 0.9, 0.)),
            Some(CubeHit::Target([1, 0, 1]))
        );
        assert_eq!(
            view.cube_hit(emath::vec2(UNIT * 0.9, -UNIT * 0.9)),
            Some(CubeHit::Target([1, 1, 1]))
        );
    }

    #[test]
    fn shell_mesh_normals_point_outward() {
        for poly in SHELL_MESH.iter() {
            assert!(poly.center.dot(poly.normal) > 0.5);
            assert!((poly.normal.length() - 1.0).abs() < 1e-4);
        }
    }
}
