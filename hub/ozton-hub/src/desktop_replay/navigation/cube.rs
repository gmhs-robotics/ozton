//! Orthographic view cube. All hit regions rotate with the actual orbit basis.
use eg::{vec2, Color32, FontId, Painter, Pos2, Shape, Stroke, Vec2};

use super::{eg, pick, Vec3, FACES};

pub(super) enum Action {
    Snap(Vec3),
    Step(Vec2),
}

fn label(painter: &Painter, center: Pos2, text: &str, mut u: Vec2, depth: f32) {
    if u.x < 0. {
        u = -u;
    }
    let angle = if u.x > 0.24 { u.angle() } else { 0. };
    let font = FontId::proportional(if depth > 0.74 { 12. } else { 10. });
    let galley = painter.layout_no_wrap(text.into(), font, Color32::WHITE);
    let pos = center - eg::emath::Rot2::from_angle(angle) * (galley.size() * 0.5);
    painter.add(eg::epaint::TextShape::new(pos, galley, Color32::WHITE).with_angle(angle));
}

pub(super) fn paint(
    p: &Painter,
    area: eg::Rect,
    response: &eg::Response,
    right: Vec3,
    up: Vec3,
) -> Option<Action> {
    let center = area.center();
    let size = area.width();
    let radius = size * 0.184;
    let eye = right.cross(up);
    let axis = |v: Vec3| vec2(right.dot(v), -up.dot(v));
    let project = |v: Vec3| center + radius * axis(v);
    let pointer = response.hover_pos();
    let hover = pointer.and_then(|pos| {
        let delta = (pos - center) / radius;
        pick(right * delta.x - up * delta.y, eye)
    });
    let mut action = hover.map(Action::Snap);
    let edge = Color32::from_rgb(165, 172, 184);
    let highlight = Color32::from_rgb(89, 159, 245);
    for (face, text, _) in FACES {
        let depth = eye.dot(face);
        if depth < 0.001 {
            continue;
        }
        let a = if face.y != 0. {
            Vec3::X
        } else {
            Vec3::Y.cross(face)
        };
        let b = face.cross(a);
        let center_face = project(face);
        let panel = |width: f32, cut: f32, color: Color32, stroke: Stroke| {
            let mut points = Vec::with_capacity(12);
            for (u, v) in [(a, b), (b, -a), (-a, -b), (-b, a)] {
                let corner = face + width * (u + v);
                points.extend([
                    project(corner - cut * v),
                    project(corner - cut * 0.28 * (u + v)),
                    project(corner - cut * u),
                ]);
            }
            p.add(Shape::convex_polygon(points, color, stroke));
        };
        let hot = hover.is_some_and(|dir| dir.dot(face) > 0.);
        panel(
            1.,
            0.23,
            if hot { highlight } else { edge },
            Stroke::new(1.0_f32, Color32::from_gray(36)),
        );
        let shade = (29. + depth * 33.) as u8;
        let fill = if hover == Some(face) {
            Color32::from_rgb(42, 94, 156)
        } else {
            Color32::from_rgb(shade, shade + 4, shade + 11)
        };
        panel(0.86, 0.35, fill, Stroke::NONE);
        if depth > 0.36 && (size > 122. || depth > 0.84) {
            label(p, center_face, text, axis(a), depth);
        }
    }
    for x in [-1., 1.] {
        for y in [-1., 1.] {
            for z in [-1., 1.] {
                let corner = Vec3::new(x, y, z);
                if (corner * eye).max_element() < 0.001 {
                    continue;
                }
                let hot = hover.is_some_and(|d| d.dot(corner) > 1.7);
                p.circle(
                    project(corner * 0.935),
                    if hot { 4.5 } else { 2.6 },
                    if hot {
                        highlight
                    } else {
                        Color32::from_gray(36)
                    },
                    Stroke::new(1.0_f32, edge),
                );
            }
        }
    }
    if let Some(dir) = hover.filter(|v| v.abs().max_element() < 0.99) {
        p.circle_filled(project(dir / dir.abs().max_element()), 3., Color32::WHITE);
    }
    if size < 120. {
        return action;
    }
    // Robot axes in the Y-up viewport are right, forward and up.
    let mut shown = Vec::<Pos2>::new();
    for (v, name, color) in [
        (Vec3::Y, "Z", FACES[2].2),
        (Vec3::X, "X", FACES[0].2),
        (Vec3::NEG_Z, "Y", FACES[4].2),
    ] {
        let d = axis(v);
        if d.length() < 0.42 {
            continue;
        }
        let dir = d.normalized();
        let tip = center + dir * size * 0.342;
        if shown.iter().any(|x| x.distance(tip) < 16.) {
            continue;
        }
        shown.push(tip);
        let hot = pointer.is_some_and(|pos| pos.distance(tip) < 8.);
        if hot {
            action = Some(Action::Snap(v));
        }
        p.line_segment(
            [center + dir * radius * 1.25, tip],
            Stroke::new(1.5_f32, color),
        );
        p.circle(
            tip,
            6.8,
            color,
            Stroke::new(
                1.0_f32,
                if hot {
                    Color32::WHITE
                } else {
                    Color32::from_gray(24)
                },
            ),
        );
        p.text(
            tip,
            eg::Align2::CENTER_CENTER,
            name,
            FontId::proportional(10.),
            Color32::from_gray(15),
        );
    }
    for dir in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y] {
        let at = center + dir * size * 0.452;
        let hot = pointer.is_some_and(|pos| pos.distance(at) < 9.);
        if hot {
            action = Some(Action::Step(-dir));
        }
        let tick = dir.rot90() * 5.;
        p.add(Shape::convex_polygon(
            vec![at + dir * 3., at - dir * 3. - tick, at - dir * 3. + tick],
            if hot { highlight } else { edge },
            Stroke::new(0.8_f32, Color32::from_gray(24)),
        ));
    }
    action
}
