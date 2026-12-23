//! View cube projected from the same basis used for orbiting and panning.
use std::f32::consts::FRAC_PI_2;

use gpui::{canvas, div, point, prelude::*, px, rgb, Div, FontWeight, PathBuilder};

use super::{Replay, Vec3};

const FACES: [(Vec3, &str, u32); 6] = [
    (Vec3::X, "Right", 0xe25d68),
    (Vec3::NEG_X, "Left", 0xe25d68),
    (Vec3::Y, "Top", 0x549af6),
    (Vec3::NEG_Y, "Bottom", 0x549af6),
    (Vec3::Z, "Front", 0x6bbd72),
    (Vec3::NEG_Z, "Back", 0x6bbd72),
];

// Intersect the pointer ray with the visible faces. An outer band selects
// an edge or corner and the face centre selects a single axis.
fn pick(origin: Vec3, eye: Vec3) -> Option<Vec3> {
    for (face, ..) in FACES {
        let depth = eye.dot(face);
        if depth < 0.001 {
            continue;
        }
        let point = origin + eye * ((1. - origin.dot(face)) / depth);
        if point.abs().max_element() <= 1.0001 {
            return Some(
                Vec3::from(
                    point
                        .to_array()
                        .map(|x| if x.abs() > 0.72 { x.signum() } else { 0. }),
                )
                .normalize(),
            );
        }
    }
    None
}

impl Replay {
    fn snap(&mut self, dir: Vec3) {
        self.top = dir == Vec3::Y;
        self.az = if dir.y.abs() == 1. {
            0.
        } else {
            dir.x.atan2(dir.z)
        };
        self.pitch = dir.y.asin();
    }

    pub(crate) fn rotate(&mut self, delta: emath::Vec2) {
        if self.top {
            self.snap(Vec3::Y);
            self.top = false;
        }
        self.az -= delta.x;
        self.pitch = (self.pitch + delta.y).clamp(-FRAC_PI_2, FRAC_PI_2);
    }
}

#[test]
fn cube_picks_faces_edges_and_corners_and_snaps_without_singularities() {
    let mut view = Replay::default();
    assert!(!view.effects.detail && !view.effects.reflections && !view.effects.full_cad);
    for (face, ..) in FACES {
        view.snap(face);
        let (right, up) = view.axes();
        let eye = right.cross(up);
        assert!(eye.abs_diff_eq(face, 1e-5));
        assert_eq!(pick(Vec3::ZERO, eye), Some(face));
        assert_eq!(
            pick(right * 0.9, eye),
            Some((face + right.round()).normalize())
        );
        assert_eq!(
            pick((right + up) * 0.9, eye),
            Some((face + right.round() + up.round()).normalize())
        );
        assert_eq!(pick(right * 1.2, eye), None);
    }
}

const UNIT: f32 = 23.;
const CENTER: f32 = 44.;

impl Replay {
    pub(crate) fn begin_navigation(&mut self, rect: emath::Rect, field: bool) {
        if !self.user_adjusted && field {
            self.distance = self.fit_field_distance(rect.aspect_ratio());
        }
        self.user_adjusted = true;
    }

    pub(crate) fn orbit_offset(&self, surface: Option<(Vec3, f32)>, field: bool) -> Vec3 {
        match surface {
            Some((offset, _)) if field => offset,
            Some((offset, distance)) if distance > 0. => offset * (self.distance / distance),
            _ => -self.pan,
        }
    }

    pub(crate) fn orbit(&mut self, angle: emath::Vec2, pivot: &mut Vec3) {
        let basis = |view: &Self| {
            let (right, up) = view.axes();
            glam::Mat3::from_cols(right, up, right.cross(up))
        };
        let before = basis(self);
        self.rotate(angle);
        let rotated = basis(self) * before.transpose() * *pivot;
        self.pan += *pivot - rotated;
        *pivot = rotated;
    }

    pub(crate) fn pan_by(&mut self, delta: emath::Vec2, rect: emath::Rect) {
        let (right, up) = self.axes();
        self.pan += (-right * delta.x + up * delta.y) * self.pan_scale(rect);
    }

    pub(crate) fn zoom(&mut self, cursor: emath::Vec2, rect: emath::Rect, wheel: f32, field: bool) {
        self.begin_navigation(rect, field);
        // Optical zoom around the cursor. Scale clip space about the pointer,
        // keeping the eye, near plane and orbit pivot fixed at every depth.
        let anchor = glam::vec2(
            cursor.x * 2. / rect.width().max(1.),
            -cursor.y * 2. / rect.height().max(1.),
        );
        let old = self.magnification;
        self.magnification = (old * crate::scene::wheel_zoom(wheel)).clamp(0.25, 64.);
        self.lens_shift = anchor + (self.lens_shift - anchor) * (self.magnification / old);
    }
    pub(crate) fn align(&mut self, offset: emath::Vec2) {
        let (right, up) = self.axes();
        let eye = right.cross(up);
        if let Some(dir) = pick((right * offset.x - up * offset.y) / UNIT, eye) {
            self.snap(dir);
        }
    }
    pub(crate) fn cube(&self) -> Div {
        let (right, up) = self.axes();
        let project = move |v: Vec3| {
            point(
                px(CENTER + v.dot(right) * UNIT),
                px(CENTER - v.dot(up) * UNIT),
            )
        };
        let mut cube = div()
            .relative()
            .size(px(CENTER * 2.))
            .text_color(rgb(0xf1f3f6))
            .text_size(px(10.))
            .font_weight(FontWeight::SEMIBOLD);
        for (normal, label, tint) in FACES {
            let depth = right.cross(up).dot(normal);
            if depth < 0.001 {
                continue;
            }
            let a = if normal.x.abs() > 0. {
                Vec3::Y
            } else {
                Vec3::X
            };
            let b = a.cross(normal);
            let corners = [-a - b, a - b, a + b, -a + b].map(|v| project(normal + v * 0.97));
            cube = cube.child(
                canvas(
                    |_, _, _| (),
                    move |bounds, _, w, _| {
                        let mut face = PathBuilder::fill();
                        let mut stroke = PathBuilder::stroke(px(1.25));
                        for path in [&mut face, &mut stroke] {
                            path.move_to(bounds.origin + corners[0]);
                            for corner in &corners[1..] {
                                path.line_to(bounds.origin + *corner)
                            }
                            path.close();
                        }
                        let mut fill = rgb(0x252b35);
                        let color = rgb(tint);
                        fill.r += 0.15 * color.r;
                        fill.g += 0.15 * color.g;
                        fill.b += 0.15 * color.b;
                        if let Ok(path) = face.build() {
                            w.paint_path(path, fill)
                        }
                        if let Ok(path) = stroke.build() {
                            w.paint_path(path, color)
                        }
                    },
                )
                .absolute()
                .size_full(),
            );
            if depth > 0.42 {
                let c = project(normal);
                cube = cube.child(
                    div()
                        .absolute()
                        .top(c.y - px(8.))
                        .left(c.x - px(20.))
                        .w(px(40.))
                        .text_center()
                        .child(label),
                );
            }
        }
        cube
    }

    pub(crate) fn effect_controls(&mut self) -> [(&'static str, &'static str, &mut bool); 4] {
        [
            ("detail", "Surface detail", &mut self.effects.detail),
            ("reflection", "Reflections", &mut self.effects.reflections),
            ("cad", "Full CAD geometry", &mut self.effects.full_cad),
            ("stats", "Render statistics", &mut self.show_statistics),
        ]
    }
}
