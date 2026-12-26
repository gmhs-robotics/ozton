//! View cube projection math and camera orbiting/panning controls.
use std::f32::consts::FRAC_PI_2;

use super::{Replay, Vec3};

pub(super) const FACES: [(Vec3, &str, u32); 6] = [
    (Vec3::X, "Right", 0xe25d68),
    (Vec3::NEG_X, "Left", 0xe25d68),
    (Vec3::Y, "Top", 0x549af6),
    (Vec3::NEG_Y, "Bottom", 0x549af6),
    (Vec3::Z, "Front", 0x6bbd72),
    (Vec3::NEG_Z, "Back", 0x6bbd72),
];

// Intersect the pointer ray with the visible faces. An outer band selects
// an edge or corner and the face centre selects a single axis.
pub(super) fn pick(origin: Vec3, eye: Vec3) -> Option<Vec3> {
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

const VIEW_TRANSITION_SECS: f32 = 0.28;

#[derive(Clone, Copy, Debug)]
pub(super) struct ViewTransition {
    start: Vec3,
    tangent: Vec3,
    angle: f32,
    start_az: f32,
    target: Vec3,
    elapsed: f32,
}

/// Quadratic ease-in: velocity starts at zero and increases linearly to arrival.
fn ease_in(t: f32) -> f32 {
    t * t
}

pub(super) fn axes_for(az: f32, pitch: f32, top: bool) -> (Vec3, Vec3) {
    if top {
        (Vec3::X, glam::vec3(0.0, 0.0, -1.0))
    } else {
        (
            glam::vec3(az.cos(), 0.0, -az.sin()),
            glam::vec3(
                -pitch.sin() * az.sin(),
                pitch.cos(),
                -pitch.sin() * az.cos(),
            ),
        )
    }
}

fn step_orbit_target(az: f32, pitch: f32, top: bool, horizontal: f32, vertical: f32) -> Vec3 {
    let (right, up) = axes_for(az, pitch, top);
    if top || pitch <= -FRAC_PI_2 + 0.05 {
        return (right * horizontal + up * vertical).normalize_or_zero();
    }
    if vertical != 0. {
        let next_pitch = (pitch + vertical * FRAC_PI_2).clamp(-FRAC_PI_2, FRAC_PI_2);
        if next_pitch >= FRAC_PI_2 - 1e-3 {
            Vec3::Y
        } else if next_pitch <= -FRAC_PI_2 + 1e-3 {
            Vec3::NEG_Y
        } else {
            let (r, u) = axes_for(az, next_pitch, false);
            r.cross(u)
        }
    } else if horizontal != 0. {
        let (r, u) = axes_for(az - (-horizontal * FRAC_PI_2), pitch, false);
        r.cross(u)
    } else {
        right.cross(up)
    }
}

impl Replay {
    pub(crate) fn snap(&mut self, dir: Vec3) {
        self.view_transition = None;
        self.top = dir == Vec3::Y;
        self.az = if dir.y.abs() == 1. {
            0.
        } else {
            dir.x.atan2(dir.z)
        };
        self.pitch = dir.y.asin();
    }

    pub(crate) fn animate_to(&mut self, dir: Vec3) {
        let target = dir.normalize_or_zero();
        if target.length_squared() < 0.5 {
            return;
        }
        let (right, up) = self.axes();
        let start = right.cross(up).normalize();
        let dot = start.dot(target).clamp(-1.0, 1.0);
        let angle = dot.acos();
        if angle < 1e-3 {
            self.snap(target);
            return;
        }
        let tangent = if dot <= -0.9999 {
            // Opposite face: swing horizontally around Y unless already at a pole.
            if start.y.abs() < 0.9 {
                Vec3::Y.cross(start).normalize()
            } else {
                up
            }
        } else {
            (target - start * dot).normalize()
        };
        self.view_transition = Some(ViewTransition {
            start,
            tangent,
            angle,
            start_az: self.az,
            target,
            elapsed: 0.0,
        });
    }

    pub(crate) fn animate_step_orbit(&mut self, horizontal: f32, vertical: f32) {
        let (az, pitch, top) = if let Some(tr) = self.view_transition {
            let dir = tr.target;
            let top = dir == Vec3::Y;
            let az = if dir.y.abs() == 1. {
                0.
            } else {
                dir.x.atan2(dir.z)
            };
            (az, dir.y.asin(), top)
        } else {
            (self.az, self.pitch, self.top)
        };
        let target = step_orbit_target(az, pitch, top, horizontal, vertical);
        self.animate_to(target);
    }

    pub(crate) fn has_view_transition(&self) -> bool {
        self.view_transition.is_some()
    }

    pub(crate) fn step_view_transition(&mut self, dt: f32) -> bool {
        let Some(mut tr) = self.view_transition else {
            return false;
        };
        tr.elapsed += dt.max(0.0);
        if tr.elapsed >= VIEW_TRANSITION_SECS {
            self.snap(tr.target);
            return true;
        }
        let t = (tr.elapsed / VIEW_TRANSITION_SECS).clamp(0.0, 1.0);
        let theta = tr.angle * ease_in(t);
        let dir = (tr.start * theta.cos() + tr.tangent * theta.sin()).normalize();
        self.top = false;
        self.pitch = dir.y.clamp(-1.0, 1.0).asin();
        self.az = if dir.x.hypot(dir.z) > 1e-4 {
            dir.x.atan2(dir.z)
        } else {
            tr.start_az
        };
        self.view_transition = Some(tr);
        true
    }

    pub(crate) fn rotate(&mut self, delta: emath::Vec2) {
        self.view_transition = None;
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
    assert!(
        !view.effects.detail
            && !view.effects.reflections
            && !view.effects.shadows
            && !view.effects.full_cad
    );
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

#[test]
fn cube_arrows_orbit_cardinal_views_and_escape_poles() {
    let mut view = Replay::default();
    let step = |v: &mut Replay, h: f32, vert: f32| {
        v.animate_step_orbit(h, vert);
        v.step_view_transition(VIEW_TRANSITION_SECS);
    };
    view.snap(Vec3::Z); // Front
    step(&mut view, 1., 0.);
    assert!(view
        .axes()
        .0
        .cross(view.axes().1)
        .abs_diff_eq(Vec3::X, 1e-5)); // Right
    step(&mut view, 0., 1.);
    assert!(view.top);
    assert!(view
        .axes()
        .0
        .cross(view.axes().1)
        .abs_diff_eq(Vec3::Y, 1e-5)); // Top
    step(&mut view, 0., -1.);
    assert!(!view.top);
    assert!(view
        .axes()
        .0
        .cross(view.axes().1)
        .abs_diff_eq(Vec3::Z, 1e-5)); // Front
    step(&mut view, 0., -1.);
    assert!(view
        .axes()
        .0
        .cross(view.axes().1)
        .abs_diff_eq(Vec3::NEG_Y, 1e-5)); // Bottom
    step(&mut view, -1., 0.);
    assert!(view
        .axes()
        .0
        .cross(view.axes().1)
        .abs_diff_eq(Vec3::NEG_X, 1e-5)); // Left
}

#[test]
fn view_transition_accelerates_monotonically_and_handles_opposite_faces() {
    let mut view = Replay::default();
    view.snap(Vec3::Z); // Front
    view.animate_to(Vec3::NEG_Z); // Back (180° opposite)
    assert!(view.has_view_transition());

    let eye = |v: &Replay| {
        let (r, u) = v.axes();
        r.cross(u).normalize()
    };
    let mut prev_angle = 0.0_f32;
    let mut prev_step = 0.0_f32;
    let step_dt = VIEW_TRANSITION_SECS / 4.0;
    for i in 1..=4 {
        assert!(view.step_view_transition(step_dt));
        let cur = eye(&view);
        let progress = Vec3::Z.dot(cur).clamp(-1.0, 1.0).acos();
        let delta = progress - prev_angle;
        assert!(delta > 0.0, "step {i} did not advance");
        if i > 1 {
            assert!(
                delta > prev_step - 1e-4,
                "step {i} did not accelerate: {delta} <= {prev_step}"
            );
        }
        prev_angle = progress;
        prev_step = delta;
    }
    assert!(!view.has_view_transition());
    assert!(eye(&view).abs_diff_eq(Vec3::NEG_Z, 1e-5));

    // Rapid consecutive arrow clicks chain cleanly to 180°.
    view.snap(Vec3::Z);
    view.animate_step_orbit(1.0, 0.0);
    view.animate_step_orbit(1.0, 0.0);
    view.step_view_transition(VIEW_TRANSITION_SECS);
    assert!(eye(&view).abs_diff_eq(Vec3::NEG_Z, 1e-5));

    // Manual rotation cancels an active transition immediately.
    view.animate_to(Vec3::Y);
    assert!(view.has_view_transition());
    view.rotate(emath::vec2(0.1, 0.0));
    assert!(!view.has_view_transition());
}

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
        self.view_transition = None;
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

    pub(crate) fn effect_controls(&mut self) -> [(&'static str, &'static str, &mut bool); 6] {
        [
            (
                "sun",
                "High quality lighting",
                &mut self.effects.high_quality,
            ),
            ("detail", "Surface detail", &mut self.effects.detail),
            ("reflection", "Reflections", &mut self.effects.reflections),
            ("shadow", "Shadows", &mut self.effects.shadows),
            ("cad", "Full CAD geometry", &mut self.effects.full_cad),
            ("stats", "Render statistics", &mut self.show_statistics),
        ]
    }
}
