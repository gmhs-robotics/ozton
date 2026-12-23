//! View cube projected from the same basis used for orbiting and panning.
use std::f32::consts::FRAC_PI_2;

use eg::Color32;
mod cube;
mod toolbar;

use super::{eg, Replay, Vec3};

const FACES: [(Vec3, &str, Color32); 6] = [
    (Vec3::X, "Right", Color32::from_rgb(226, 93, 104)),
    (Vec3::NEG_X, "Left", Color32::from_rgb(226, 93, 104)),
    (Vec3::Y, "Top", Color32::from_rgb(84, 154, 246)),
    (Vec3::NEG_Y, "Bottom", Color32::from_rgb(84, 154, 246)),
    (Vec3::Z, "Front", Color32::from_rgb(107, 189, 114)),
    (Vec3::NEG_Z, "Back", Color32::from_rgb(107, 189, 114)),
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

    pub(crate) fn navigation(&mut self, ui: &mut eg::Ui, rect: eg::Rect) -> bool {
        if rect.width() < 88. || rect.height() < 32. {
            return false;
        }
        let mut controls = ui.new_child(
            eg::UiBuilder::new()
                .id_salt("scene-navigation")
                .max_rect(rect.shrink(6.))
                .layout(eg::Layout::top_down(eg::Align::Max)),
        );
        controls.set_clip_rect(ui.clip_rect().intersect(rect));
        let moved = self.toolbar(&mut controls, rect);
        let home = ui.rect_contains_pointer(rect)
            && !ui.ctx().wants_keyboard_input()
            && ui.input(|i| i.key_pressed(eg::Key::Home));
        if home {
            self.reset_camera();
            return true;
        }
        let size = controls
            .available_height()
            .min(if rect.width() < 360. { 100. } else { 148. })
            .min(controls.available_width());
        if size < 54. {
            return moved;
        }
        let (area, response) =
            controls.allocate_exact_size(eg::Vec2::splat(size), eg::Sense::click_and_drag());
        let (right, up) = self.axes();
        let eye = right.cross(up);
        let action = cube::paint(controls.painter(), area, &response, right, up);
        let cursor = if action.is_some() {
            eg::CursorIcon::PointingHand
        } else {
            eg::CursorIcon::Grab
        };
        let response = response
            .on_hover_cursor(cursor)
            .on_hover_text("Click to align, drag to orbit. Double-click or press Home to frame.");
        if response.double_clicked() {
            self.reset_camera();
        } else if response.dragged() {
            self.rotate(response.drag_delta() * 0.018);
        } else if response.clicked() {
            match action {
                Some(cube::Action::Snap(dir)) => {
                    self.snap(if eye.dot(dir) > 0.99999 { -dir } else { dir })
                }
                Some(cube::Action::Step(delta)) => self.rotate(delta * 15f32.to_radians()),
                None => return moved,
            }
        } else {
            return moved;
        }
        ui.ctx().request_repaint();
        true
    }
    fn rotate(&mut self, delta: eg::Vec2) {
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
