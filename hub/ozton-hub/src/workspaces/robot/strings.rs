//! The same projected spans drive drawing, hover and pointer selection.
use emath::{Pos2, Rect};
use glam::Mat4;
use gpui::{px, PathBuilder, Pixels, Point, Window};
use ozton_robot_model::components::mechanical::cable::CablePath;

use super::{project_point, RobotSection};
use crate::{scene, theme::Palette, App};

type Span = (Pos2, Pos2);
#[derive(Default)]
pub(crate) struct Traces {
    saved: Vec<(String, Vec<Span>)>,
    draft: Vec<Span>,
}

impl App {
    pub(crate) fn string_traces(&self, matrix: Mat4, rect: Rect, focused: bool) -> Traces {
        let mut traces = Traces::default();
        let Some(spec) = self.sim_config.preview_spec() else {
            return traces;
        };
        if self.robot_ui.adding.is_some() {
            return traces;
        }
        if let Some(frame) = self.sim_config.motion_frame() {
            for (id, segments) in frame.bodies.values().flat_map(|b| &b.cable_segments) {
                let spans = segments
                    .iter()
                    .filter_map(|segment| {
                        let [a, b] = segment
                            .map(|[x, y, z]| project_point(matrix, rect, scene::ground(x, y, z)));
                        Some((a?.0, b?.0))
                    })
                    .collect();
                traces.saved.push((id.clone(), spans));
            }
            return traces;
        }
        let draft = (self.robot_ui.section == RobotSection::Parts)
            .then(|| self.sim_config.draft_string())
            .flatten();
        if draft.is_none() && spec.components.cables.is_empty() {
            return traces;
        }
        if let Some((_, line)) = draft {
            if let Ok(path) = CablePath::new(line, spec) {
                let poses = spec.starting_poses().unwrap_or_default();
                traces.draft = project(matrix, rect, &path, |id| {
                    poses
                        .get(id)
                        .map(|p| (p.translation.to_array(), p.rotation.to_array()))
                });
            }
        } else if !focused {
            if let Some(model) = self.preview_geometry.robot() {
                for (id, path) in model.setup_strings() {
                    traces
                        .saved
                        .push((id.to_owned(), project(matrix, rect, path, |_| None)));
                }
            }
        }
        traces
    }
}

fn project(
    matrix: Mat4,
    rect: Rect,
    path: &CablePath,
    transform: impl Fn(&str) -> Option<([f64; 3], [f64; 4])>,
) -> Vec<Span> {
    let mut spans = vec![];
    path.segments(transform, |a, b| {
        if let [Some((x, _)), Some((y, _))] = [a, b].map(|[x, y, z]| {
            project_point(matrix, rect, scene::ground(x as f32, y as f32, z as f32))
        }) {
            spans.push((x, y));
        }
    });
    spans
}

impl Traces {
    pub(super) fn endpoints(&self) -> Option<[Pos2; 2]> {
        Some([self.draft.first()?.0, self.draft.last()?.1])
    }

    pub fn hit(&self, at: Pos2) -> Option<&str> {
        const PICK_RADIUS: f32 = 6.;
        let mut best = PICK_RADIUS * PICK_RADIUS;
        let mut id = None;
        for (name, spans) in &self.saved {
            for &(a, b) in spans {
                let d = b - a;
                let t = ((at - a).dot(d) / d.length_sq().max(f32::EPSILON)).clamp(0., 1.);
                let distance = (at - (a + d * t)).length_sq();
                if distance < best {
                    best = distance;
                    id = Some(name.as_str());
                }
            }
        }
        id
    }

    pub fn paint(
        &self,
        pull: &[Span],
        hover: Option<&str>,
        pos: impl Fn(Pos2) -> Point<Pixels>,
        p: Palette,
        w: &mut Window,
    ) {
        let mut paint = |spans: &[Span], active: bool| {
            if spans.is_empty() {
                return;
            }
            let width = if active { 3. } else { 1.8 };
            for (width, color) in [
                (width + 2.5, p.panel),
                (width, if active { p.accent } else { p.text }),
            ] {
                let mut path = PathBuilder::stroke(px(width));
                let mut prev = None;
                for &(a, b) in spans {
                    if prev != Some(a) {
                        path.move_to(pos(a));
                    }
                    path.line_to(pos(b));
                    prev = Some(b);
                }
                if let Ok(path) = path.build() {
                    w.paint_path(path, color);
                }
            }
        };
        for (id, spans) in &self.saved {
            if Some(id.as_str()) != hover {
                paint(spans, false);
            }
        }
        if let Some((_, spans)) = self.saved.iter().find(|(id, _)| Some(id.as_str()) == hover) {
            paint(spans, true);
        }
        paint(&self.draft, true);
        paint(pull, true);
    }
}

#[test]
fn pick_nearest_span_in_screen_pixels_including_end_caps() {
    let pt = emath::pos2;
    let traces = Traces {
        saved: vec![
            ("one".into(), vec![(pt(0., 1.), pt(100., 1.))]),
            ("two".into(), vec![(pt(0., 5.), pt(100., 5.))]),
        ],
        ..Default::default()
    };
    assert_eq!(traces.hit(pt(80., 4.)), Some("two"));
    assert_eq!(traces.hit(pt(-3., 1.)), Some("one"));
    assert_eq!(traces.hit(pt(109., 1.)), None);
}
