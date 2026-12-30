//! Project string geometry for picking and edit handles.
use emath::{Pos2, Rect};
use glam::Mat4;
use ozton_robot_model::components::mechanical::cable::CablePath;

use super::{project_point, RobotSection};
use crate::{scene, App};

type Span = (Pos2, Pos2);
#[derive(Default)]
pub(crate) struct Traces {
    saved: Vec<(String, Vec<Span>)>,
    draft: Vec<Span>,
}

impl App {
    pub(crate) fn string_traces(
        &self,
        matrix: Mat4,
        rect: Rect,
        focused: bool,
        preview: Option<&Preview>,
    ) -> Traces {
        let mut traces = Traces::default();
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
        if let Some(preview) = preview {
            traces.draft = preview
                .segments
                .iter()
                .filter_map(|segment| {
                    let [a, b] = segment
                        .map(|[x, y, z]| project_point(matrix, rect, scene::ground(x, y, z)));
                    Some((a?.0, b?.0))
                })
                .collect();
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

#[derive(Clone, PartialEq)]
pub(crate) struct Preview {
    pub diameter: f32,
    pub segments: Vec<[[f32; 3]; 2]>,
}

impl App {
    pub(crate) fn string_preview(&self) -> Option<Preview> {
        if self.sim_config.motion_frame().is_some() {
            return None;
        }
        if let Some(drawing) = &self.robot_ui.drawing {
            return drawing.string_preview();
        }
        if self.robot_ui.section != RobotSection::Parts || self.robot_ui.adding.is_some() {
            return None;
        }
        let cable = if let Some((_, line)) = self.sim_config.draft_string() {
            line
        } else {
            if self.robot_ui.inventory {
                return None;
            }
            self.sim_config
                .bundle()?
                .overrides
                .components
                .cables
                .get(self.robot_ui.hovered_string.as_ref()?)?
        };
        let mut preview = Preview {
            diameter: cable.rope.properties().0 as f32,
            segments: Vec::new(),
        };
        if let Ok(path) = CablePath::new(cable, self.sim_config.preview_spec()?) {
            path.segments(|_| None, |a, b| preview.push(a, b));
        }
        Some(preview)
    }
}

impl Preview {
    pub(super) fn push(&mut self, a: [f64; 3], b: [f64; 3]) {
        self.segments.push([a, b].map(|p| p.map(|x| x as f32)));
    }
}
