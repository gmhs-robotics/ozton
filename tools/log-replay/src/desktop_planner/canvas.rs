//! Routes, handles, and footprint overlays on the top-down CAD view.
use eg::{Color32, Stroke, Vec2};
use egui_macroquad::egui as eg;
use ozton_hub::{
    planner::{Point, Segment},
    project::Config,
};

use super::{Handle, Planner};
use crate::theme;

impl Planner {
    pub(super) fn canvas(&mut self, ui: &mut eg::Ui, cfg: &Config, recording: Option<&crate::log::Session>) {
        let p = theme::Palette::from_ui(ui);
        let (rect, response) = ui.allocate_exact_size(
            ui.available_size().max(Vec2::splat(10.0)),
            eg::Sense::click_and_drag(),
        );
        let painter = ui.painter().with_clip_rect(rect);
        let dimensions = eg::vec2(cfg.width_m.max(0.1), cfg.length_m.max(0.1));
        let hover = response.hovered();
        let mouse = ui.input(|input| input.pointer.hover_pos());
        let projection = self.view.update(ui, &response, rect, dimensions);
        let pos = |point: Point| projection.position(point);
        let inverse = |cursor| projection.point(cursor);
        let bounds = eg::Rect::from_center_size(projection.origin, dimensions * projection.scale);
        let line = |a: Point, b: Point, color: Color32, width: f32| {
            painter.line_segment([pos(a), pos(b)], Stroke::new(width, color))
        };
        if self.show_built {
            if let Some(path) = self.built_paths.get(self.built_index) {
                let points: Vec<_> = path.samples.iter().map(|r| pos(Point::new(r[0], r[1]))).collect();
                if points.len() > 1 {
                    painter.add(eg::Shape::line(points, Stroke::new(2.5_f32, p.yellow)));
                }
            }
        }
        // Reference and measured geometry are overlays, never silently converted into control points.
        if let Some(session) = recording {
            if self.show_reference {
                for &id in session.planned_paths.keys() {
                    let points: Vec<_> = session.path_samples(id).iter().filter_map(|r| Some(pos(Point::new(r.num("x_m")?, r.num("y_m")?)))).collect();
                    if points.len() > 1 {
                        painter.add(eg::Shape::line(points, Stroke::new(2.0_f32, p.blue)));
                    }
                }
            }
            if self.show_measured {
                if let Some(indices) = session.streams.get("PATH_TICK") {
                    let mut last: Option<(u64, f64, Point)> = None;
                    for &index in indices {
                        let r = &session.rows[index];
                        if let (Some(id), Some(time), Some(x), Some(y)) = (r.typed_fields().get("path_id").and_then(serde_json::Value::as_u64), r.time, r.num("x_m"), r.num("y_m")) {
                            let point = Point::new(x, y);
                            if let Some((old_id, old_time, old)) = last {
                                if id == old_id && time - old_time < 0.5 { line(old, point, p.green, 1.5); }
                            }
                            last = Some((id, time, point));
                        }
                    }
                }
            }
        }
        // Draw all authored routes; only the active route has interactive handles.
        for (i, r) in self.plan.routes.iter().enumerate() {
            for (j, seg) in r.segments.iter().enumerate() {
                let a = r.start_of(j);
                let points = (0..=64)
                    .map(|k| pos(seg.eval(a, k as f64 / 64.0)))
                    .collect::<Vec<_>>();
                painter.add(eg::Shape::line(
                    points,
                    Stroke::new(
                        if i == self.route { 3.0_f32 } else { 1.5 },
                        if i == self.route { p.accent } else { p.dim },
                    ),
                ));
            }
            if self.show_samples {
                if let Ok(points) = r.samples() {
                    for q in points {
                        painter.circle_filled(pos(q), 1.6, p.text);
                    }
                }
            }
        }
        let route = &self.plan.routes[self.route];
        for (i, seg) in route.segments.iter().enumerate() {
            if let Segment::Cubic {
                control1,
                control2,
                end,
            } = *seg
            {
                line(route.start_of(i), control1, p.dim, 1.0);
                line(end, control2, p.dim, 1.0);
            }
        }
        let handles = self.handles();
        for h in &handles {
            let center = pos(self.point(*h));
            let endpoint = matches!(h, Handle::Start | Handle::End(_));
            painter.circle_filled(
                center,
                if endpoint { 6.0 } else { 4.0 },
                if *h == self.selected {
                    Color32::WHITE
                } else {
                    p.accent
                },
            );
            painter.circle_stroke(
                center,
                if endpoint { 7.0 } else { 5.0 },
                Stroke::new(1.0_f32, p.deep),
            );
        }
        if self.show_footprint {
            let q = self.point(self.selected);
            let direction = match self.selected {
                Handle::Start => route
                    .segments
                    .first()
                    .map(|seg| seg.eval(route.start, 0.01).sub(route.start)),
                Handle::End(i) => Some(
                    route.segments[i]
                        .end()
                        .sub(route.segments[i].eval(route.start_of(i), 0.99)),
                ),
                _ => None,
            };
            if let Some(d) = direction.filter(|d| d.x.hypot(d.y) > 1e-9) {
                let n = d.x.hypot(d.y);
                let forward = d.mul(1.0 / n);
                let right = Point::new(forward.y, -forward.x);
                let center = q
                    .add(right.mul(cfg.robot_center_right_m as f64))
                    .add(forward.mul(cfg.robot_center_forward_m as f64));
                let a = cfg.robot_width_m as f64 / 2.0;
                let b = cfg.robot_length_m as f64 / 2.0;
                let corners = [(-a, -b), (a, -b), (a, b), (-a, b), (-a, -b)]
                    .map(|(x, y)| pos(center.add(right.mul(x)).add(forward.mul(y))));
                let outside = corners.iter().any(|v| !bounds.contains(*v));
                painter.add(eg::Shape::line(
                    corners.to_vec(),
                    Stroke::new(2.0_f32, if outside { p.red } else { p.green }),
                ));
                line(q, q.add(forward.mul(b + 0.08)), p.green, 2.0);
            }
        }
        let nearest = mouse.and_then(|m| {
            handles
                .iter()
                .copied()
                .min_by(|a, b| {
                    pos(self.point(*a))
                        .distance(m)
                        .total_cmp(&pos(self.point(*b)).distance(m))
                })
                .filter(|h| pos(self.point(*h)).distance(m) < 11.0)
        });
        let pressed = ui.input(|i| i.pointer.primary_pressed());
        if hover && pressed {
            if let Some(h) = nearest {
                self.selected = h;
                self.checkpoint();
                self.drag = true;
            }
        }
        if self.drag {
            if ui.input(|i| i.pointer.primary_down()) {
                if let Some(m) = mouse {
                    self.set_point(self.selected, inverse(m));
                }
            } else {
                self.drag = false;
            }
        } else if response.clicked() && nearest.is_none() {
            if let Some(m) = mouse.filter(|m| bounds.contains(*m)) {
                self.checkpoint();
                let r = &mut self.plan.routes[self.route];
                r.append(inverse(m), self.cubic);
                self.selected = Handle::End(r.segments.len() - 1);
            }
        }
        if response.secondary_clicked() && nearest.is_none() {
            if let Some(m) = mouse.filter(|m| bounds.contains(*m)) {
                self.checkpoint();
                let r = &mut self.plan.routes[self.route];
                r.append(inverse(m), false);
                self.selected = Handle::End(r.segments.len() - 1);
            }
        }
        painter.text(
            rect.min + Vec2::new(10.0, 10.0),
            eg::Align2::LEFT_TOP,
            "TOP / +Y FORWARD · YELLOW built · BLUE recorded · GREEN measured",
            eg::FontId::monospace(13.0),
            p.dim,
        );
    }
}
