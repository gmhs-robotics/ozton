use egui_macroquad::egui as eg;
use ozton_hub::{
    planner::{Point, Segment},
    project::Config,
};

use super::{Handle, Planner};
use crate::theme;

impl Planner {
    pub(super) fn inspector(&mut self, ui: &mut eg::Ui, cfg: &Config) {
        let p = theme::Palette::from_ui(ui);
        theme::eyebrow(ui, "ROUTE CONFIGURATION");
        let r = &self.plan.routes[self.route];
        let mut name = r.name.clone();
        let mut spacing = r.spacing_m;
        if ui.text_edit_singleline(&mut name).changed() {
            self.checkpoint();
            self.plan.routes[self.route].name = name;
        }
        if ui
            .add(
                eg::DragValue::new(&mut spacing)
                    .speed(0.001)
                    .range(0.001..=1.0)
                    .prefix("Spacing ")
                    .suffix(" m")
                    .fixed_decimals(3),
            )
            .changed()
        {
            self.checkpoint();
            self.plan.routes[self.route].spacing_m = spacing;
        }
        let samples = self.plan.routes[self.route].samples();
        match samples {
            Ok(pts) => {
                let length = pts.windows(2).map(|p| p[0].distance(p[1])).sum::<f64>();
                theme::metric(ui, "Path length", &format!("{length:.3} m"), p.accent);
                ui.label(format!("{} samples / 4096", pts.len()));
                let outside = pts
                    .iter()
                    .filter(|q| {
                        q.x.abs() > cfg.width_m as f64 / 2.0
                            || q.y.abs() > cfg.length_m as f64 / 2.0
                    })
                    .count();
                if outside > 0 {
                    ui.colored_label(p.red, format!("{outside} center samples outside field"));
                }
            }
            Err(e) => {
                ui.colored_label(p.yellow, e);
            }
        }
        if let Some(path) = self.built_paths.get(self.built_index).filter(|_| self.show_built) {
            ui.separator();
            theme::eyebrow(ui, "EXACT BUILT PROFILE");
            ui.strong(&path.name);
            if let Some(end) = path.samples.last() {
                ui.label(format!("{:.3} m · {:.3} s · {} samples", end[4], end[7], path.samples.len()));
            }
            let speed: Vec<_> = path.samples.iter().map(|r| [r[4], r[5]]).collect();
            let cap: Vec<_> = path.samples.iter().map(|r| [r[4], r[6]]).collect();
            ui.small("Speed vs distance (m/s, m)");
            egui_plot::Plot::new("built_profile").height(135.0).show(ui, |plot| {
                plot.line(egui_plot::Line::new(egui_plot::PlotPoints::from(speed)).color(p.accent));
                plot.line(egui_plot::Line::new(egui_plot::PlotPoints::from(cap)).color(p.dim));
            });
            ui.small("Read-only trajectory emitted by the selected firmware build.");
        }
        ui.separator();
        theme::eyebrow(ui, "SELECTED CONTROL");
        ui.label(match self.selected {
            Handle::Start => "START".into(),
            Handle::End(i) => format!("END {}", i + 1),
            Handle::Control1(i) => format!("HANDLE {}A", i + 1),
            Handle::Control2(i) => format!("HANDLE {}B", i + 1),
        });
        let mut point = self.point(self.selected);
        let unit = if self.feet { 0.0254 } else { 1.0 };
        let suffix = if self.feet { " in" } else { " m" };
        let mut x = point.x / unit;
        let mut y = point.y / unit;
        let a = ui
            .add(
                eg::DragValue::new(&mut x)
                    .speed(0.003 / unit)
                    .prefix("X right ")
                    .suffix(suffix)
                    .fixed_decimals(3),
            )
            .changed();
        let b = ui
            .add(
                eg::DragValue::new(&mut y)
                    .speed(0.003 / unit)
                    .prefix("Y forward ")
                    .suffix(suffix)
                    .fixed_decimals(3),
            )
            .changed();
        if a || b {
            point = Point::new(x * unit, y * unit);
            self.checkpoint();
            self.set_point(self.selected, point);
        }
        let segment = match self.selected {
            Handle::Start => None,
            Handle::End(i) | Handle::Control1(i) | Handle::Control2(i) => Some(i),
        };
        if let Some(i) = segment {
            let cubic = matches!(
                self.plan.routes[self.route].segments[i],
                Segment::Cubic { .. }
            );
            if ui
                .button(if cubic {
                    "Convert to line"
                } else {
                    "Convert to cubic"
                })
                .clicked()
            {
                self.checkpoint();
                self.plan.routes[self.route].toggle(i);
                self.selected = Handle::End(i);
            }
            if ui.button("Split segment").clicked() {
                self.checkpoint();
                self.plan.routes[self.route].split(i, 0.5);
                self.selected = Handle::End(i);
            }
            if cubic {
                ui.horizontal(|ui| {
                    if ui.button("Handle A").clicked() {
                        self.selected = Handle::Control1(i);
                    }
                    if ui.button("Handle B").clicked() {
                        self.selected = Handle::Control2(i);
                    }
                });
            }
            if ui.button("Delete segment").clicked() {
                self.checkpoint();
                self.plan.routes[self.route].segments.remove(i);
                self.selected = Handle::Start;
            }
        }
        if self.plan.routes.len() > 1 && ui.button("Delete selected path").clicked() {
            self.checkpoint();
            self.plan.routes.remove(self.route);
            self.normalize();
        }
        ui.separator();
        ui.label("Left click: append selected segment type. Drag: edit controls. Middle drag: pan. Scroll: zoom.");
        ui.label("Heading follows the path tangent (Ozton CCW from +Y). Speed profile is generated by Ozton on the host with your actual limits.");
        ui.colored_label(p.dim,"Footprints are geometric previews, not collision guarantees. Goal contact may be intentional.");
    }
}
