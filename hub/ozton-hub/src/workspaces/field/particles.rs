//! Present the robot's discrete distribution above the matching camera frame.
//! Resampling changes particle identity, so never interpolate between snapshots.
use std::sync::Arc;

use gpui::{prelude::*, *};
use ozton_log::mcl::{self, Particle};

use crate::{
    log::{Row, Session},
    scene,
    theme::{ui_px, Palette},
    workspaces::robot::project_point,
};

// Allow one dropped 5 Hz sample plus a little scheduling jitter.
const MAX_AGE_S: f64 = 0.5;

pub(super) struct Cloud {
    row: Row,
    points: Vec<Particle>,
    peak: f32,
    effective: f32,
    status: &'static str,
}

impl Cloud {
    pub fn sample(session: &Session, time: f64, previous: Option<&Arc<Self>>) -> Option<Arc<Self>> {
        let row = session.latest(mcl::KIND, time)?;
        let at = row.time?;
        if time - at > MAX_AGE_S || row.unsigned("version")? != mcl::VERSION {
            return None;
        }
        if session
            .latest("LOCALIZATION_REGISTER", time)
            .is_some_and(|reset| {
                reset.stream_id == row.stream_id && (reset.time, reset.line) > (row.time, row.line)
            })
        {
            return None;
        }
        let status = match row.text("status") {
            "accepted" => "Corrected",
            "shadow" => "Shadow",
            "rejected" => "Correction rejected",
            "predicted" => "Predicted",
            _ => return None,
        };
        let bytes = row.bytes("particles")?;
        // Live windows share the immutable payload with their source rows.
        if let Some(cloud) = previous.filter(|old| {
            old.status == status
                && old
                    .row
                    .bytes("particles")
                    .is_some_and(|v| std::ptr::eq(v, bytes))
        }) {
            return Some(Arc::clone(cloud));
        }
        let mut points = mcl::decode(bytes)?;
        points.sort_unstable_by(|a, b| a.weight.total_cmp(&b.weight));
        let peak = points.last()?.weight;
        let effective = points
            .iter()
            .map(|p| p.weight * p.weight)
            .sum::<f32>()
            .recip();
        Some(Arc::new(Self {
            row: row.clone(),
            points,
            peak,
            effective,
            status,
        }))
    }

    pub fn overlay(
        self: &Arc<Self>,
        matrix: glam::Mat4,
        p: Palette,
        [width, height]: [f32; 2],
    ) -> Div {
        let cloud = Arc::clone(self);
        let dots = canvas(
            |_, _, _| (),
            move |bounds, _, window, _| {
                let rect = emath::Rect::from_min_size(
                    emath::Pos2::ZERO,
                    emath::vec2(bounds.size.width.into(), bounds.size.height.into()),
                );
                for particle in &cloud.points {
                    if particle.weight == 0.0 {
                        continue;
                    }
                    let world = scene::ground(particle.x_m, particle.y_m, 0.);
                    let Some((pos, _)) = project_point(matrix, rect, world) else {
                        continue;
                    };
                    if !rect.contains(pos) {
                        continue;
                    }
                    let relative = particle.weight / cloud.peak;
                    let radius = 1.4 + 2.6 * relative.sqrt();
                    let color = p.blue.blend(p.yellow.opacity(relative));
                    let center = bounds.origin + point(px(pos.x), px(pos.y));
                    for (r, color) in [(radius + 0.8, p.deep.opacity(0.8)), (radius, color)] {
                        let origin = center - point(px(r), px(r));
                        window.paint_quad(
                            fill(Bounds::new(origin, size(px(2. * r), px(2. * r))), color)
                                .corner_radii(px(r)),
                        );
                    }
                }
            },
        )
        .absolute()
        .inset_0()
        .size_full();

        div().absolute().inset_0().size_full().child(dots).when(
            width >= 275. && height >= 195.,
            |el| {
                el.child(
                    div()
                        .absolute()
                        .right_3()
                        .bottom_3()
                        .flex()
                        .flex_col()
                        .bg(p.panel.opacity(0.94))
                        .border_1()
                        .border_color(p.border)
                        .rounded_md()
                        .px_3()
                        .py_2()
                        .gap_1()
                        .text_size(ui_px(12.))
                        .text_color(p.text)
                        .child(
                            div()
                                .font_weight(FontWeight::SEMIBOLD)
                                .child(format!("MCL · {}", self.status)),
                        )
                        .child(format!(
                            "{:.1} effective / {} particles",
                            self.effective,
                            self.points.len()
                        ))
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_1()
                                .child(div().text_color(p.dim).child("Weight"))
                                .children((0..8).map(|i| {
                                    div()
                                        .w(ui_px(8.))
                                        .h(ui_px(5.))
                                        .rounded_sm()
                                        .bg(p.blue.blend(p.yellow.opacity(i as f32 / 7.)))
                                }))
                                .child(format!("{:.1}%", self.peak * 100.)),
                        ),
                )
            },
        )
    }
}

#[cfg(test)]
mod tests;
