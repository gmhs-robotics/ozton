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
mod tests {
    use std::time::Duration;

    use ozton_log::{Decoder, Value};

    use super::{mcl, Arc, Cloud, Particle, Row, Session};

    fn packet(kind: &str, ms: u64, version: u64) -> Row {
        let mut bytes = Vec::new();
        assert!(mcl::encode(
            &mut bytes,
            [0.75, 0.25].into_iter().map(|weight| Particle {
                x_m: weight,
                y_m: -0.5,
                heading_rad: 0.0,
                weight,
            })
        ));
        let mut frame = Vec::new();
        ozton_log::encode(
            &mut frame,
            kind,
            Some(Duration::from_millis(ms)),
            [
                ("particles", Value::Bytes(&bytes)),
                ("version", Value::Unsigned(version)),
                ("status", Value::Text("accepted")),
            ],
        )
        .unwrap();
        let mut decoder = Decoder::default();
        decoder.push(&frame);
        Row::from_packet(&decoder.next().unwrap(), ms as usize)
    }

    #[test]
    fn particles_need_no_pose_and_preserve_recorded_weights() {
        let session = Session::from_rows(vec![packet(mcl::KIND, 150, mcl::VERSION)], 0);
        let cloud = Cloud::sample(&session, 0., None).unwrap();
        assert_eq!(cloud.points.len(), 2);
        assert_eq!(cloud.points[0].weight, 0.25);
        assert_eq!(cloud.peak, 0.75);
        assert!((cloud.effective - 1.6).abs() < 1e-5);
        assert!(Arc::ptr_eq(
            &cloud,
            &Cloud::sample(&session, 0.2, Some(&cloud)).unwrap()
        ));
        assert!(Cloud::sample(&session, 0.51, Some(&cloud)).is_none());
    }

    #[test]
    fn scrubbing_honors_reset_time_and_future_versions() {
        let session = Session::from_rows(
            vec![
                packet("BUILD", 0, 1),
                packet(mcl::KIND, 100, mcl::VERSION),
                packet("LOCALIZATION_REGISTER", 200, 1),
                packet(mcl::KIND, 300, mcl::VERSION),
                packet(mcl::KIND, 400, mcl::VERSION + 1),
            ],
            0,
        );
        for (t, present) in [
            (0., false),
            (0.15, true),
            (0.25, false),
            (0.35, true),
            (0.45, false),
            (0.1, true),
        ] {
            assert_eq!(Cloud::sample(&session, t, None).is_some(), present);
        }
    }
}
