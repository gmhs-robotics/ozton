//! Crisp vector icons for VEX V5 devices painted with egui.
use eg::{Color32, Pos2, Rect, Stroke, Vec2};
use egui_macroquad::egui as eg;
use ozton_robot::{DeviceKind, MotorKind};

use crate::theme::Palette;

pub(super) fn draw_device(ui: &mut eg::Ui, kind: DeviceKind, size: f32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(size), eg::Sense::hover());
    paint_device(ui.painter(), rect, kind, Palette::from_ui(ui));
}

pub(super) fn paint_device(painter: &eg::Painter, rect: Rect, kind: DeviceKind, p: Palette) {
    let c = rect.center();
    let s = rect.width().min(rect.height());
    let body = p.text;
    let accent = p.blue;
    let muted = p.dim;
    let stroke = Stroke::new((s * 0.055).max(1.2), body);
    let accent_stroke = Stroke::new((s * 0.06).max(1.3), accent);

    match kind {
        DeviceKind::Motor => {
            // Left connector pins + ribbed motor body
            let body_rect =
                Rect::from_center_size(c + Vec2::new(s * 0.07, 0.0), Vec2::new(s * 0.56, s * 0.50));
            painter.rect_filled(body_rect, s * 0.06, body);
            // Ribs
            for i in 0..4 {
                let y = body_rect.top() + body_rect.height() * (0.24 + i as f32 * 0.18);
                painter.line_segment(
                    [
                        Pos2::new(body_rect.left() + s * 0.08, y),
                        Pos2::new(body_rect.right() - s * 0.07, y),
                    ],
                    Stroke::new((s * 0.04).max(1.0), p.panel),
                );
            }
            // Output block on left
            let stub = Rect::from_min_max(
                Pos2::new(body_rect.left() - s * 0.14, c.y - s * 0.16),
                Pos2::new(body_rect.left(), c.y + s * 0.16),
            );
            painter.rect_filled(stub, s * 0.03, muted);
            // Port accent line
            painter.line_segment(
                [
                    Pos2::new(stub.left() - s * 0.08, c.y - s * 0.08),
                    Pos2::new(stub.left(), c.y - s * 0.08),
                ],
                accent_stroke,
            );
            painter.line_segment(
                [
                    Pos2::new(stub.left() - s * 0.08, c.y + s * 0.06),
                    Pos2::new(stub.left(), c.y + s * 0.06),
                ],
                Stroke::new((s * 0.045).max(1.0), body),
            );
        }
        DeviceKind::Rotation => {
            // Circular arrows around a square shaft hub
            let r = s * 0.34;
            let segments = 20;
            for arc_idx in 0..2 {
                let start = if arc_idx == 0 {
                    std::f32::consts::PI * 0.15
                } else {
                    std::f32::consts::PI * 1.15
                };
                let span = std::f32::consts::PI * 0.72;
                let pts: Vec<Pos2> = (0..=segments)
                    .map(|i| {
                        let a = start + span * (i as f32 / segments as f32);
                        c + Vec2::new(a.cos() * r, a.sin() * r)
                    })
                    .collect();
                painter.add(eg::Shape::line(pts, accent_stroke));
            }
            // Arrowheads
            painter.circle_filled(c + Vec2::new(r * 0.90, r * 0.42), s * 0.055, accent);
            painter.circle_filled(c + Vec2::new(-r * 0.90, -r * 0.42), s * 0.055, accent);
            // Center shaft square
            let hub = Rect::from_center_size(c, Vec2::splat(s * 0.24));
            painter.rect_filled(hub, s * 0.04, body);
        }
        DeviceKind::Inertial => {
            // 3-axis arrows around blue origin dot
            let r = s * 0.36;
            let axes = [
                Vec2::new(0.0, -r),
                Vec2::new(-r * 0.88, r * 0.62),
                Vec2::new(r * 0.88, r * 0.62),
            ];
            for dir in axes {
                let tip = c + dir;
                painter.line_segment([c, tip], stroke);
                let unit = dir.normalized();
                let perp = Vec2::new(-unit.y, unit.x);
                painter.add(eg::Shape::convex_polygon(
                    vec![
                        tip + unit * (s * 0.05),
                        tip - unit * (s * 0.10) + perp * (s * 0.08),
                        tip - unit * (s * 0.10) - perp * (s * 0.08),
                    ],
                    body,
                    Stroke::NONE,
                ));
            }
            painter.circle_filled(c, s * 0.11, accent);
            painter.circle_stroke(c, s * 0.15, Stroke::new((s * 0.03).max(1.0), p.panel));
        }
        DeviceKind::Distance => {
            // Sensor housing + double-headed range arrow + target wall
            let sensor = Rect::from_min_max(
                Pos2::new(rect.left() + s * 0.10, c.y - s * 0.24),
                Pos2::new(rect.left() + s * 0.32, c.y + s * 0.24),
            );
            painter.rect_stroke(sensor, s * 0.05, stroke, eg::StrokeKind::Inside);
            // Target wall on right
            let wx = rect.right() - s * 0.12;
            painter.line_segment(
                [Pos2::new(wx, c.y - s * 0.30), Pos2::new(wx, c.y + s * 0.30)],
                stroke,
            );
            // Double arrow
            let ax0 = sensor.right() + s * 0.07;
            let ax1 = wx - s * 0.07;
            painter.line_segment([Pos2::new(ax0, c.y), Pos2::new(ax1, c.y)], accent_stroke);
            let h = s * 0.10;
            painter.add(eg::Shape::convex_polygon(
                vec![
                    Pos2::new(ax0 - s * 0.03, c.y),
                    Pos2::new(ax0 + h, c.y - h * 0.75),
                    Pos2::new(ax0 + h, c.y + h * 0.75),
                ],
                accent,
                Stroke::NONE,
            ));
            painter.add(eg::Shape::convex_polygon(
                vec![
                    Pos2::new(ax1 + s * 0.03, c.y),
                    Pos2::new(ax1 - h, c.y - h * 0.75),
                    Pos2::new(ax1 - h, c.y + h * 0.75),
                ],
                accent,
                Stroke::NONE,
            ));
        }
        DeviceKind::Radio => {
            // Compact radio box + signal arcs
            let box_rect =
                Rect::from_center_size(c + Vec2::new(0.0, s * 0.14), Vec2::new(s * 0.44, s * 0.34));
            painter.rect_stroke(box_rect, s * 0.05, stroke, eg::StrokeKind::Inside);
            painter.circle_filled(box_rect.center(), s * 0.06, accent);
            for rad in [s * 0.22, s * 0.34] {
                let pts: Vec<Pos2> = (0..=14)
                    .map(|i| {
                        let a = -std::f32::consts::PI * 0.80
                            + (std::f32::consts::PI * 0.60) * (i as f32 / 14.0);
                        c + Vec2::new(a.cos() * rad, a.sin() * rad - s * 0.04)
                    })
                    .collect();
                painter.add(eg::Shape::line(pts, accent_stroke));
            }
        }
    }
}

pub(super) fn draw_direction_card(
    ui: &mut eg::Ui,
    is_motor: bool,
    reversed_choice: bool,
    selected: bool,
    gear_color: Color32,
) -> eg::Response {
    let p = Palette::from_ui(ui);
    let size = Vec2::new(136.0, 74.0);
    let (rect, response) = ui.allocate_exact_size(size, eg::Sense::click());
    let bg = if selected {
        p.raised.lerp_to_gamma(p.accent, 0.18)
    } else if response.hovered() {
        p.raised.lerp_to_gamma(p.text, 0.06)
    } else {
        p.raised
    };
    let border = if selected {
        Stroke::new(2.0_f32, p.accent)
    } else if response.hovered() {
        Stroke::new(1.2_f32, p.dim)
    } else {
        Stroke::new(1.0_f32, p.border)
    };
    let painter = ui.painter();
    painter.rect(rect, 8.0, bg, border, eg::StrokeKind::Inside);

    let c = rect.center();
    let hub_c = if is_motor {
        c + Vec2::new(-20.0, 6.0)
    } else {
        c + Vec2::new(-18.0, 6.0)
    };
    if is_motor {
        // Gear cartridge arc + 3 dots inside a rounded motor face
        painter.circle_filled(hub_c, 15.0, p.panel);
        painter.circle_stroke(hub_c, 15.0, Stroke::new(1.2_f32, p.border));
        painter.circle_filled(hub_c + Vec2::new(22.0, 0.0), 9.0, p.panel);
        painter.circle_filled(hub_c + Vec2::new(40.0, 0.0), 9.0, p.panel);
        painter.circle_stroke(
            hub_c + Vec2::new(22.0, 0.0),
            9.0,
            Stroke::new(1.0_f32, p.border),
        );
        painter.circle_stroke(
            hub_c + Vec2::new(40.0, 0.0),
            9.0,
            Stroke::new(1.0_f32, p.border),
        );
        let arc_pts: Vec<Pos2> = (0..=10)
            .map(|i| {
                let a = std::f32::consts::PI * 0.7 + std::f32::consts::PI * 0.6 * (i as f32 / 10.0);
                hub_c + Vec2::new(a.cos() * 21.0, a.sin() * 21.0)
            })
            .collect();
        painter.add(eg::Shape::line(arc_pts, Stroke::new(3.0_f32, gear_color)));
    } else {
        painter.circle_filled(hub_c, 14.0, p.panel);
        painter.circle_stroke(hub_c, 14.0, Stroke::new(1.5_f32, p.border));
        painter.circle_filled(hub_c + Vec2::new(34.0, 0.0), 10.0, p.panel);
        painter.circle_stroke(
            hub_c + Vec2::new(34.0, 0.0),
            10.0,
            Stroke::new(1.2_f32, p.border),
        );
        painter.circle_filled(hub_c + Vec2::new(34.0, 0.0), 4.0, p.dim);
    }

    // + or - glyph inside hub
    let sign = if reversed_choice { "-" } else { "+" };
    painter.text(
        hub_c,
        eg::Align2::CENTER_CENTER,
        sign,
        eg::FontId::proportional(17.0),
        p.text,
    );

    // Curved direction arrow above hub
    let arrow_color = if selected { p.accent } else { p.dim };
    let pts: Vec<Pos2> = (0..=12)
        .map(|i| {
            let t = i as f32 / 12.0;
            let a = if reversed_choice {
                -std::f32::consts::PI * 0.85 + std::f32::consts::PI * 0.65 * t
            } else {
                -std::f32::consts::PI * 0.20 - std::f32::consts::PI * 0.65 * t
            };
            hub_c + Vec2::new(a.cos() * 24.0, a.sin() * 24.0)
        })
        .collect();
    if let Some(&tip) = pts.last() {
        let dir = if reversed_choice {
            Vec2::new(1.0, 0.5).normalized()
        } else {
            Vec2::new(-1.0, 0.5).normalized()
        };
        let perp = Vec2::new(-dir.y, dir.x);
        painter.add(eg::Shape::line(pts, Stroke::new(2.4_f32, arrow_color)));
        painter.add(eg::Shape::convex_polygon(
            vec![
                tip + dir * 4.0,
                tip - dir * 6.0 + perp * 4.5,
                tip - dir * 6.0 - perp * 4.5,
            ],
            arrow_color,
            Stroke::NONE,
        ));
    }

    response
}

pub(super) fn motor_color(kind: Option<MotorKind>, p: Palette) -> Color32 {
    match kind {
        Some(MotorKind::Red) => p.red,
        Some(MotorKind::Green) => p.green,
        Some(MotorKind::Blue) => p.blue,
        Some(MotorKind::Exp) => p.dim,
        None => p.dim,
    }
}

pub(super) fn motor_ratio_label(kind: MotorKind) -> (&'static str, &'static str) {
    match kind {
        MotorKind::Red => ("36:1", "100 rpm"),
        MotorKind::Green => ("18:1", "200 rpm"),
        MotorKind::Blue => ("6:1", "600 rpm"),
        MotorKind::Exp => ("EXP", "5.5W"),
    }
}

pub(super) fn device_title(kind: DeviceKind) -> &'static str {
    match kind {
        DeviceKind::Motor => "Motor",
        DeviceKind::Rotation => "Rotation",
        DeviceKind::Inertial => "Inertial",
        DeviceKind::Distance => "Distance",
        DeviceKind::Radio => "Radio",
    }
}

pub(super) fn device_subtitle(kind: DeviceKind) -> &'static str {
    match kind {
        DeviceKind::Motor => "V5 Smart Motor",
        DeviceKind::Rotation => "Rotation Sensor",
        DeviceKind::Inertial => "IMU / Heading",
        DeviceKind::Distance => "Range Sensor",
        DeviceKind::Radio => "V5 Radio Link",
    }
}
