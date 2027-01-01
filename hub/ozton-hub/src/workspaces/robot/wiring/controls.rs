use gpui::{prelude::*, *};
use ozton_robot::{DeviceKind, MotorKind};

use crate::{theme::ui_px, ui::icons::icon_sized, Form};

pub(super) fn part(kind: DeviceKind) -> (&'static str, &'static str) {
    match kind {
        DeviceKind::Motor => ("Motor", "motor"),
        DeviceKind::Inertial => ("Inertial", "sim"),
        DeviceKind::Distance => ("Distance", "ruler"),
        DeviceKind::Rotation => ("Rotation", "rotate_cw"),
        DeviceKind::Radio => ("Radio", "radio"),
    }
}

pub(super) fn device_row(
    ui: &mut Form,
    icon: &'static str,
    label: &str,
    detail: &str,
    port: String,
) -> bool {
    let p = ui.p;
    let add = icon == "plus";
    ui.custom_action((icon, label, detail), |id, enabled| {
        let row = div()
            .id(id)
            .role(Role::Button)
            .aria_label(format!("{label} {detail} {port}"))
            .flex()
            .items_center()
            .gap_2()
            .w_full()
            .min_h(ui_px(44.))
            .py_1()
            .child(icon_sized(icon, if add { p.accent } else { p.text }, 24.))
            .child(
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .child(
                        div()
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(if add { p.accent } else { p.text })
                            .truncate()
                            .child(label.to_owned()),
                    )
                    .when(!detail.is_empty(), |el| {
                        el.child(
                            div()
                                .truncate()
                                .text_size(ui_px(12.))
                                .text_color(p.muted)
                                .child(detail.to_owned()),
                        )
                    }),
            )
            .when(!port.is_empty(), |el| {
                el.child(
                    div()
                        .flex_none()
                        .rounded_md()
                        .bg(p.accent)
                        .text_color(p.on_action)
                        .min_w(ui_px(30.))
                        .px_1p5()
                        .py_1()
                        .text_center()
                        .font_weight(FontWeight::BOLD)
                        .child(port),
                )
            });
        if enabled {
            crate::ui::interactive(row, p).hover(move |s| s.bg(p.raised))
        } else {
            row
        }
    })
}

pub(super) fn grid<T>(
    ui: &mut Form,
    items: &[T],
    columns: usize,
    mut cell: impl FnMut(&mut Form, &T),
) {
    for row in items.chunks(columns) {
        ui.container(div().flex().w_full().gap_1().min_w_0(), |ui| {
            for item in row {
                cell(ui, item);
            }
            for _ in row.len()..columns {
                ui.push(div().flex_1().min_w_0());
            }
        });
    }
}

pub(super) fn tile(ui: &mut Form, label: &str, icon: &'static str, available: bool) -> bool {
    let p = ui.p;
    ui.enabled(available, |ui| {
        ui.custom_action(label, |id, enabled| {
            let node = div()
                .id(id)
                .role(Role::Button)
                .aria_label(label.to_owned())
                .flex_1()
                .min_w_0()
                .flex()
                .flex_col()
                .items_center()
                .justify_center()
                .gap_1()
                .rounded_md()
                .h(ui_px(76.))
                .child(icon_sized(icon, p.text, 34.))
                .child(
                    div()
                        .text_size(ui_px(11.))
                        .line_height(ui_px(13.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_center()
                        .child(label.to_uppercase()),
                );
            if enabled {
                crate::ui::interactive(node, p).hover(move |s| s.bg(p.raised).text_color(p.accent))
            } else {
                node.opacity(0.38)
            }
        })
    })
}

pub(in crate::workspaces::robot) fn ports(
    ui: &mut Form,
    letters: bool,
    mut status: impl FnMut(u8) -> (bool, bool),
) -> Option<u8> {
    let mut clicked = None;
    let p = ui.p;
    let entries: Vec<_> = (1..=if letters { 8 } else { 21 }).collect();
    grid(ui, &entries, if letters { 4 } else { 7 }, |ui, &port| {
        let (available, selected) = status(port);
        let label = if letters {
            char::from(b'A' + port - 1).to_string()
        } else {
            port.to_string()
        };
        if ui.enabled(available, |ui| {
            ui.custom_action(("port", port), |id, enabled| {
                let node = div()
                    .id(id)
                    .role(Role::Button)
                    .aria_label(format!("Port {label}"))
                    .min_w_0()
                    .flex_1()
                    .flex()
                    .items_center()
                    .justify_center()
                    .h(ui_px(36.))
                    .rounded_md()
                    .font_weight(FontWeight::SEMIBOLD)
                    .bg(if selected { p.text } else { p.accent })
                    .text_color(if selected { p.bg } else { p.on_action })
                    .child(label);
                if enabled {
                    crate::ui::interactive(node, p).hover(move |s| s.bg(p.text).text_color(p.bg))
                } else {
                    node.opacity(0.28)
                }
            })
        }) {
            clicked = Some(port)
        }
    });
    clicked
}

pub(in crate::workspaces::robot) fn motor(ui: &mut Form, gear: &mut Option<MotorKind>) -> bool {
    let p = ui.p;
    let mut changed = false;
    ui.label("Gear cartridge (RPM)");
    grid(
        ui,
        &[
            (MotorKind::Red, "100", p.red),
            (MotorKind::Green, "200", p.green),
            (MotorKind::Blue, "600", p.blue),
            (MotorKind::Exp, "5.5 W", p.dim),
        ],
        4,
        |ui, &(kind, label, color)| {
            let selected = *gear == Some(kind);
            if ui.custom_action(label, |id, enabled| {
                let node = div()
                    .id(id)
                    .role(Role::Button)
                    .aria_label(format!("Cartridge {label}"))
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .gap_1()
                    .items_center()
                    .justify_center()
                    .h(ui_px(32.))
                    .when(selected, |el| el.bg(p.raised).text_color(p.accent))
                    .rounded_md()
                    .child(div().size(ui_px(8.)).rounded_full().bg(color))
                    .child(label);
                if enabled {
                    crate::ui::interactive(node, p).hover(move |s| s.bg(p.raised))
                } else {
                    node
                }
            }) {
                *gear = Some(kind);
                changed = !selected
            }
        },
    );
    changed
}

pub(in crate::workspaces::robot) fn direction(ui: &mut Form, reversed: &mut bool) -> bool {
    let prior = *reversed;
    ui.label("Direction");
    ui.segmented(|ui| {
        ui.seg(reversed, false, "Forward");
        ui.seg(reversed, true, "Reverse");
    });
    prior != *reversed
}
