//! VEXcode-inspired device list and 3-step Add / Edit flow for Ozton devices.
use eg::{CornerRadius, RichText, Stroke, Vec2};
use eframe::egui as eg;
use ozton_robot::{self as d, Angle, Device, DeviceKind, Length, MotorKind, Robot};

use super::{
    angle,
    icons::{
        device_subtitle, device_title, draw_device, draw_direction_card, motor_color,
        motor_ratio_label,
    },
    length,
};
use crate::theme::{self, Palette};

const OZTON_DEVICE_KINDS: [DeviceKind; 5] = [
    DeviceKind::Motor,
    DeviceKind::Rotation,
    DeviceKind::Inertial,
    DeviceKind::Distance,
    DeviceKind::Radio,
];

#[derive(Clone)]
pub(super) enum Wizard {
    PickKind,
    PickPort {
        kind: DeviceKind,
        editing_key: Option<String>,
        draft: Option<Device>,
        label_input: String,
    },
    Configure {
        editing_key: Option<String>,
        port: u8,
        device: Device,
        label_input: String,
    },
}

impl Wizard {
    pub(super) fn edit(key: &str, device: &Device) -> Self {
        Self::Configure {
            editing_key: Some(key.to_owned()),
            port: device.port,
            device: device.clone(),
            label_input: device.display_label(key),
        }
    }
}

fn port_badge(ui: &mut eg::Ui, text: &str, clickable: bool) -> eg::Response {
    let p = Palette::from_ui(ui);
    let size = Vec2::new(34.0, 34.0);
    let sense = if clickable {
        eg::Sense::click()
    } else {
        eg::Sense::hover()
    };
    let (rect, response) = ui.allocate_exact_size(size, sense);
    let fill = if clickable && response.hovered() {
        p.blue.lerp_to_gamma(eg::Color32::WHITE, 0.16)
    } else {
        p.blue
    };
    // Subtle tab on top like a V5 smart port connector
    let tab = eg::Rect::from_center_size(
        eg::Pos2::new(rect.center().x, rect.top() + 2.0),
        Vec2::new(14.0, 6.0),
    );
    ui.painter().rect_filled(tab, 2.0, fill);
    let body = eg::Rect::from_min_max(eg::Pos2::new(rect.left(), rect.top() + 4.0), rect.max);
    ui.painter().rect_filled(body, 5.0, fill);
    ui.painter().text(
        body.center(),
        eg::Align2::CENTER_CENTER,
        text,
        eg::FontId::proportional(14.5),
        eg::Color32::WHITE,
    );
    response
}

fn next_device_name(robot: &Robot, kind: DeviceKind) -> String {
    let prefix = match kind {
        DeviceKind::Motor => "motor",
        DeviceKind::Rotation => "rotation",
        DeviceKind::Inertial => "imu",
        DeviceKind::Distance => "range",
        DeviceKind::Radio => "radio",
    };
    (1..)
        .map(|i| format!("{prefix}_{i}"))
        .find(|name| !robot.devices.contains_key(name))
        .unwrap_or_else(|| format!("{prefix}_new"))
}

fn default_label(kind: DeviceKind, port: u8) -> String {
    format!("{}{port}", device_title(kind))
}

fn slugify(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut prev_underscore = true;
    for ch in input.chars() {
        if ch.is_ascii_alphanumeric() {
            out.push(ch.to_ascii_lowercase());
            prev_underscore = false;
        } else if !prev_underscore {
            out.push('_');
            prev_underscore = true;
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    out
}

pub(super) fn devices_ui(ui: &mut eg::Ui, r: &mut Robot, wizard: &mut Option<Wizard>) -> bool {
    let mut changed = false;
    if let Some(state) = wizard.take() {
        let (next, did_change) = wizard_ui(ui, r, state);
        *wizard = next;
        changed |= did_change;
        return changed;
    }

    let p = Palette::from_ui(ui);
    ui.horizontal(|ui| {
        if theme::primary(ui, "+  Add device").clicked() {
            *wizard = Some(Wizard::PickKind);
        }
        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
            ui.label(
                RichText::new(format!("{} / 21 ports", r.devices.len()))
                    .small()
                    .color(p.dim),
            );
        });
    });
    ui.add_space(4.0);

    if r.devices.is_empty() {
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.vertical_centered(|ui| {
                ui.add_space(12.0);
                ui.label(RichText::new("No devices configured").strong());
                ui.label(
                    RichText::new("Add motors, rotation, inertial, distance, or radio devices.")
                        .small()
                        .color(p.dim),
                );
                ui.add_space(10.0);
                if theme::primary(ui, "+  Add first device").clicked() {
                    *wizard = Some(Wizard::PickKind);
                }
                ui.add_space(12.0);
            });
        });
        return changed;
    }

    if r.devices.values().any(|device| device.mount.is_some()) {
        ui.small("Select a port in the preview to edit its device and mount.");
    }
    let mut entries: Vec<(String, Device)> = r
        .devices
        .iter()
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    entries.sort_by_key(|(name, d)| (d.port, name.clone()));

    let mut edit_target = None;
    let mut remove_target = None;

    for (name, device) in entries {
        ui.push_id(&name, |ui| {
            let display = device.display_label(&name);
            let frame_resp = eg::Frame::new()
                .fill(p.panel)
                .stroke(Stroke::new(1.0_f32, p.border))
                .corner_radius(CornerRadius::same(7))
                .inner_margin(eg::Margin::symmetric(10, 8))
                .show(ui, |ui| {
                    ui.set_min_width(ui.available_width());
                    ui.horizontal(|ui| {
                        draw_device(ui, device.kind, 34.0);
                        ui.add_space(4.0);
                        ui.vertical(|ui| {
                            ui.spacing_mut().item_spacing.y = 2.0;
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(&display).strong());
                                ui.label(
                                    RichText::new(format!("({name})"))
                                        .small()
                                        .monospace()
                                        .color(p.dim),
                                );
                            });
                            ui.horizontal_wrapped(|ui| {
                                ui.label(
                                    RichText::new(device_title(device.kind))
                                        .small()
                                        .color(p.dim),
                                );
                                if device.kind == DeviceKind::Motor {
                                    if let Some(gear) = device.gearset {
                                        let (ratio, rpm) = motor_ratio_label(gear);
                                        let dot = motor_color(Some(gear), p);
                                        ui.label(
                                            RichText::new(format!("● {ratio} {rpm}"))
                                                .small()
                                                .color(dot),
                                        );
                                    }
                                }
                                if matches!(device.kind, DeviceKind::Motor | DeviceKind::Rotation)
                                    && device.reversed
                                {
                                    ui.label(RichText::new("REV").small().color(p.yellow));
                                }
                                if device.mount.is_some() {
                                    ui.label(RichText::new("Mounted").small().color(p.green));
                                }
                            });
                        });
                        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                            let badge = port_badge(ui, &device.port.to_string(), true)
                                .on_hover_text("Click to configure device");
                            if badge.clicked() {
                                edit_target = Some((name.clone(), device.clone()));
                            }
                            if ui.small_button("Edit").clicked() {
                                edit_target = Some((name.clone(), device.clone()));
                            }
                            if ui
                                .small_button("×")
                                .on_hover_text("Remove device")
                                .clicked()
                            {
                                remove_target = Some(name.clone());
                            }
                        });
                    });
                });
            if frame_resp.response.interact(eg::Sense::click()).clicked() {
                edit_target = Some((name.clone(), device.clone()));
            }
        });
    }

    if let Some(name) = remove_target {
        r.devices.remove(&name);
        changed = true;
    } else if let Some((key, device)) = edit_target {
        *wizard = Some(Wizard::edit(&key, &device));
    }

    ui.add_space(4.0);
    ui.small(
        "Adding, renaming, or removing devices updates the generated `Hardware` fields in Rust.",
    );
    changed
}

fn wizard_ui(ui: &mut eg::Ui, r: &mut Robot, state: Wizard) -> (Option<Wizard>, bool) {
    let p = Palette::from_ui(ui);
    let mut changed = false;
    let mut next: Option<Wizard> = Some(state.clone());

    eg::Frame::new()
        .fill(p.panel)
        .stroke(Stroke::new(1.0_f32, p.border))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(eg::Margin::same(14))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            match state {
                Wizard::PickKind => {
                    // Header
                    ui.horizontal(|ui| {
                        let (plus_rect, _) =
                            ui.allocate_exact_size(Vec2::splat(30.0), eg::Sense::hover());
                        ui.painter()
                            .circle_filled(plus_rect.center(), 14.0, p.raised);
                        ui.painter().circle_stroke(
                            plus_rect.center(),
                            14.0,
                            Stroke::new(1.0_f32, p.border),
                        );
                        ui.painter().text(
                            plus_rect.center(),
                            eg::Align2::CENTER_CENTER,
                            "+",
                            eg::FontId::proportional(20.0),
                            p.blue,
                        );
                        ui.heading("Add a device");
                    });
                    ui.separator();
                    ui.add_space(4.0);
                    ui.label(RichText::new("Select a device").strong().color(p.accent));
                    ui.add_space(6.0);

                    let avail = ui.available_width();
                    let cols = if avail >= 340.0 { 3 } else { 2 };
                    let gap = 10.0;
                    let card_w = ((avail - gap * (cols - 1) as f32) / cols as f32).max(96.0);
                    let card_h = 98.0;

                    eg::Grid::new("device_kind_grid")
                        .spacing([gap, gap])
                        .show(ui, |ui| {
                            for (idx, kind) in OZTON_DEVICE_KINDS.iter().copied().enumerate() {
                                let (rect, resp) = ui.allocate_exact_size(
                                    Vec2::new(card_w, card_h),
                                    eg::Sense::click(),
                                );
                                let fill = if resp.hovered() {
                                    p.raised.lerp_to_gamma(p.accent, 0.14)
                                } else {
                                    p.raised
                                };
                                let stroke = if resp.hovered() {
                                    Stroke::new(1.5_f32, p.accent)
                                } else {
                                    Stroke::new(1.0_f32, p.border)
                                };
                                ui.painter()
                                    .rect(rect, 8.0, fill, stroke, eg::StrokeKind::Inside);
                                let icon_rect = eg::Rect::from_center_size(
                                    eg::Pos2::new(rect.center().x, rect.top() + 34.0),
                                    Vec2::splat(46.0),
                                );
                                super::icons::paint_device(ui.painter(), icon_rect, kind, p);
                                ui.painter().text(
                                    eg::Pos2::new(rect.center().x, rect.bottom() - 28.0),
                                    eg::Align2::CENTER_CENTER,
                                    device_title(kind).to_uppercase(),
                                    eg::FontId::proportional(12.5),
                                    p.text,
                                );
                                ui.painter().text(
                                    eg::Pos2::new(rect.center().x, rect.bottom() - 12.0),
                                    eg::Align2::CENTER_CENTER,
                                    device_subtitle(kind),
                                    eg::FontId::proportional(10.0),
                                    p.dim,
                                );
                                if resp.clicked() {
                                    next = Some(Wizard::PickPort {
                                        kind,
                                        editing_key: None,
                                        draft: None,
                                        label_input: String::new(),
                                    });
                                }
                                if (idx + 1) % cols == 0 {
                                    ui.end_row();
                                }
                            }
                        });

                    ui.add_space(12.0);
                    ui.separator();
                    ui.horizontal(|ui| {
                        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                            if ui.button("Cancel").clicked() {
                                next = None;
                            }
                        });
                    });
                }

                Wizard::PickPort {
                    kind,
                    editing_key,
                    draft,
                    label_input,
                } => {
                    ui.horizontal(|ui| {
                        draw_device(ui, kind, 34.0);
                        ui.heading(device_title(kind));
                        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                            let badge_text = draft
                                .as_ref()
                                .map(|d| d.port.to_string())
                                .unwrap_or_else(|| "+".into());
                            port_badge(ui, &badge_text, false);
                        });
                    });
                    ui.separator();
                    ui.add_space(4.0);
                    ui.label(RichText::new("Select a port").strong().color(p.accent));
                    ui.add_space(8.0);

                    let avail = ui.available_width();
                    let gap = 7.0;
                    let btn_w = ((avail - gap * 6.0) / 7.0).clamp(32.0, 56.0);
                    let btn_h = btn_w.clamp(34.0, 44.0);

                    for row in 0..3 {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = gap;
                            for col in 0..7 {
                                let port = (row * 7 + col + 1) as u8;
                                let occupant = r
                                    .devices
                                    .iter()
                                    .find(|(k, d)| {
                                        d.port == port && editing_key.as_deref() != Some(k.as_str())
                                    })
                                    .map(|(k, d)| d.display_label(k));
                                let is_current = draft.as_ref().is_some_and(|d| d.port == port);
                                let taken = occupant.is_some();

                                let fill = if is_current {
                                    p.accent
                                } else if taken {
                                    p.raised
                                } else {
                                    p.blue
                                };
                                let fg = if is_current {
                                    if ui.visuals().dark_mode {
                                        theme::rgb(0x121317)
                                    } else {
                                        eg::Color32::WHITE
                                    }
                                } else if taken {
                                    p.dimmer
                                } else {
                                    eg::Color32::WHITE
                                };
                                let btn = eg::Button::new(
                                    RichText::new(port.to_string()).strong().color(fg),
                                )
                                .fill(fill)
                                .stroke(if taken {
                                    Stroke::new(1.0_f32, p.border)
                                } else {
                                    Stroke::NONE
                                })
                                .corner_radius(CornerRadius::same(7))
                                .min_size(Vec2::new(btn_w, btn_h));

                                let resp = ui.add_enabled(!taken, btn);
                                let resp = if let Some(who) = occupant {
                                    resp.on_disabled_hover_text(format!("In use by {who}"))
                                } else {
                                    resp.on_hover_text(format!("Smart port {port}"))
                                };
                                if resp.clicked() {
                                    let mut device = draft.clone().unwrap_or(Device {
                                        port,
                                        kind,
                                        gearset: (kind == DeviceKind::Motor)
                                            .then_some(MotorKind::Blue),
                                        reversed: false,
                                        label: None,
                                        mount: None,
                                    });
                                    device.port = port;
                                    let label = if label_input.trim().is_empty() {
                                        default_label(kind, port)
                                    } else {
                                        label_input.clone()
                                    };
                                    next = Some(Wizard::Configure {
                                        editing_key: editing_key.clone(),
                                        port,
                                        device,
                                        label_input: label,
                                    });
                                }
                            }
                        });
                    }

                    ui.add_space(12.0);
                    ui.separator();
                    ui.horizontal(|ui| {
                        if ui.button("< Back").clicked() {
                            next = if let (Some(key), Some(d)) = (editing_key, draft) {
                                Some(Wizard::Configure {
                                    port: d.port,
                                    editing_key: Some(key),
                                    device: d,
                                    label_input,
                                })
                            } else {
                                Some(Wizard::PickKind)
                            };
                        }
                        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                            if ui.button("Cancel").clicked() {
                                next = None;
                            }
                        });
                    });
                }

                Wizard::Configure {
                    editing_key,
                    port,
                    mut device,
                    mut label_input,
                } => {
                    let mut back_to_port = false;
                    ui.horizontal(|ui| {
                        draw_device(ui, device.kind, 34.0);
                        ui.add(
                            eg::TextEdit::singleline(&mut label_input)
                                .hint_text(default_label(device.kind, port))
                                .desired_width((ui.available_width() - 52.0).max(120.0)),
                        );
                        if port_badge(ui, &port.to_string(), true)
                            .on_hover_text("Click to change smart port")
                            .clicked()
                        {
                            back_to_port = true;
                        }
                    });
                    ui.separator();

                    let mut should_commit = false;
                    let mut should_remove = false;
                    let mut go_back = false;
                    let mut cancel = false;

                    match device.kind {
                        DeviceKind::Motor => {
                            ui.add_space(4.0);
                            ui.label(RichText::new("Direction").strong().color(p.accent));
                            let gear_col = motor_color(device.gearset, p);
                            ui.horizontal_wrapped(|ui| {
                                ui.vertical(|ui| {
                                    ui.label(
                                        RichText::new("Forward")
                                            .small()
                                            .color(if !device.reversed { p.text } else { p.dim }),
                                    );
                                    if draw_direction_card(
                                        ui,
                                        true,
                                        false,
                                        !device.reversed,
                                        gear_col,
                                    )
                                    .clicked()
                                    {
                                        device.reversed = false;
                                    }
                                });
                                ui.add_space(8.0);
                                ui.vertical(|ui| {
                                    ui.label(
                                        RichText::new("Reverse")
                                            .small()
                                            .color(if device.reversed { p.text } else { p.dim }),
                                    );
                                    if draw_direction_card(
                                        ui,
                                        true,
                                        true,
                                        device.reversed,
                                        gear_col,
                                    )
                                    .clicked()
                                    {
                                        device.reversed = true;
                                    }
                                });
                            });
                            ui.add_space(6.0);
                            ui.label(RichText::new("Gear Cartridge").strong().color(p.accent));
                            ui.horizontal_wrapped(|ui| {
                                for kind in [
                                    MotorKind::Red,
                                    MotorKind::Green,
                                    MotorKind::Blue,
                                    MotorKind::Exp,
                                ] {
                                    let (ratio, rpm) = motor_ratio_label(kind);
                                    let dot = motor_color(Some(kind), p);
                                    let active = device.gearset == Some(kind);
                                    let text = RichText::new(format!("● {ratio}  {rpm}"))
                                        .color(if active { p.text } else { dot });
                                    if ui.selectable_label(active, text).clicked() {
                                        device.gearset = Some(kind);
                                    }
                                }
                            });
                        }
                        DeviceKind::Rotation => {
                            ui.add_space(4.0);
                            ui.label(RichText::new("Rotation Direction").strong().color(p.accent));
                            ui.horizontal_wrapped(|ui| {
                                ui.vertical(|ui| {
                                    ui.label(
                                        RichText::new("Normal")
                                            .small()
                                            .color(if !device.reversed { p.text } else { p.dim }),
                                    );
                                    if draw_direction_card(
                                        ui,
                                        false,
                                        false,
                                        !device.reversed,
                                        p.blue,
                                    )
                                    .clicked()
                                    {
                                        device.reversed = false;
                                    }
                                });
                                ui.add_space(8.0);
                                ui.vertical(|ui| {
                                    ui.label(
                                        RichText::new("Reverse")
                                            .small()
                                            .color(if device.reversed { p.text } else { p.dim }),
                                    );
                                    if draw_direction_card(ui, false, true, device.reversed, p.blue)
                                        .clicked()
                                    {
                                        device.reversed = true;
                                    }
                                });
                            });
                        }
                        _ => {
                            ui.add_space(4.0);
                            ui.label(
                                RichText::new(device_subtitle(device.kind))
                                    .small()
                                    .color(p.dim),
                            );
                        }
                    }

                    if matches!(device.kind, DeviceKind::Motor | DeviceKind::Rotation) {
                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut device.reversed, false, "Normal");
                            ui.selectable_value(&mut device.reversed, true, "Reverse");
                        });
                    }

                    ui.add_space(6.0);
                    let mut mounted = device.mount.is_some();
                    if ui.checkbox(&mut mounted, "Surveyed mount").changed() {
                        device.mount = mounted.then_some(d::Mount {
                            right: Length::Mm(0.0),
                            forward: Length::Mm(0.0),
                            up: Length::Mm(0.0),
                            yaw: Angle::Deg(0.0),
                        });
                    }
                    if let Some(m) = &mut device.mount {
                        length(ui, "Right", &mut m.right);
                        length(ui, "Forward", &mut m.forward);
                        length(ui, "Up", &mut m.up);
                        angle(ui, "Yaw CCW from forward", &mut m.yaw);
                    }

                    ui.add_space(10.0);
                    ui.separator();
                    ui.horizontal(|ui| {
                        if ui.button("< Back").clicked() {
                            go_back = true;
                        }
                        if editing_key.is_some()
                            && ui.button(RichText::new("Remove").color(p.red)).clicked()
                        {
                            should_remove = true;
                        }
                        ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                            if theme::primary(ui, "Done").clicked() {
                                should_commit = true;
                            }
                            if ui.button("Cancel").clicked() {
                                cancel = true;
                            }
                        });
                    });

                    if should_remove {
                        if let Some(key) = editing_key {
                            r.devices.remove(&key);
                            changed = true;
                        }
                        next = None;
                    } else if should_commit {
                        let trimmed = label_input.trim();
                        device.port = port;
                        device.label = (!trimmed.is_empty()).then(|| trimmed.to_owned());
                        let key = editing_key.unwrap_or_else(|| {
                            let base = slugify(trimmed);
                            if !base.is_empty() && !r.devices.contains_key(&base) {
                                base
                            } else {
                                next_device_name(r, device.kind)
                            }
                        });
                        r.devices.insert(key, device);
                        changed = true;
                        next = None;
                    } else if back_to_port || go_back {
                        next = Some(Wizard::PickPort {
                            kind: device.kind,
                            editing_key,
                            draft: Some(device),
                            label_input,
                        });
                    } else if cancel {
                        next = None;
                    } else {
                        next = Some(Wizard::Configure {
                            editing_key,
                            port,
                            device,
                            label_input,
                        });
                    }
                }
            }
        });

    (next, changed)
}
