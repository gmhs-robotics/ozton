//! Lean YAML hardware description editor (`robot.yaml`). Behavior stays in Rust.
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use egui_macroquad::egui as eg;
use ozton_hub::description::{self as d, Angle, DeviceKind, Length, MotorKind, Robot};

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
    baseline: String,
    draft: Option<Robot>,
    pub dirty: bool,
    tab: usize,
    message: String,
    new_file: bool,
}

fn atomic_write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    let parent = path.parent().unwrap_or(Path::new("."));
    let mut temp = tempfile::NamedTempFile::new_in(parent).map_err(|e| e.to_string())?;
    temp.write_all(bytes).map_err(|e| e.to_string())?;
    temp.as_file().sync_all().map_err(|e| e.to_string())?;
    temp.persist(path).map_err(|e| e.to_string())?;
    Ok(())
}

fn length(ui: &mut eg::Ui, label: &str, v: &mut Length) -> bool {
    let (mut unit, mut value) = match *v {
        Length::M(v) => (0, v),
        Length::Mm(v) => (1, v),
        Length::Cm(v) => (2, v),
        Length::In(v) => (3, v),
        Length::Ft(v) => (4, v),
    };
    let old = unit;
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label(label);
        changed |= ui
            .add(eg::DragValue::new(&mut value).speed(0.01).fixed_decimals(5))
            .changed();
        eg::ComboBox::from_id_salt(label)
            .selected_text(["m", "mm", "cm", "in", "ft"][unit])
            .show_ui(ui, |ui| {
                for (i, n) in ["m", "mm", "cm", "in", "ft"].iter().enumerate() {
                    ui.selectable_value(&mut unit, i, *n);
                }
            });
    });
    if old != unit {
        value = match unit {
            0 => v.metres(),
            1 => v.metres() / 0.001,
            2 => v.metres() / 0.01,
            3 => v.metres() / 0.0254,
            _ => v.metres() / 0.3048,
        };
        changed = true;
    }
    if changed {
        *v = match unit {
            0 => Length::M(value),
            1 => Length::Mm(value),
            2 => Length::Cm(value),
            3 => Length::In(value),
            _ => Length::Ft(value),
        };
    }
    changed
}

fn angle(ui: &mut eg::Ui, label: &str, v: &mut Angle) -> bool {
    let (mut rad, mut value) = match *v {
        Angle::Deg(v) => (false, v),
        Angle::Rad(v) => (true, v),
    };
    let old = rad;
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label(label);
        changed |= ui
            .add(eg::DragValue::new(&mut value).speed(0.1).fixed_decimals(4))
            .changed();
        ui.selectable_value(&mut rad, false, "deg");
        ui.selectable_value(&mut rad, true, "rad");
    });
    if old != rad {
        value = if rad {
            v.degrees().to_radians()
        } else {
            v.degrees()
        };
        changed = true;
    }
    if changed {
        *v = if rad {
            Angle::Rad(value)
        } else {
            Angle::Deg(value)
        };
    }
    changed
}

impl DescriptionEditor {
    pub fn open(&mut self, root: &Path) {
        *self = Self::default();
        let path = d::source_path(root);
        if let Ok(source) = fs::read_to_string(&path) {
            match Robot::parse(&source) {
                Ok(r) => {
                    self.root = Some(root.to_owned());
                    self.baseline = source;
                    self.draft = Some(r);
                }
                Err(e) => self.message = e.to_string(),
            }
        }
    }

    pub fn create(&mut self, root: &Path, name: String) {
        *self = Self::default();
        self.root = Some(root.to_owned());
        self.draft = Some(Robot::draft(name));
        self.new_file = true;
        self.dirty = true;
    }

    pub fn active(&self) -> bool {
        self.draft.is_some()
    }

    pub fn has_changes(&self) -> bool {
        self.dirty
    }

    fn save(&mut self) -> Result<Robot, String> {
        let root = self.root.as_ref().ok_or("No project")?;
        let draft = self.draft.as_ref().ok_or("No description")?;
        let path = d::source_path(root);
        if self.new_file {
            if path.exists() {
                return Err("robot.yaml already exists; reopen project".into());
            }
        } else if fs::read_to_string(&path).map_err(|e| e.to_string())? != self.baseline {
            return Err("robot.yaml changed externally; reopen project before saving".into());
        }
        let source = if self.dirty {
            draft.to_yaml().map_err(|e| e.to_string())?
        } else {
            self.baseline.clone()
        };
        atomic_write(&path, source.as_bytes())?;
        self.baseline = source;
        self.new_file = false;
        self.dirty = false;
        self.message = "Saved robot.yaml".into();
        Ok(draft.clone())
    }

    pub fn ui(&mut self, ui: &mut eg::Ui) -> Option<Robot> {
        let mut saved = None;
        ui.horizontal(|ui| {
            if crate::theme::primary(ui, "Save robot.yaml").clicked() {
                match self.save() {
                    Ok(r) => saved = Some(r),
                    Err(e) => self.message = e,
                }
            }
            if ui
                .button(if self.new_file {
                    "Discard draft"
                } else {
                    "Reload"
                })
                .clicked()
            {
                if let Some(root) = self.root.clone() {
                    self.open(&root);
                }
            }
        });
        ui.label("robot.yaml defines physical chassis geometry, smart ports, and sensor mounts. Motion and controller settings stay in Rust.");
        crate::theme::tabs(ui, &mut self.tab, &["Geometry", "Devices"]);
        let Some(r) = &mut self.draft else {
            return saved;
        };
        let mut changed = false;
        match self.tab {
            0 => {
                changed |= ui.text_edit_singleline(&mut r.name).changed();
                for (label, v) in [
                    ("Left", &mut r.geometry.left),
                    ("Right", &mut r.geometry.right),
                    ("Rear", &mut r.geometry.rear),
                    ("Front", &mut r.geometry.front),
                ] {
                    changed |= length(ui, label, v);
                }
                let mut height = r.geometry.height.is_some();
                if ui.checkbox(&mut height, "Height measured").changed() {
                    r.geometry.height = height.then_some(Length::Mm(350.0));
                    changed = true;
                }
                if let Some(v) = &mut r.geometry.height {
                    changed |= length(ui, "Height", v);
                }
                ui.heading("Tracking origin in survey coordinates");
                for (i, label) in ["Origin right", "Origin forward", "Origin up"]
                    .iter()
                    .enumerate()
                {
                    changed |= length(ui, label, &mut r.geometry.tracking_origin[i]);
                }
            }
            _ => {
                let mut remove = None;
                for (name, device) in &mut r.devices {
                    ui.push_id(name, |ui| {
                        let label_text = device.display_label(name);
                        ui.collapsing(
                            format!("{:02} / {name} ({label_text})", device.port),
                            |ui| {
                                let mut custom_label = device.label.clone().unwrap_or_default();
                                if ui
                                    .horizontal(|ui| {
                                        ui.label("Label");
                                        ui.text_edit_singleline(&mut custom_label).changed()
                                    })
                                    .inner
                                {
                                    device.label =
                                        (!custom_label.trim().is_empty()).then_some(custom_label);
                                    changed = true;
                                }
                                changed |= ui
                                    .add(
                                        eg::DragValue::new(&mut device.port)
                                            .range(1..=21)
                                            .prefix("Smart port "),
                                    )
                                    .changed();
                                ui.horizontal_wrapped(|ui| {
                                    for (label, kind) in [
                                        ("Motor", DeviceKind::Motor),
                                        ("Rotation", DeviceKind::Rotation),
                                        ("IMU", DeviceKind::Inertial),
                                        ("Range", DeviceKind::Distance),
                                        ("Radio", DeviceKind::Radio),
                                    ] {
                                        if ui.selectable_label(device.kind == kind, label).clicked()
                                            && device.kind != kind
                                        {
                                            device.kind = kind;
                                            if kind == DeviceKind::Motor && device.gearset.is_none()
                                            {
                                                device.gearset = Some(MotorKind::Blue);
                                            } else if kind != DeviceKind::Motor {
                                                device.gearset = None;
                                            }
                                            if !matches!(
                                                kind,
                                                DeviceKind::Motor | DeviceKind::Rotation
                                            ) {
                                                device.reversed = false;
                                            }
                                            changed = true;
                                        }
                                    }
                                });
                                match device.kind {
                                    DeviceKind::Motor => {
                                        ui.horizontal(|ui| {
                                            for kind in [
                                                MotorKind::Red,
                                                MotorKind::Green,
                                                MotorKind::Blue,
                                                MotorKind::Exp,
                                            ] {
                                                changed |= ui
                                                    .selectable_value(
                                                        &mut device.gearset,
                                                        Some(kind),
                                                        format!("{kind:?}"),
                                                    )
                                                    .changed();
                                            }
                                        });
                                        changed |=
                                            ui.checkbox(&mut device.reversed, "Reversed").changed();
                                    }
                                    DeviceKind::Rotation => {
                                        changed |=
                                            ui.checkbox(&mut device.reversed, "Reversed").changed();
                                    }
                                    _ => {}
                                }
                                let mut mounted = device.mount.is_some();
                                if ui.checkbox(&mut mounted, "Surveyed mount").changed() {
                                    device.mount = mounted.then_some(d::Mount {
                                        right: Length::Mm(0.0),
                                        forward: Length::Mm(0.0),
                                        up: Length::Mm(0.0),
                                        yaw: Angle::Deg(0.0),
                                    });
                                    changed = true;
                                }
                                if let Some(m) = &mut device.mount {
                                    changed |= length(ui, "Right", &mut m.right);
                                    changed |= length(ui, "Forward", &mut m.forward);
                                    changed |= length(ui, "Up", &mut m.up);
                                    changed |= angle(ui, "Yaw CCW from forward", &mut m.yaw);
                                }
                                if ui.button("Remove device").clicked() {
                                    remove = Some(name.clone());
                                }
                            },
                        );
                    });
                }
                if let Some(name) = remove {
                    r.devices.remove(&name);
                    changed = true;
                }
                if ui.button("Add device").clicked() {
                    if let Some(port) =
                        (1..=21).find(|port| !r.devices.values().any(|v| v.port == *port))
                    {
                        if let Some(name) = (1..)
                            .map(|i| format!("device_{i}"))
                            .find(|name| !r.devices.contains_key(name))
                        {
                            r.devices.insert(
                                name,
                                d::Device {
                                    port,
                                    kind: DeviceKind::Motor,
                                    gearset: Some(MotorKind::Blue),
                                    reversed: false,
                                    label: None,
                                    mount: None,
                                },
                            );
                            changed = true;
                        }
                    }
                }
                ui.small("Adding, renaming, or removing devices updates the generated `Hardware` fields in Rust.");
            }
        }
        if changed {
            self.dirty = true;
        }
        match r.validate() {
            Ok(()) => {
                ui.colored_label(
                    crate::theme::Palette::from_ui(ui).green,
                    "VALID DESCRIPTION",
                );
            }
            Err(e) => {
                ui.colored_label(crate::theme::Palette::from_ui(ui).red, e.to_string());
            }
        }
        if self.has_changes() {
            ui.label("Unsaved robot.yaml changes");
        }
        if !self.message.is_empty() {
            ui.label(&self.message);
        }
        saved
    }
}
