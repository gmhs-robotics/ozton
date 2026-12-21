//! Lean YAML hardware description editor (`robot.yaml`). Behavior stays in Rust.
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use eframe::egui as eg;
use ozton_robot::{self as d, Angle, Length, Robot};

mod devices;
mod icons;

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
    baseline: String,
    draft: Option<Robot>,
    pub dirty: bool,
    tab: usize,
    wizard: Option<devices::Wizard>,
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

pub(super) fn length(ui: &mut eg::Ui, label: &str, v: &mut Length) -> bool {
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

pub(super) fn angle(ui: &mut eg::Ui, label: &str, v: &mut Angle) -> bool {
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

    pub fn draft(&self) -> Option<&Robot> {
        self.draft.as_ref()
    }

    pub fn editing_device(&self) -> bool {
        self.wizard.is_some()
    }

    pub fn select_device(&mut self, key: &str) {
        if let Some(device) = self.draft.as_ref().and_then(|robot| robot.devices.get(key)) {
            self.tab = 1;
            self.wizard = Some(devices::Wizard::edit(key, device));
        }
    }

    pub fn device_draft(&self) -> Option<(&str, &d::Device, u8)> {
        match &self.wizard {
            Some(devices::Wizard::Configure {
                editing_key,
                device,
                port,
                ..
            }) => Some((editing_key.as_deref().unwrap_or(""), device, *port)),
            _ => None,
        }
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
            if ui
                .add_enabled_ui(!self.editing_device(), |ui| {
                    crate::theme::primary(ui, "Save robot.yaml")
                })
                .inner
                .clicked()
            {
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
        ui.add_enabled_ui(!self.editing_device(), |ui| {
            crate::theme::tabs(ui, &mut self.tab, &["Geometry", "Devices"]);
        });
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
                changed |= devices::devices_ui(ui, r, &mut self.wizard);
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
