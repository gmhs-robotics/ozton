//! Lean YAML hardware description editor (`robot.yaml`). Behavior stays in Rust.
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use ozton_robot::{self as d, Angle, Length, Robot};

use crate::Form;

mod devices;
mod icons;

#[derive(Default)]
pub struct DescriptionEditor {
    root: Option<PathBuf>,
    baseline: String,
    reserved_component_ids: std::collections::BTreeSet<String>,
    cad: bool,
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

pub(super) fn length(ui: &mut Form, label: &str, v: &mut Length) -> bool {
    let (mut unit, mut value) = match *v {
        Length::M(v) => (0, v),
        Length::Mm(v) => (1, v),
        Length::Cm(v) => (2, v),
        Length::In(v) => (3, v),
        Length::Ft(v) => (4, v),
    };
    let old = unit;
    let mut changed = false;
    ui.row(|ui| {
        ui.label(label);
        changed |= ui.number(&mut value, None, "");
        ui.menu(["m", "mm", "cm", "in", "ft"][unit], |ui| {
            for (i, n) in ["m", "mm", "cm", "in", "ft"].iter().enumerate() {
                ui.choice(&mut unit, i, *n);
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

pub(super) fn angle(ui: &mut Form, label: &str, v: &mut Angle) -> bool {
    let (mut rad, mut value) = match *v {
        Angle::Deg(v) => (false, v),
        Angle::Rad(v) => (true, v),
    };
    let old = rad;
    let mut changed = false;
    ui.row(|ui| {
        ui.label(label);
        changed |= ui.number(&mut value, None, "");
        ui.choice(&mut rad, false, "deg");
        ui.choice(&mut rad, true, "rad");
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
        let path = ozton_sim_core::project_description_path(root);
        self.cad = path.file_name().is_some_and(|name| name == ozton_sim_core::BUNDLE_MANIFEST_FILE);
        if !path.exists() {
            return;
        }
        match fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|source| {
            let robot = if self.cad {
                let bundle = ozton_sim_core::RobotCadBundle::load_from_dir(
                    &ozton_sim_core::RobotCadBundle::bundle_dir_for_project(root),
                    Some(root),
                ).map_err(|e| e.to_string())?;
                self.reserved_component_ids = bundle.hardware.components.keys().cloned().collect();
                bundle.description()
            } else {
                Robot::parse(&source).map_err(|e| e.to_string())?
            };
            Ok((source, robot))
        }) {
            Ok((source, robot)) => {
                self.root = Some(root.to_owned());
                self.baseline = source;
                self.draft = Some(robot);
            }
            Err(e) => self.message = e,
        }
    }

    pub fn message(&self) -> &str {
        &self.message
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
        let path = ozton_sim_core::project_description_path(root);
        if self.new_file {
            if path.exists() {
                return Err("Robot description already exists; reopen project".into());
            }
        } else if fs::read_to_string(&path).map_err(|e| e.to_string())? != self.baseline {
            return Err("Robot model changed elsewhere; reload before saving".into());
        }
        if self.cad {
            let directory = ozton_sim_core::RobotCadBundle::bundle_dir_for_project(root);
            let mut bundle = ozton_sim_core::RobotCadBundle::load_from_dir(&directory, Some(root))
                .map_err(|e| e.to_string())?;
            bundle.update_description(draft).map_err(|e| e.to_string())?;
            bundle.save().map_err(|e| e.to_string())?;
            let robot = bundle.description();
            self.baseline = fs::read_to_string(path).map_err(|e| e.to_string())?;
            self.draft = Some(robot.clone());
            self.reserved_component_ids = bundle.hardware.components.keys().cloned().collect();
            self.dirty = false;
            self.message = "Saved robot model".into();
            return Ok(robot);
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

    pub fn ui(&mut self, ui: &mut Form) -> Option<Robot> {
        let mut saved = None;
        ui.row(|ui| {
            if ui.enabled(!self.editing_device(), |ui| ui.primary(if self.cad { "Save robot model" } else { "Save robot.yaml" })) {
                match self.save() {
                    Ok(r) => saved = Some(r),
                    Err(e) => self.message = e,
                }
            }
            if ui.button(if self.new_file {
                "Discard draft"
            } else {
                "Reload"
            }) {
                if let Some(root) = self.root.clone() {
                    self.open(&root);
                }
            }
        });
        ui.enabled(!self.editing_device(), |ui| {
            crate::theme::tabs(ui, &mut self.tab, &["Geometry", "Devices"]);
        });
        let Some(r) = &mut self.draft else {
            return saved;
        };
        let mut changed = false;
        match self.tab {
            0 => {
                changed |= ui.text(&mut r.name, "");
                for (label, v) in [
                    ("Left", &mut r.geometry.left),
                    ("Right", &mut r.geometry.right),
                    ("Rear", &mut r.geometry.rear),
                    ("Front", &mut r.geometry.front),
                ] {
                    changed |= length(ui, label, v);
                }
                let mut height = r.geometry.height.is_some();
                if ui.toggle(&mut height, "Height measured") {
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
                changed |= devices::devices_ui(ui, r, &mut self.wizard, self.cad.then_some(&self.reserved_component_ids));
            }
        }
        if changed {
            self.dirty = true;
        }
        let validity = if self.cad { r.validate_model() } else { r.validate() };
        match validity {
            Ok(()) => {
                ui.colored_label(ui.p.green, "VALID DESCRIPTION");
            }
            Err(e) => {
                ui.colored_label(ui.p.red, e.to_string());
            }
        }
        if self.has_changes() {
            ui.label("Unsaved hardware changes");
        }
        if !self.message.is_empty() {
            ui.label(&self.message);
        }
        saved
    }
}
