mod accessories;
pub(super) mod controls;
mod drive;
mod preview {
    use ozton_robot::{
        wiring::{Hardware, Owner},
        DescriptionError, DeviceKind,
    };

    use crate::Form;

    pub(super) fn show(ui: &mut Form, result: Result<Hardware<'_>, DescriptionError>) {
        let hardware = match result {
            Ok(hw) => hw,
            Err(error) => {
                ui.colored_label(ui.p.red, error.to_string());
                return;
            }
        };
        ui.section("Generated fields", false, |ui| {
            for accessory in hardware.accessories {
                ui.monospace(format!("hw.{}", accessory.name));
                ui.weak(super::accessories::title(&accessory.kind));
            }
            if let Some(prefix) = hardware.drive {
                for (owner, name, ty) in [
                    (Owner::Model, "model", "Differential<Footprint>"),
                    (Owner::Tracking, "tracking", "HardwareTracking"),
                ] {
                    ui.monospace(format!("hw.{prefix}.{name}"));
                    ui.weak(ty);
                    let ports = hardware
                        .ports
                        .values()
                        .filter(|c| c.owner == owner)
                        .map(|c| format!("P{} · {}", c.device.port, kind(c.device.kind)))
                        .collect::<Vec<_>>();
                    if !ports.is_empty() {
                        ui.weak(ports.join(", "));
                    }
                }
                ui.monospace(format!("hw.{prefix}.velocity"));
                ui.weak("VelocityConfig");
            }
            for (port, claim) in &hardware.ports {
                if claim.owner == Owner::Radio {
                    ui.weak(format!("P{port} · Radio · diagnostics only"));
                } else if claim.owner == Owner::Field {
                    ui.monospace(format!("hw.{}", claim.path));
                    let ty = kind(claim.device.kind);
                    if claim.device.mount.is_some() && claim.device.kind != DeviceKind::Motor {
                        ui.weak(format!("P{port} · Mounted<{ty}>"));
                    } else {
                        ui.weak(format!("P{port} · {ty}"));
                    }
                }
            }
        });
    }

    fn kind(device: DeviceKind) -> &'static str {
        match device {
            DeviceKind::Motor => "Motor",
            DeviceKind::Inertial => "InertialSensor",
            DeviceKind::Distance => "DistanceSensor",
            DeviceKind::Rotation => "RotationSensor",
            DeviceKind::Radio => "Radio",
        }
    }
}
#[cfg(test)]
mod tests;

use ozton_robot::{
    assembly::{DriveSetup, FirmwareHardware},
    calibration::Calibration,
    wiring::{Accessory, AccessoryKind, Field, Wiring},
    DeviceKind,
};
use ozton_robot_model::RobotCadBundle;

use crate::Form;

#[derive(Default)]
pub(super) struct Editor {
    page: Page,
    preview: Option<Preview>,
}

#[derive(Default)]
enum Page {
    #[default]
    List,
    Add,
    ThreeWire,
    Components(DeviceKind),
    Configure(Box<Draft>),
}

#[derive(Clone, Debug, Hash)]
enum Target {
    Component(String),
    Accessory(String),
    Drive,
}

struct Draft {
    revision: u64,
    bundle: RobotCadBundle,
    target: Target,
    new: bool,
    picking: bool,
    error: Option<String>,
    step: drive::Step,
    drive: Option<super::sim_config::drivetrain::Preview>,
    changes: u64,
}

impl Editor {
    fn drivetrain_draft(&self) -> Option<&Draft> {
        match &self.page {
            Page::Configure(draft) if matches!(draft.target, Target::Drive) => Some(draft),
            _ => None,
        }
    }

    pub(super) fn editing_drivetrain(&self) -> bool {
        self.drivetrain_draft().is_some()
    }

    pub(super) fn drivetrain_wheels(&self) -> Option<&std::collections::BTreeSet<Vec<String>>> {
        let draft = self.drivetrain_draft()?;
        draft
            .bundle
            .overrides
            .drive_wheels
            .as_ref()
            .or_else(|| draft.drive.as_ref()?.wheels(draft.changes))
    }

    pub(super) fn page_index(&self) -> usize {
        match &self.page {
            Page::List => 0,
            Page::Add => 1,
            Page::ThreeWire => 2,
            Page::Components(_) => 3,
            Page::Configure(draft) if draft.picking => 4,
            Page::Configure(_) => 5,
        }
    }

    pub(super) fn open(&self) -> bool {
        !matches!(self.page, Page::List)
    }

    pub(super) fn show(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        revision: u64,
        profile: Option<&Calibration>,
    ) -> bool {
        let mut next = None;
        match &mut self.page {
            Page::List => {
                next = list(ui, bundle, revision);
                if self
                    .preview
                    .as_ref()
                    .is_none_or(|p| p.revision != revision || p.profile.as_ref() != profile)
                {
                    self.preview = Some(Preview {
                        revision,
                        profile: profile.cloned(),
                        firmware: bundle
                            .firmware_hardware(profile.cloned().unwrap_or_default())
                            .map_err(|e| e.to_string()),
                    });
                }
                if let Some(cache) = &self.preview {
                    match &cache.firmware {
                        Ok(fw) => preview::show(ui, fw.hardware()),
                        Err(error) => ui.colored_label(ui.p.red, error),
                    }
                }
            }
            Page::Add | Page::ThreeWire => {
                next = picker(ui, bundle, revision, matches!(self.page, Page::ThreeWire));
            }
            Page::Components(kind) => {
                ui.stack(|ui| {
                    ui.heading(format!(
                        "Select a {} component",
                        controls::part(*kind).0.to_lowercase()
                    ));
                    for (id, name, port) in candidates(bundle, *kind) {
                        if ui.scope(&id, |ui| {
                            controls::device_row(
                                ui,
                                controls::part(*kind).1,
                                &name,
                                "",
                                port.map_or("+".into(), |n| n.to_string()),
                            )
                        }) {
                            next = Some(Draft::component(bundle, revision, id, *kind));
                        }
                    }
                    if let Some(page) = navigation(ui, Some(Page::Add)) {
                        next = Some(page);
                    }
                });
            }
            Page::Configure(draft) => {
                if draft.revision != revision {
                    ui.weak("Robot changed. Reopen the device to use the latest wiring.");
                    if ui.button("Back to devices") {
                        next = Some(Page::List);
                    }
                } else {
                    let target = draft.target.clone();
                    let result = ui.scope(target, |ui| draft.show(ui, profile));
                    match result {
                        Action::Stay => {}
                        Action::Back => next = Some(draft.previous()),
                        Action::Cancel => next = Some(Page::List),
                        Action::Delete => {
                            draft.target.remove(bundle);
                            self.page = Page::List;
                            return true;
                        }
                        Action::Done => match draft.apply(bundle, profile) {
                            Ok(()) => {
                                self.page = Page::List;
                                return true;
                            }
                            Err(error) => draft.error = Some(error),
                        },
                    }
                }
            }
        }
        if let Some(page) = next {
            self.page = page;
        }
        false
    }
}

fn list(ui: &mut Form, bundle: &RobotCadBundle, revision: u64) -> Option<Page> {
    let mut next = None;
    let mut row = |ui: &mut Form, target: Target, icon, label: &str, detail: &str, port| {
        if ui.scope(&target, |ui| {
            controls::device_row(ui, icon, label, detail, port)
        }) {
            next = Some(Draft::open(bundle, revision, target, false));
        }
    };
    if let Some(drive) = &bundle.hardware.drivetrain {
        row(
            ui,
            Target::Drive,
            "drive",
            &drive.name,
            &format!(
                "Drivetrain · {} motors · {} sensors",
                drive.left.len() + drive.right.len(),
                drive.tracking.len()
            ),
            String::new(),
        );
    }
    if let Some(wiring) = &bundle.hardware.wiring {
        let mut devices: Vec<_> = wiring.devices.iter().collect();
        devices.sort_by_key(|(id, _)| {
            bundle
                .hardware
                .components
                .get(*id)
                .and_then(|p| p.smart_port)
        });
        for (id, field) in devices {
            let part = bundle.hardware.components.get(id);
            let (title, icon) = part
                .map(|p| controls::part(p.kind))
                .unwrap_or(("Missing component", "alert"));
            let badge = part
                .and_then(|p| p.smart_port)
                .map_or("+".into(), |n| n.to_string());
            row(
                ui,
                Target::Component(id.clone()),
                icon,
                &field.name,
                title,
                badge,
            );
        }
        for (id, accessory) in &wiring.accessories {
            row(
                ui,
                Target::Accessory(id.clone()),
                accessories::icon(&accessory.kind),
                &accessory.name,
                accessories::title(&accessory.kind),
                accessories::port_label(&accessory.kind),
            );
        }
    }
    if controls::device_row(ui, "plus", "Add a device", "", String::new()) {
        next = Some(Page::Add)
    }
    next
}

fn candidates(bundle: &RobotCadBundle, kind: DeviceKind) -> Vec<(String, String, Option<u8>)> {
    let mut parts = std::collections::BTreeMap::new();
    for (id, label) in bundle
        .constraints
        .motors
        .iter()
        .map(|m| (&m.id, &m.name))
        .chain(bundle.constraints.sensors.iter().map(|s| (&s.id, &s.name)))
    {
        if bundle.constraints.component_kind(id) == Some(kind) {
            parts.insert(
                id.clone(),
                (ozton_onshape_import::vex_catalog::part_label(label), None),
            );
        }
    }
    for (id, component) in &bundle.hardware.components {
        if component.kind == kind {
            let item = parts
                .entry(id.clone())
                .or_insert_with(|| (id.clone(), None));
            if let Some(name) = &component.label {
                item.0 = name.clone();
            }
            item.1 = component.smart_port;
        }
    }
    if let Some(wiring) = &bundle.hardware.wiring {
        for id in wiring.devices.keys() {
            parts.remove(id);
        }
    }
    if let Some(drive) = &bundle.hardware.drivetrain {
        for id in drive.members() {
            parts.remove(id);
        }
    }
    let mut result: Vec<_> = parts
        .into_iter()
        .map(|(id, (name, port))| (id, name, port))
        .collect();
    result.sort_by(|a, b| a.2.cmp(&b.2).then_with(|| a.1.cmp(&b.1)));
    result
}

fn navigation(ui: &mut Form, back: Option<Page>) -> Option<Page> {
    ui.row(|ui| {
        if back.is_some() && ui.button("‹ Back") {
            back
        } else if ui.button("Cancel") {
            Some(Page::List)
        } else {
            None
        }
    })
}

fn picker(ui: &mut Form, bundle: &RobotCadBundle, revision: u64, three_wire: bool) -> Option<Page> {
    enum Choice {
        Part(DeviceKind),
        Drive,
        Adi,
        Accessory(AccessoryKind),
    }
    let mut items = Vec::new();
    if !three_wire {
        items.push((
            "Drivetrain",
            "drive",
            Choice::Drive,
            bundle.hardware.drivetrain.is_none(),
        ));
        for kind in [
            DeviceKind::Motor,
            DeviceKind::Inertial,
            DeviceKind::Rotation,
            DeviceKind::Distance,
        ] {
            let (name, icon) = controls::part(kind);
            items.push((
                name,
                icon,
                Choice::Part(kind),
                !candidates(bundle, kind).is_empty(),
            ));
        }
    }
    let kinds = if three_wire {
        accessories::three_wire()
    } else {
        accessories::catalog()
    };
    for kind in kinds {
        let taken = matches!(
            kind,
            AccessoryKind::Display {}
                | AccessoryKind::PrimaryController {}
                | AccessoryKind::PartnerController {}
        ) && bundle
            .hardware
            .wiring
            .as_ref()
            .is_some_and(|w| w.accessories.values().any(|a| a.kind == kind));
        let title = accessories::tile_label(&kind);
        items.push((
            title,
            accessories::icon(&kind),
            Choice::Accessory(kind),
            !taken,
        ));
    }
    if !three_wire {
        items.push(("3-wire", "plug", Choice::Adi, true));
    }
    let mut next = None;
    ui.stack(|ui| {
        ui.heading(if three_wire {
            "Select a three-wire device"
        } else {
            "Select a device"
        });
        controls::grid(ui, &items, 3, |ui, (label, icon, choice, available)| {
            if controls::tile(ui, label, icon, *available) {
                next = Some(match choice {
                    Choice::Part(kind) => Page::Components(*kind),
                    Choice::Adi => Page::ThreeWire,
                    Choice::Drive => Draft::open(bundle, revision, Target::Drive, true),
                    Choice::Accessory(kind) => Draft::accessory(bundle, revision, kind.clone()),
                });
            }
        });
        if !three_wire {
            ui.weak("Motors and tracking sensors need an available physical component.");
        }
        if let Some(page) = navigation(ui, three_wire.then_some(Page::Add)) {
            next = Some(page)
        }
    });
    next
}

enum Action {
    Stay,
    Back,
    Cancel,
    Delete,
    Done,
}

impl Target {
    fn remove(&self, bundle: &mut RobotCadBundle) {
        if matches!(self, Self::Drive) {
            bundle.hardware.drivetrain = None;
            return;
        }
        let Some(wiring) = bundle.hardware.wiring.as_mut() else {
            return;
        };
        match self {
            Self::Component(id) => {
                wiring.devices.remove(id);
            }
            Self::Accessory(id) => {
                wiring.accessories.remove(id);
            }
            Self::Drive => {}
        }
    }
}

struct Preview {
    revision: u64,
    profile: Option<Calibration>,
    firmware: Result<FirmwareHardware, String>,
}

pub(super) fn edit_device(ui: &mut Form, wiring: &mut Wiring, id: &str) -> bool {
    wiring
        .devices
        .get_mut(id)
        .is_some_and(|field| ui.text(&mut field.name, "Rust identifier"))
}

fn accessory_id(bundle: &RobotCadBundle) -> String {
    let mut index = 1;
    loop {
        let id = format!("device_{index}");
        if !bundle
            .hardware
            .wiring
            .as_ref()
            .is_some_and(|w| w.accessories.contains_key(&id))
        {
            return id;
        }
        index += 1;
    }
}

impl Draft {
    fn create(bundle: &RobotCadBundle, revision: u64, target: Target, new: bool) -> Self {
        let mut bundle = bundle.clone();
        if new && matches!(target, Target::Drive) {
            bundle.hardware.drivetrain = Some(DriveSetup {
                name: "drivetrain".into(),
                left: vec![],
                right: vec![],
                tracking: vec![],
                motor_balance: true,
            });
        }
        Self {
            revision,
            bundle,
            target,
            new,
            picking: false,
            error: None,
            step: if new {
                drive::Step::Left
            } else {
                drive::Step::Settings
            },
            drive: None,
            changes: 0,
        }
    }

    fn open(bundle: &RobotCadBundle, revision: u64, target: Target, new: bool) -> Page {
        Page::Configure(Box::new(Self::create(bundle, revision, target, new)))
    }

    fn accessory(bundle: &RobotCadBundle, revision: u64, kind: AccessoryKind) -> Page {
        let id = accessory_id(bundle);
        let mut draft = Self::create(bundle, revision, Target::Accessory(id.clone()), true);
        draft.picking = kind.smart_port().is_some() || matches!(kind, AccessoryKind::Adi { .. });
        let wiring = draft.bundle.hardware.wiring.get_or_insert_default();
        let name = wiring.available_name(accessories::tile_label(&kind));
        wiring.accessories.insert(id, Accessory { name, kind });
        Page::Configure(Box::new(draft))
    }

    fn component(bundle: &RobotCadBundle, revision: u64, id: String, kind: DeviceKind) -> Page {
        let mut draft = Self::create(bundle, revision, Target::Component(id.clone()), true);
        let part = draft.bundle.hardware.components.get(&id);
        let label = part
            .and_then(|p| p.label.as_deref())
            .unwrap_or(controls::part(kind).0);
        let wiring = draft.bundle.hardware.wiring.get_or_insert_default();
        wiring.devices.insert(
            id.clone(),
            Field {
                name: wiring.available_name(label),
            },
        );
        draft.picking = draft.bundle.constraints.component_kind(&id).is_some();
        Page::Configure(Box::new(draft))
    }

    fn previous(&self) -> Page {
        match &self.target {
            Target::Component(id) => self
                .bundle
                .constraints
                .component_kind(id)
                .or_else(|| self.bundle.hardware.components.get(id).map(|p| p.kind))
                .map_or(Page::Add, Page::Components),
            Target::Accessory(id)
                if self
                    .bundle
                    .hardware
                    .wiring
                    .as_ref()
                    .and_then(|w| w.accessories.get(id))
                    .is_some_and(|a| matches!(a.kind, AccessoryKind::Adi { .. })) =>
            {
                Page::ThreeWire
            }
            _ => Page::Add,
        }
    }

    fn apply(
        &mut self,
        bundle: &mut RobotCadBundle,
        profile: Option<&Calibration>,
    ) -> Result<(), String> {
        let firmware = self
            .bundle
            .firmware_hardware(profile.cloned().unwrap_or_default())
            .map_err(|e| e.to_string())?;
        firmware.hardware().map_err(|e| e.to_string())?;
        bundle.hardware = std::mem::take(&mut self.bundle.hardware);
        if matches!(self.target, Target::Drive) {
            bundle.overrides.drive_wheels = self.bundle.overrides.drive_wheels.take();
            bundle.overrides.drivetrain_origin = self.bundle.overrides.drivetrain_origin.take();
        }
        Ok(())
    }

    fn show(&mut self, ui: &mut Form, profile: Option<&Calibration>) -> Action {
        let mut action = Action::Stay;
        let hardware = &mut self.bundle.hardware;
        let mut port_editable = false;
        let mut picked = false;
        match &self.target {
            Target::Component(id) => {
                let part = hardware.components.get(id);
                let kind = part
                    .map(|p| p.kind)
                    .or_else(|| self.bundle.constraints.component_kind(id));
                let Some(kind) = kind else {
                    ui.weak(
                        "Component missing. Delete its field or cancel and restore the component.",
                    );
                    if ui.destructive("Delete") {
                        action = Action::Delete
                    }
                    if ui.button("Cancel") {
                        action = Action::Cancel
                    }
                    return action;
                };
                let port = part.and_then(|p| p.smart_port);
                let (title, icon) = controls::part(kind);
                port_editable = self.bundle.constraints.component_kind(id).is_some();
                let label = part.and_then(|p| p.label.as_deref()).unwrap_or(title);
                if ui.enabled(port_editable, |ui| {
                    controls::device_row(
                        ui,
                        icon,
                        label,
                        "Smart Port",
                        port.map_or("+".into(), |n| n.to_string()),
                    )
                }) {
                    self.picking = true;
                }
                if self.picking {
                    ui.heading("Select a port");
                    if let Some(number) = controls::ports(ui, false, |n| {
                        let free = self.bundle.can_assign_cad_port(id, n);
                        (free, port == Some(n))
                    }) {
                        self.bundle.wire_cad_component(id, Some(number));
                        picked = true;
                    }
                } else {
                    if let Some(wiring) = hardware.wiring.as_mut() {
                        edit_device(ui, wiring, id);
                    }
                    if let Some(part) = hardware.components.get_mut(id) {
                        if kind == DeviceKind::Motor {
                            controls::motor(ui, &mut part.gearset);
                        }
                        if matches!(kind, DeviceKind::Motor | DeviceKind::Rotation) {
                            controls::direction(ui, &mut part.reversed);
                        }
                    }
                }
            }
            Target::Accessory(id) => {
                if let Some(wiring) = hardware.wiring.as_mut() {
                    if let Some(accessory) = wiring.accessories.get_mut(id) {
                        let kind = &accessory.kind;
                        let badge = accessories::port_label(kind);
                        port_editable = !badge.is_empty();
                        if ui.enabled(port_editable, |ui| {
                            controls::device_row(
                                ui,
                                accessories::icon(kind),
                                accessories::title(kind),
                                "",
                                badge,
                            )
                        }) {
                            self.picking = true;
                        }
                        if !self.picking {
                            ui.text(&mut accessory.name, "Rust identifier");
                            accessories::options(ui, accessory);
                        }
                    }
                }
                if self.picking {
                    ui.heading("Select a port");
                    picked = accessories::select_port(ui, hardware, id);
                }
            }
            Target::Drive => self.drivetrain(ui, profile),
        }
        if let Some(error) = &self.error {
            ui.colored_label(ui.p.red, error);
        }
        ui.separator();
        let drive = matches!(self.target, Target::Drive);
        let next = drive.then(|| self.step.next()).flatten();
        let previous = drive.then(|| self.step.previous()).flatten();
        ui.row(|ui| {
            if (self.new || self.picking || next.is_some()) && ui.button("‹ Back") {
                if let Some(step) = previous {
                    self.step = step;
                } else if !self.new {
                    self.picking = false;
                    self.step = drive::Step::Settings;
                } else if !self.picking && port_editable {
                    self.picking = true;
                } else {
                    action = Action::Back;
                }
            } else if !self.new && !self.picking && next.is_none() && ui.destructive("Delete") {
                action = Action::Delete;
            }
            if ui.button("Cancel") {
                action = Action::Cancel;
            }
            if let Some(next) = next {
                if ui.primary("Next ›") {
                    self.step = next;
                }
            } else if ui.enabled(!self.picking, |ui| ui.primary("Done")) {
                action = Action::Done;
            }
        });
        if picked {
            self.picking = false;
            self.error = None;
        }
        action
    }
}
