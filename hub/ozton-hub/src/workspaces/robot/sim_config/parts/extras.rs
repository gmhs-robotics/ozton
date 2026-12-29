//! Components specified outside the CAD assembly. Keep their quantities
//! separate so the CAD mass and the occurrence count describe the same model.
use std::collections::BTreeMap;

use ozton_onshape_import::vex_catalog::products::{by_key, by_sku, Product};
use ozton_robot::{DeviceKind, MotorKind};
use ozton_robot_model::{Attachment, RobotCadBundle};

use super::product_picker::store_button;
use crate::Form;

#[derive(Default)]
pub(super) struct Extras {
    pub(super) items: BTreeMap<&'static str, (usize, Option<&'static Product>)>,
}

fn cartridge(gearset: MotorKind) -> Option<&'static str> {
    match gearset {
        MotorKind::Blue => Some("cartridge/blue"),
        MotorKind::Red => Some("cartridge/red"),
        MotorKind::Exp | MotorKind::Green => None,
    }
}

impl Extras {
    pub(super) fn build(bundle: &RobotCadBundle) -> Self {
        let mut extras = Self::default();
        let ov = &bundle.overrides;
        let mut device = |key| {
            if let Some(p) = by_key(key) {
                extras.items.entry(&p.name).or_insert((0, Some(p))).0 += 1;
            }
        };
        if ov.include_battery && bundle.constraints.detected_battery.is_none() {
            device("device/battery");
        }
        if ov.include_brain && bundle.constraints.detected_brain.is_none() {
            device("device/brain");
        }
        for part in bundle
            .hardware
            .components
            .values()
            .filter(|p| p.attachment != Attachment::Cad)
        {
            if part.kind == DeviceKind::Motor {
                if let Some(key) = part.gearset.and_then(cartridge) {
                    device(key);
                }
            }
            device(match part.kind {
                DeviceKind::Motor if part.gearset == Some(MotorKind::Exp) => "motor/exp",
                DeviceKind::Motor => "motor/v5",
                DeviceKind::Radio => "device/radio",
                DeviceKind::Rotation => "device/rotation",
                DeviceKind::Distance => "device/distance",
                DeviceKind::Inertial => "device/imu",
            });
        }
        // V5 11W motors ship with green cartridges. Include replacement ratios
        // for both CAD and separately configured motors, even before port wiring.
        for motor in &bundle.constraints.motors {
            let gearset = bundle
                .hardware
                .components
                .get(&motor.id)
                .and_then(|d| d.gearset)
                .unwrap_or_else(|| motor.default_gearset.robot_kind());
            if let Some(key) = cartridge(gearset) {
                device(key);
            }
        }
        let components = &ov.components;
        let bands = components
            .rubber_bands
            .values()
            .map(|band| {
                band.spec
                    .map_or((None, 1), |spec| (Some(spec.model), spec.effective_count()))
            })
            .chain(
                components
                    .rubber_band_nets
                    .values()
                    .map(|net| (Some(net.model), net.count)),
            );
        for (model, count) in bands {
            let label = model.map_or("Custom rubber band", |m| m.label());
            let product = model.and_then(|m| m.entry().sku).and_then(by_sku);
            extras.items.entry(label).or_insert((0, product)).0 += usize::from(count);
        }
        extras
    }

    pub(super) fn show(&self, ui: &mut Form) {
        let count: usize = self.items.values().map(|(n, _)| n).sum();
        if count == 0 {
            return;
        }
        ui.card_section(format!("Outside CAD · {count}"), false, |ui| {
            for (&name, &(qty, product)) in &self.items {
                ui.scope(name, |ui| {
                    ui.label(format!("{qty} × {name}"));
                    if let Some(p) = product {
                        ui.row(|ui| {
                            store_button(ui, p);
                            ui.weak(p.skus.join(" · "));
                        });
                    }
                });
            }
        });
    }
}
