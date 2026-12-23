//! Structured polycarbonate sheet editor in the Robot Mechanics sidebar.
use ozton_sim_core::{
    ContactMaterial, Polycarbonate, PolycarbonateFinish, RobotCadBundle,
    components::polycarbonate::{
        DENSITY_KG_M3, THICKNESS_0_070_IN_M, THICKNESS_1_16_IN_M, THICKNESS_1_32_IN_M,
    },
};

use crate::{
    Form,
    desktop_robot::{RobotInteraction, RobotSelection},
    desktop_shell::form::units::LengthUnit,
    theme::Palette,
};

#[derive(Default)]
pub(super) struct Editor {
    selected_id: Option<String>,
}

impl Editor {
    pub(super) fn select(&mut self, id: &str) {
        self.selected_id = Some(id.to_owned());
    }

    pub(super) fn select_by_occurrence(&mut self, occurrence: &[String], bundle: &RobotCadBundle) {
        self.selected_id = bundle
            .overrides
            .components
            .polycarbonates
            .iter()
            .find(|(_, poly)| poly.occurrence.as_slice() == occurrence)
            .map(|(id, _)| id.clone());
    }

    pub(super) fn show(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        palette: Palette,
        interaction: &mut RobotInteraction,
    ) -> bool {
        let polys = &mut bundle.overrides.components.polycarbonates;
        let mut changed = false;

        ui.panel(|ui| {
            ui.row(|ui| {
                ui.strong(format!("Polycarbonate ({})", polys.len()));
                ui.weak("· 0.070\" VEX legal");
            });

            if polys.is_empty() {
                ui.weak("Click any custom plastic part on the 3D robot to mark it as polycarbonate and configure its gauge, finish, and physics.");
                return;
            }

            if self
                .selected_id
                .as_ref()
                .is_none_or(|id| !polys.contains_key(id))
            {
                self.selected_id = polys.keys().next().cloned();
            }

            for (id, poly) in polys.iter() {
                let title = if poly.label.trim().is_empty() {
                    id.as_str()
                } else {
                    poly.label.as_str()
                };
                let legal_mark = if poly.is_vex_legal() { "" } else { " !" };
                let is_selected = self.selected_id.as_deref() == Some(id.as_str());
                let summary = format!(
                    "{title} · {:.3}\"{legal_mark} · {}",
                    poly.thickness_in(),
                    poly.finish.label()
                );
                if ui.action(true, is_selected, summary) {
                    self.selected_id = Some(id.clone());
                    interaction.selection = Some(RobotSelection::Polycarbonate(id.clone()));
                }
            }

            let Some(active_id) = self.selected_id.clone() else {
                return;
            };
            let Some(poly) = polys.get_mut(&active_id) else {
                return;
            };

            ui.separator();
            changed |= edit_polycarbonate(ui, poly, palette);

            if ui.button("Remove polycarbonate") {
                polys.remove(&active_id);
                self.selected_id = polys.keys().next().cloned();
                if matches!(
                    &interaction.selection,
                    Some(RobotSelection::Polycarbonate(sel)) if sel == &active_id
                ) {
                    interaction.selection = None;
                }
                changed = true;
            }
        });

        changed
    }
}

fn edit_polycarbonate(ui: &mut Form, poly: &mut Polycarbonate, palette: Palette) -> bool {
    let mut changed = false;

    ui.row(|ui| {
        ui.weak("Label");
        changed |= ui.text(&mut poly.label, "Polycarbonate sheet");
    });

    // Legal status indicator
    if poly.is_vex_legal() {
        ui.colored_label(
            palette.green,
            format!("VEX R19 Legal ({:.3}\" <= 0.070\")", poly.thickness_in()),
        );
    } else {
        ui.colored_label(
            palette.yellow,
            format!("Exceeds VEX 0.070\" limit ({:.3}\")", poly.thickness_in()),
        );
    }

    // Gauge presets
    ui.row(|ui| {
        ui.weak("Gauge");
        for (label, thick_m) in [
            ("1/32\"", THICKNESS_1_32_IN_M),
            ("1/16\"", THICKNESS_1_16_IN_M),
            ("0.070\"", THICKNESS_0_070_IN_M),
        ] {
            let active = (poly.thickness_m - thick_m).abs() < 4e-5;
            if ui.action(true, active, label) {
                poly.thickness_m = thick_m;
                changed = true;
            }
        }
    });

    changed |= ui.quantity_unit(
        "Thickness",
        &mut poly.thickness_m,
        LengthUnit::In,
        Some(0.0001..=0.0254),
    );

    // Visual & optical finish
    ui.row(|ui| {
        ui.weak("Finish");
        for finish in PolycarbonateFinish::ALL {
            if ui.choice(&mut poly.finish, finish, finish.label()) {
                changed = true;
            }
        }
    });

    // Contact surface & restitution
    ui.row(|ui| {
        ui.weak("Contact");
        for (mat, label) in [
            (ContactMaterial::POLYCARBONATE, "Polycarb"),
            (ContactMaterial::ACRYLIC, "Acrylic"),
            (ContactMaterial::FIELD_PLASTIC, "Plastic"),
        ] {
            if ui.choice(&mut poly.material, mat, label) {
                changed = true;
            }
        }
    });

    let mut rest = poly.restitution as f32;
    ui.row(|ui| {
        ui.weak("Restitution");
        if ui.number(&mut rest, Some(0.0..=1.0), "") {
            poly.restitution = f64::from(rest);
            changed = true;
        }
    });

    let mut density = poly.density_kg_m3 as f32;
    ui.row(|ui| {
        ui.weak("Density");
        if ui.number(&mut density, Some(500.0..=2500.0), "kg/m³") {
            poly.density_kg_m3 = f64::from(density);
            changed = true;
        }
        if (poly.density_kg_m3 - DENSITY_KG_M3).abs() > 1.0 && ui.button("1200") {
            poly.density_kg_m3 = DENSITY_KG_M3;
            changed = true;
        }
    });

    // Engineering summary readout
    let mass_g = poly
        .effective_mass_kg()
        .map(|m| format!("{:.1} g", m * 1000.0))
        .unwrap_or_else(|| "CAD volume".into());
    let ir_mode = if poly.finish.is_optically_clear() {
        "Clear (IR pass-through)"
    } else {
        "Opaque (IR reflective)"
    };
    ui.weak(format!(
        "Mass: {mass_g} · {:.2} kg/m² · D = {:.2} N·m · {ir_mode}",
        poly.areal_density_kg_m2(),
        poly.flexural_rigidity_nm()
    ));

    changed
}
