//! Structured polycarbonate sheet editor in the Robot Mechanics sidebar.
use ozton_robot_model::{
    components::polycarbonate::{
        DENSITY_KG_M3, THICKNESS_0_070_IN_M, THICKNESS_1_16_IN_M, THICKNESS_1_32_IN_M,
    },
    Polycarbonate, PolycarbonateFinish,
};

use crate::{theme::Palette, ui::form::units::LengthUnit, Form};

pub(super) fn edit(ui: &mut Form, poly: &mut Polycarbonate, palette: Palette) -> bool {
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
        Some(0.0_f64.next_up()..=f64::MAX),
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
        "Clear (partial IR reflection)"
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
