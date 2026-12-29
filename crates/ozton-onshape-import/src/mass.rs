//! Real physical mass & inertia calculator combining:
//! 1. Official VEX V5 component weights (Brain, Battery, 11W & 5.5W Motors, Omni/Traction Wheels, Sensors)
//! 2. Exact closed-mesh volume × real engineering material densities (6061-T6 Aluminum 2700 kg/m^3,
//!    Steel 7850 kg/m^3, Acetal/Delrin 1410 kg/m^3, Nylon 1140 kg/m^3, Polycarbonate 1200 kg/m^3, etc.)
//! 3. Onshape per-part mass properties for custom modeled parts when supplied.

use ozton_robot_model::{
    components::mechanical::{gears::SpurGear, wheels::WheelSize},
    engineering::{bulk, cad},
    vex_specs::{
        MaterialKind, VEX_BATTERY_MASS_KG, VEX_BRAIN_MASS_KG, vex_cad_sensor_mass_kg,
        vex_motor_mass_kg,
    },
};

use crate::{
    MassPropertiesBody,
    geometry::TriangleMesh,
    math::*,
    traversal::Part,
    vex_catalog::{Component, passive_kind},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MassCategory {
    VexComponent,
    Aluminum,
    Steel,
    PlasticsAndGears,
    CustomOnshape,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Mass {
    pub kg: f64,
    pub com: V,
    pub tensor: [f64; 9],
}

fn diagonal(v: V) -> [f64; 9] {
    [v[0], 0.0, 0.0, 0.0, v[1], 0.0, 0.0, 0.0, v[2]]
}

fn box_inertia(kg: f64, size: V) -> [f64; 9] {
    diagonal(std::array::from_fn(|i| {
        (kg * (dot(size, size) - size[i] * size[i]) / 12.0).max(1e-10)
    }))
}

fn is_vex_part(name_lower: &str) -> bool {
    name_lower.contains("276-") || name_lower.contains("275-") || name_lower.contains("vex")
}

/// Classify a structural/hardware/custom part's real engineering material from Onshape metadata
/// and part naming.
pub(crate) fn classify_material(p: &Part) -> (MaterialKind, MassCategory) {
    let text = format!("{} {}", p.material, p.raw_name).to_ascii_lowercase();
    let has = |keys: &[&str]| keys.iter().any(|k| text.contains(k));

    // Explicit material keywords take highest precedence.
    if has(&["stainless"]) {
        return (
            MaterialKind::STAINLESS_STEEL,
            if is_vex_part(&text) {
                MassCategory::Steel
            } else {
                MassCategory::CustomOnshape
            },
        );
    }
    if has(&["brass"]) {
        return (MaterialKind::BRASS, MassCategory::CustomOnshape);
    }
    if has(&["titanium"]) {
        return (MaterialKind::TITANIUM, MassCategory::CustomOnshape);
    }
    if has(&["zinc"]) {
        return (MaterialKind::ZINC, MassCategory::Steel);
    }
    if has(&["carbon fiber", "carbon-fiber", "cfrp"]) {
        return (MaterialKind::CARBON_FIBER, MassCategory::CustomOnshape);
    }
    if has(&["steel"]) {
        return (MaterialKind::STEEL, MassCategory::Steel);
    }
    if has(&["aluminum", "aluminium", "6061", "7075"]) {
        return (MaterialKind::ALUMINUM6061, MassCategory::Aluminum);
    }
    if matches!(p.component, Component::Channel) {
        return (bulk::CHANNEL, MassCategory::Aluminum);
    }
    if matches!(p.component, Component::Shaft) {
        return (bulk::SHAFT, MassCategory::Steel);
    }
    if has(&["nylon"]) {
        return (MaterialKind::NYLON, MassCategory::PlasticsAndGears);
    }
    if let Component::Gear(series, teeth) = p.component {
        let gear = SpurGear { series, teeth };
        let material = if has(&["acetal", "delrin", "pom", "plastic"]) {
            MaterialKind::ACETAL_DELRIN
        } else {
            gear.material()
        };
        let category = if material == MaterialKind::STEEL {
            MassCategory::Steel
        } else {
            MassCategory::PlasticsAndGears
        };
        return (material, category);
    }
    if has(&["acetal", "delrin", "pom"]) {
        return (MaterialKind::ACETAL_DELRIN, MassCategory::PlasticsAndGears);
    }
    if has(&["polycarb", "lexan", "acrylic", "plexiglas", "pmma"]) {
        return (MaterialKind::POLYCARBONATE, MassCategory::CustomOnshape);
    }
    if has(&["petg"]) {
        return (MaterialKind::PETG, MassCategory::CustomOnshape);
    }
    // An unnamed instance can have a definition name but no leaf in the path.
    // Never infer its material from an unrelated parent assembly.
    let label = if p.path_label.rsplit(" / ").next() == Some(p.raw_name.as_str()) {
        &p.path_label
    } else {
        &p.raw_name
    };
    let passive = passive_kind(label);
    match passive {
        Some("Standoff") if !has(&["plastic"]) => {
            return (MaterialKind::ALUMINUM6061, MassCategory::Aluminum);
        }
        Some(
            "Screw" | "Bolt" | "Nut" | "Washer" | "Shaft collar" | "Connector pin" | "Retainer",
        ) => {
            return (MaterialKind::STEEL, MassCategory::Steel);
        }
        Some("Bearing" | "Gear insert" | "Shaft insert" | "Shaft adapter" | "Sprocket") => {
            return (MaterialKind::ACETAL_DELRIN, MassCategory::PlasticsAndGears);
        }
        Some("Spacer") => return (MaterialKind::NYLON, MassCategory::PlasticsAndGears),
        _ => {}
    }
    if has(&["pla"]) {
        return (MaterialKind::PLA, MassCategory::CustomOnshape);
    }
    if has(&["abs"]) {
        return (MaterialKind::ABS, MassCategory::CustomOnshape);
    }
    if p.is_flex {
        return (
            p.stock.and_then(|s| s.material).unwrap_or(bulk::FLEX),
            MassCategory::PlasticsAndGears,
        );
    }
    // "Flex wheel" can also describe the product a hub or insert fits.
    if has(&["rubber", "tpu", "silicone"]) || (passive.is_none() && has(&["flex"])) {
        return (MaterialKind::RUBBER_TPU, MassCategory::PlasticsAndGears);
    }

    // Custom Onshape part without an explicit material label: default to polycarbonate/plastic
    // density unless Onshape provided direct mass properties.
    (MaterialKind::POLYCARBONATE, MassCategory::CustomOnshape)
}

impl Mass {
    pub fn part(p: &Part, meshes: &[TriangleMesh]) -> (Self, MassCategory) {
        let mesh_vc = p.mesh.and_then(|idx| meshes[idx].volume_and_centroid());
        let volume = p
            .mass
            .volume
            .first()
            .copied()
            .filter(|&v| v.is_finite() && v > 1e-12)
            .or_else(|| mesh_vc.map(|(v, _)| v));
        let com = p
            .mass
            .centroid
            .get(..3)
            .and_then(|s| s.try_into().ok())
            .or_else(|| mesh_vc.map(|(_, c)| c))
            .unwrap_or(p.center);

        // 1. Official VEX component weights (internal motors/cells/rollers aren't solid single-density CAD).
        let vex_mass = match p.component {
            Component::Motor(gs) => Some(vex_motor_mass_kg(gs)),
            Component::Wheel(..) if p.is_flex => p.stock.and_then(|s| s.mass_kg),
            Component::Gear(..) => p.stock.and_then(|s| s.mass_kg),
            Component::Wheel(kind, r) => p
                .wheel_size
                .or_else(|| WheelSize::nominal(kind, r))
                .map(|s| s.mass_kg),
            Component::Brain => Some(VEX_BRAIN_MASS_KG),
            Component::Battery => Some(VEX_BATTERY_MASS_KG),
            Component::Sensor(kind) => Some(vex_cad_sensor_mass_kg(kind)),
            _ => None,
        };
        if let Some(kg) = vex_mass {
            let tensor = box_inertia(kg, p.size);
            return (Self { kg, com, tensor }, MassCategory::VexComponent);
        }

        // 2. Real material density × exact geometry volume, honoring Onshape per-part mass for
        //    custom user parts when Onshape supplies it.
        let (material, category) = classify_material(p);
        if category == MassCategory::CustomOnshape
            && let Some(&onshape_kg) = p.mass.mass.first().filter(|&&m| m.is_finite() && m > 0.0)
        {
            return (
                Self::read(&p.mass, onshape_kg, com, p.size),
                MassCategory::CustomOnshape,
            );
        }

        let kg = if let Some(vol) = volume {
            (vol * material.density_kg_m3()).max(1e-5)
        } else if let Component::Gear(series, teeth) = p.component {
            SpurGear { series, teeth }.fallback_volume_m3() * material.density_kg_m3()
        } else {
            (p.size.iter().product::<f64>() * material.density_kg_m3() * cad::BOUNDING_BOX_FILL)
                .max(1e-4)
        };

        (
            Self {
                kg,
                com,
                tensor: box_inertia(kg, p.size),
            },
            category,
        )
    }

    pub fn read(m: &MassPropertiesBody, fallback: f64, center: V, size: V) -> Self {
        let kg = m
            .mass
            .first()
            .copied()
            .filter(|x| *x > 0.0)
            .unwrap_or(fallback);
        let com = m
            .centroid
            .get(..3)
            .and_then(|s| s.try_into().ok())
            .unwrap_or(center);
        let tensor = if let Some(s) = m.inertia.get(..9).and_then(|s| s.try_into().ok()) {
            s
        } else if let Some(s) = m
            .inertia
            .get(..3)
            .or_else(|| m.principal_inertia.get(..3))
            .and_then(|s| s.try_into().ok())
        {
            diagonal(s)
        } else {
            box_inertia(kg, size)
        };
        Self { kg, com, tensor }
    }

    pub fn transform(self, t: Matrix) -> Self {
        // R I Rᵀ works for both rigid rotations and mirrored CAD occurrences.
        let basis = glam::DMat3::from_cols(rot(t, X).into(), rot(t, Y).into(), rot(t, Z).into());
        let tensor = (basis * glam::DMat3::from_cols_array(&self.tensor) * basis.transpose())
            .to_cols_array();
        Self {
            com: point(t, self.com),
            tensor,
            ..self
        }
    }

    pub fn diag(self) -> V {
        std::array::from_fn(|i| self.tensor[4 * i].max(1e-12))
    }

    pub fn combine(items: &[Self]) -> Self {
        use rapier3d_f64::{math::Matrix as Inertia, prelude::MassProperties};
        let total: MassProperties = items
            .iter()
            .map(|item| {
                MassProperties::with_inertia_matrix(
                    item.com.into(),
                    item.kg,
                    Inertia::from_cols_array(&item.tensor),
                )
            })
            .sum();
        Self {
            kg: total.mass(),
            com: total.local_com.to_array(),
            tensor: total.reconstruct_inertia_matrix().to_cols_array(),
        }
    }
}

#[test]
fn rotated_and_offset_parts_keep_body_frame_inertia() {
    let part = Mass {
        kg: 2.,
        com: X,
        tensor: diagonal([1., 2., 3.]),
    };
    let a = part.transform(frame(Y, scale(X, -1.), Z, [0.; 3]));
    let b = part.transform(frame(scale(Y, -1.), X, Z, [0.; 3]));
    assert_eq!(a.com, Y);
    let combined = Mass::combine(&[a, b]);
    assert_eq!(combined.kg, 4.);
    assert_eq!(combined.com, [0.; 3]);
    for (v, expected) in combined.diag().into_iter().zip([8., 2., 10.]) {
        assert!((v - expected).abs() < 1e-10, "{v} vs {expected}");
    }
}
