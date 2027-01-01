//! A gear is located on a shaft. Compound shafts can carry different gears.
use crate::{MaterialKind, engineering::bulk};

type Product = (&'static str, u16, MaterialKind);

const fn sizes<const N: usize>(rows: &[Product]) -> [(&'static str, u16); N] {
    let mut sizes = [("", 0); N];
    let mut index = 0;
    while index < N {
        let (sku, teeth, _) = rows[index];
        sizes[index] = (sku, teeth);
        index += 1;
    }
    sizes
}

const fn material(rows: &[Product], teeth: u16) -> MaterialKind {
    let mut index = 0;
    while index < rows.len() {
        if rows[index].1 == teeth {
            return rows[index].2;
        }
        index += 1;
    }
    bulk::GEAR
}

mod hs {
    //! Original high-strength spur gears and steel pinion.
    use crate::{
        MaterialKind,
        engineering::{gear, gears},
        spec::INCH_M,
    };

    pub const FACE_WIDTH_M: f64 = gear::HS_FACE_WIDTH_IN * INCH_M;
    pub const SIZES: &[(&str, u16)] = &super::sizes::<{ gears::HS.len() }>(gears::HS);

    pub const fn material(teeth: u16) -> MaterialKind {
        super::material(gears::HS, teeth)
    }
}
pub use hs::SIZES as HS_SIZES;
pub mod hs_v2 {
    //! VEX high-strength v2 spur gears. The 12T metal pinion is in the original HS family.
    //! https://www.vexrobotics.com/gears.html
    use crate::{
        MaterialKind,
        engineering::{gear, gears},
        spec::INCH_M,
    };

    pub const FACE_WIDTH_M: f64 = gear::HS_V2_FACE_WIDTH_IN * INCH_M;
    pub const SIZES: &[(&str, u16)] = &super::sizes::<{ gears::HS_V2.len() }>(gears::HS_V2);

    pub const fn material(teeth: u16) -> MaterialKind {
        super::material(gears::HS_V2, teeth)
    }
}
pub mod standard {
    //! Standard VEX spur gear kit (276-2169).
    use crate::{
        MaterialKind,
        engineering::{gear, gears},
        spec::INCH_M,
    };

    pub const FACE_WIDTH_M: f64 = gear::STANDARD_FACE_WIDTH_IN * INCH_M;
    pub const SIZES: &[(&str, u16)] = &super::sizes::<{ gears::STANDARD.len() }>(gears::STANDARD);

    pub const fn material(teeth: u16) -> MaterialKind {
        super::material(gears::STANDARD, teeth)
    }
}
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::{
    CadGearMeta, GearSeries, ShaftCoupling,
    engineering::gear,
    spec::{CadGearRelation, INCH_M, SimRobotSpec},
};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gear {
    pub joint_id: String,
    /// Select one gear on a compound shaft by its CAD occurrence path.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub occurrence: Vec<String>,
    /// Explicit mate relations using these teeth, including both neighbors of an idler.
    pub meshes: Vec<String>,
    /// Full angular contribution of this gear to reversal travel, at its own shaft.
    #[serde(default)]
    pub backlash_rad: f64,
    /// Alternatively, full tangential free travel measured at the pitch circle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub backlash_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size: Option<SpurGear>,
}

impl Gear {
    fn angular_clearance(&self) -> Option<f64> {
        match self.backlash_m {
            None => Some(self.backlash_rad),
            Some(distance) if self.backlash_rad == 0. => {
                Some(distance / self.size?.pitch_radius_m())
            }
            Some(_) => None,
        }
    }

    pub(crate) fn validate_all(
        gears: &BTreeMap<String, Self>,
        robot: &SimRobotSpec,
    ) -> Result<(), crate::ModelError> {
        let mut used = std::collections::BTreeSet::new();
        let mut parts = std::collections::BTreeSet::new();
        for (name, g) in gears {
            if (!g.occurrence.is_empty() && !parts.insert(&g.occurrence))
                || name.trim().is_empty()
                || g.meshes.is_empty()
                || g.size.is_some_and(|size| !size.valid())
                || !g
                    .angular_clearance()
                    .is_some_and(|v| v.is_finite() && v >= 0.)
            {
                return Err(format!("invalid gear {name}").into());
            }
            for id in &g.meshes {
                if !used.insert((id, &g.joint_id))
                    || !robot.joints.iter().any(|joint| joint.id == g.joint_id)
                {
                    return Err(format!(
                        "gear {name} has an unknown or duplicate shaft on mesh {id}"
                    )
                    .into());
                }
            }
        }
        Ok(())
    }

    fn half_gap(gears: &BTreeMap<String, Self>, relation: &CadGearRelation, ratio: f64) -> f64 {
        let clearance = |joint: &str| {
            gears
                .values()
                .find(|g| g.joint_id == joint && g.meshes.contains(&relation.id))
                .and_then(Self::angular_clearance)
                .unwrap_or_default()
        };
        0.5 * (clearance(&relation.joint_a) * ratio.abs() + clearance(&relation.joint_b))
    }
}

/// VEX spur gears use 24 teeth per inch of pitch diameter.
const MODULE_M: f64 = INCH_M / gear::DIAMETRAL_PITCH_PER_IN;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SpurGear {
    pub series: GearSeries,
    pub teeth: u16,
}

impl SpurGear {
    pub fn by_sku(sku: &str) -> Option<Self> {
        for (series, sizes) in [
            (GearSeries::HighStrengthV2, hs_v2::SIZES),
            (GearSeries::HighStrength, hs::SIZES),
            (GearSeries::LowStrength, standard::SIZES),
        ] {
            if let Some(&(_, teeth)) = sizes.iter().find(|(id, _)| *id == sku) {
                return Some(Self { series, teeth });
            }
        }
        None
    }

    pub fn known_teeth(teeth: u16) -> bool {
        standard::SIZES
            .iter()
            .chain(hs::SIZES)
            .chain(hs_v2::SIZES)
            .any(|&(_, n)| n == teeth)
    }

    fn valid(self) -> bool {
        self.teeth > 0
            && (self.series != GearSeries::HighStrengthV2
                || hs_v2::SIZES.iter().any(|&(_, n)| n == self.teeth))
    }

    fn from_cad(part: &CadGearMeta) -> Self {
        Self {
            series: part.series,
            teeth: part.teeth,
        }
    }

    pub fn pitch_radius_m(self) -> f64 {
        f64::from(self.teeth) * MODULE_M * 0.5
    }

    pub fn outside_diameter_m(self) -> f64 {
        (f64::from(self.teeth) + 2.) * MODULE_M
    }

    pub fn face_width_m(self) -> f64 {
        match self.series {
            GearSeries::HighStrength => hs::FACE_WIDTH_M,
            GearSeries::HighStrengthV2 => hs_v2::FACE_WIDTH_M,
            GearSeries::LowStrength => standard::FACE_WIDTH_M,
        }
    }

    pub fn material(self) -> MaterialKind {
        match self.series {
            GearSeries::HighStrength => hs::material(self.teeth),
            GearSeries::HighStrengthV2 => hs_v2::material(self.teeth),
            GearSeries::LowStrength => standard::material(self.teeth),
        }
    }

    /// Approximate web fill only when no mesh or CAD volume is available.
    pub fn fallback_volume_m3(self) -> f64 {
        const WEB_FILL: f64 = gear::WEB_FILL;
        std::f64::consts::PI * self.pitch_radius_m().powi(2) * self.face_width_m() * WEB_FILL
    }
}

impl Gear {
    /// A revolute mate identifies the rotating body. Only associate a CAD gear
    /// when that body has exactly one candidate. Compound shafts need explicit bindings.
    pub(crate) fn install(
        robot: &mut SimRobotSpec,
        bundle: &crate::RobotCadBundle,
    ) -> Result<(), crate::ModelError> {
        if let Some(cad) = &robot.cad {
            for key in robot.components.gears.keys() {
                if cad.component_occurrences.contains_key(key) {
                    return Err(format!("gear ID {key} is already used by a device").into());
                }
            }
        }
        let gears = &mut robot.components.gears;
        let parts = &bundle.constraints.gears;
        let mut enabled = BTreeMap::new();
        for r in &bundle.constraints.gear_relations {
            let authored = bundle.overrides.gear_relations.get(&r.id);
            if authored.is_some_and(|value| value.disabled) {
                continue;
            }
            if enabled.insert(&r.id, r).is_some() {
                return Err(format!("duplicate relation {}", r.id).into());
            }
            let [Some(joint_a), Some(joint_b)] = [&r.joint_a, &r.joint_b]
                .map(|id| robot.joints.iter().position(|joint| joint.id == *id))
            else {
                return Err(format!("missing joint on relation {}", r.id).into());
            };
            let chain = robot.components.chains.get(&r.id);
            let ratio = ozton_robot::shafts::signed_ratio(
                authored
                    .and_then(|value| value.ratio_b_per_a)
                    .unwrap_or(r.ratio_b_per_a),
                chain.is_some()
                    || authored
                        .and_then(|value| value.reverse_direction)
                        .unwrap_or(r.reverse_direction),
            )
            .ok_or_else(|| format!("invalid ratio on relation {}", r.id))?;
            let mut coupling = ShaftCoupling {
                joint_a,
                joint_b,
                ratio,
                efficiency: r.efficiency,
                half_gap_rad: 0.,
                tension_radius_m: None,
            };
            if let Some(chain) = chain {
                coupling.half_gap_rad = chain.half_gap();
                robot.couplings.push(coupling);
                continue;
            }
            for index in [joint_a, joint_b] {
                let joint = &robot.joints[index];
                let joint_id = &joint.id;
                let mut matches = parts.iter().filter(|p| p.body_id == joint.child_body);
                let part = matches.next().filter(|_| matches.next().is_none());
                let key = if let Some((name, _)) = gears
                    .iter()
                    .find(|(_, g)| g.joint_id == *joint_id && g.meshes.contains(&r.id))
                {
                    name.clone()
                } else {
                    let key = match part {
                        Some(p) => gears
                            .iter()
                            .find(|(_, g)| {
                                g.joint_id == *joint_id
                                    && (g.occurrence.is_empty() || g.occurrence == p.occurrence)
                            })
                            .map(|(id, _)| id.clone())
                            .unwrap_or_else(|| {
                                format!("gear:{}:{}", joint_id, p.occurrence.join("/"))
                            }),
                        None => format!("mesh:{}:{}", r.id, joint_id),
                    };
                    if robot
                        .cad
                        .as_ref()
                        .is_some_and(|cad| cad.component_occurrences.contains_key(&key))
                        && !gears.contains_key(&key)
                    {
                        return Err(format!("gear ID {key} is already used by a device").into());
                    }
                    gears
                        .entry(key.clone())
                        .or_insert_with(|| Self {
                            joint_id: joint_id.clone(),
                            ..Self::default()
                        })
                        .meshes
                        .push(r.id.clone());
                    key
                };
                let gear = gears
                    .get_mut(&key)
                    .ok_or_else(|| format!("missing gear {key}"))?;
                let part = if gear.occurrence.is_empty() {
                    part
                } else {
                    Some(
                        parts
                            .iter()
                            .find(|p| {
                                p.body_id == joint.child_body && p.occurrence == gear.occurrence
                            })
                            .ok_or_else(|| {
                                format!("gear {key} has no such CAD occurrence on shaft {joint_id}")
                            })?,
                    )
                };
                if let (Some(cad), Some(part)) = (&mut robot.cad, part) {
                    let size = SpurGear::from_cad(part);
                    if gear.size.is_some_and(|requested| requested != size) {
                        return Err(format!("gear {key} size disagrees with its CAD part").into());
                    }
                    gear.size = Some(size);
                    gear.occurrence.clone_from(&part.occurrence);
                    cad.component_occurrences
                        .insert(key, part.occurrence.clone());
                }
            }
            coupling.half_gap_rad = Self::half_gap(gears, r, ratio);
            robot.couplings.push(coupling);
        }
        for id in robot.components.chains.keys() {
            if !enabled.contains_key(id) {
                return Err(format!("unbound chain {id}").into());
            }
        }
        for (name, gear) in gears {
            for id in &gear.meshes {
                if robot.components.chains.contains_key(id)
                    || !enabled.get(id).is_some_and(|relation| {
                        relation.joint_a == gear.joint_id || relation.joint_b == gear.joint_id
                    })
                {
                    return Err(format!("unknown mesh {id} on gear {name}").into());
                }
            }
        }
        Ok(())
    }
}
