//! Part Studio features can be anonymous even when the assembly identifies the part.
use ozton_sim_onshape::{
    clean_display_name,
    vex_catalog::{is_catalog_wheel, is_collar_feature},
};

pub(super) fn label(raw: &str, parents: &[String], collar: bool) -> String {
    if collar && is_collar_feature(raw) {
        return "Shaft collar".into();
    }
    // Only use assembly identity for opaque subparts, never named accessories.
    if (raw == "NONE"
        || raw.starts_with("CirPattern")
        || raw.starts_with("Boss-Extrude")
        || raw.contains("-solid"))
        && let Some(wheel) = parents.iter().rev().find(|name| is_catalog_wheel(name))
    {
        return clean_display_name(wheel);
    }
    clean_display_name(raw)
}
