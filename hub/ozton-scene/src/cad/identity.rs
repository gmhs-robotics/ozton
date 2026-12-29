//! Only inherit assembly names for anonymous features of recognized components.
use ozton_onshape_import::vex_catalog::{
    is_catalog_wheel, is_collar_feature, part_label, passive_kind,
};

pub(super) fn label(raw: &str, parents: &[String], collar: bool) -> String {
    if collar && is_collar_feature(raw) {
        return "VEX Steel Shaft Collar".into();
    }
    if raw == "NONE"
        || raw.starts_with("Part ")
        || raw.starts_with("Extrude")
        || raw.starts_with("CirPattern")
        || raw.starts_with("Boss-Extrude")
        || raw.contains("-solid")
    {
        for name in parents.iter().rev() {
            if is_catalog_wheel(name) || passive_kind(name) == Some("VersaHex adapter") {
                return part_label(name);
            }
        }
    }
    part_label(raw)
}
