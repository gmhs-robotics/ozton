//! Display identities for parts that do not have their own simulation component.

use super::{clean_display_name, is_collar_feature, mechanical::part_numbers};

/// Identify passive hardware in a CAD label or a " / "-separated occurrence name.
/// Only the leaf determines the kind, except for a collar exported as a CAD feature.
/// Active devices (including the V5 radio), shafts and channels use `Component`.
pub fn passive_kind(label: &str) -> Option<&'static str> {
    let label = clean_display_name(label).to_ascii_lowercase();
    let mut path = label.rsplit(" / ");
    let leaf = path.next()?;
    // Onshape can repeat the instance label on its mesh, without the <n> suffix.
    // Cut-Extrude2 alone is a generic feature name, even under a motor or roller.
    if is_collar_feature(leaf) {
        let parent = path.find(|name| !is_collar_feature(name))?;
        let words = words(parent);
        return words
            .windows(2)
            .any(|pair| matches!(pair, ["shaft", "collar" | "collars"]))
            .then_some("Shaft collar");
    }
    classify(leaf)
}

fn words(label: &str) -> Vec<&str> {
    label
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|word| !word.is_empty())
        .collect()
}

// Exact stock numbers observed in the VEX CAD exports. Several lengths and
// bore options share a number, so identify the family without inferring dimensions.
fn by_sku(sku: &str) -> Option<&'static str> {
    Some(match sku {
        "217-8004" => "VersaHex adapter",
        "276-6101" | "276-6103" | "228-3510" => "Shaft collar",
        "276-3877" | "276-3880" => "Sprocket",
        "276-2172" => "Chain",
        "276-8034" | "276-8235" => "Shaft adapter",
        "276-3881" => "Gear insert",
        "276-1209" | "276-2016" | "276-8383" => "Bearing",
        "275-1066" | "276-6340" | "276-3441" => "Spacer",
        "275-1024" => "Washer",
        "275-1027" => "Nut",
        "276-2013" => "Standoff",
        "276-6484" => "Angle",
        "276-4993" | "276-4994" | "276-4995" | "276-4996" | "276-4997" | "276-4998"
        | "276-4999" | "276-5004" | "276-5007" | "276-8016" => "Screw",
        _ => return None,
    })
}

/// Accept a cleaned, lowercase leaf label, optionally including the part number.
pub(super) fn classify(label: &str) -> Option<&'static str> {
    if let Some(kind) = part_numbers(label, "").find_map(by_sku) {
        return Some(kind);
    }

    let words = words(label);
    let has = |word: &str| words.contains(&word);
    let pair = |a: &str, b: &str| words.windows(2).any(|w| w == [a, b]);
    let aliases = |entries: &[(&str, &'static str)]| {
        entries
            .iter()
            .find_map(|&(word, kind)| has(word).then_some(kind))
    };

    // Match the accessory before the product it fits (e.g. a sprocket insert,
    // shaft spacer, radio bracket or chain sprocket).
    if has("versahex")
        || pair("versa", "hex")
        || words.iter().any(|w| {
            matches!(
                *w,
                "versahexadapter" | "versahexadaptor" | "versahexhub" | "versahexinsert"
            )
        })
    {
        return Some("VersaHex adapter");
    }
    if let Some(kind) = aliases(&[
        ("screw", "Screw"),
        ("bolt", "Bolt"),
        ("nut", "Nut"),
        ("nylock", "Nut"),
        ("nyloc", "Nut"),
        ("locknut", "Nut"),
        ("keps", "Nut"),
        ("washer", "Washer"),
        ("rivet", "Rivet"),
        ("standoff", "Standoff"),
        ("spacer", "Spacer"),
        ("retainer", "Retainer"),
    ]) {
        return Some(kind);
    }

    let shaft = has("shaft") || has("axle");
    if has("insert") {
        return Some(if has("gear") {
            "Gear insert"
        } else if shaft {
            "Shaft insert"
        } else if has("sprocket") {
            "Sprocket insert"
        } else {
            "Insert"
        });
    }
    if has("adapter") || has("adaptor") {
        return Some(if shaft { "Shaft adapter" } else { "Adapter" });
    }
    if shaft && (has("collar") || has("collars")) {
        return Some("Shaft collar");
    }
    if has("hub") && (has("wheel") || has("flex")) {
        return Some("Wheel hub");
    }

    for (a, b, kind) in [
        ("stand", "off", "Standoff"),
        ("connector", "pin", "Connector pin"),
        ("battery", "clip", "Battery clip"),
        ("angle", "bracket", "Angle bracket"),
        ("flat", "bar", "Flat bar"),
        ("aluminum", "angle", "Angle"),
        ("aluminium", "angle", "Angle"),
        ("steel", "angle", "Angle"),
        ("pillow", "block", "Bearing"),
    ] {
        if pair(a, b) {
            return Some(kind);
        }
    }
    aliases(&[
        ("bracket", "Bracket"),
        ("mount", "Mount"),
        ("gusset", "Gusset"),
        ("bearing", "Bearing"),
        ("plate", "Plate"),
        ("sprocket", "Sprocket"),
        ("chain", "Chain"),
    ])
}
