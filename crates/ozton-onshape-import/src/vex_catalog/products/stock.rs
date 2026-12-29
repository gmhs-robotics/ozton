//! Stock numbers already recognized by the CAD importer and scene finishes.
//! Kit numbers can cover several lengths or bores. Keep the CAD variant on the occurrence.
pub(super) const ACCESSORIES: &[(&str, &str, &str)] = &[
    ("217-8004", "VersaHex adapter", "VersaHex Adapter"),
    (
        "276-6101",
        "Shaft collar",
        "Star Drive Clamping Shaft Collar",
    ),
    ("276-6103", "Shaft collar", "Star Drive Shaft Collar"),
    ("228-3510", "Shaft collar", "Rubber Shaft Collar"),
    ("276-3877", "Sprocket", "12T High Strength Sprocket"),
    ("276-3880", "Sprocket", "30T High Strength Sprocket"),
    ("276-2172", "Chain", "High Strength Chain"),
    (
        "276-8034",
        "Shaft adapter",
        "High Strength Shaft Adapter · Round Bore",
    ),
    (
        "276-8235",
        "Shaft adapter",
        "High Strength Shaft Adapter · Square Bore",
    ),
    ("276-3881", "Gear insert", "High Strength Gear Inserts"),
    ("276-1209", "Bearing", "Flat Bearing"),
    ("276-2016", "Bearing", "Pillow Block Bearing"),
    ("276-8383", "Bearing", "High Strength Pillow Block Bearing"),
    ("275-1066", "Spacer", "Nylon Spacer · 1/2\" OD"),
    ("276-6340", "Spacer", "Nylon Spacer · 3/8\" OD"),
    ("276-3441", "Spacer", "High Strength Shaft Spacer"),
    ("275-1024", "Washer", "Steel Washer"),
    ("275-1027", "Nut", "#8-32 Nylock Nut"),
    ("276-2013", "Standoff", "#8-32 Standoff"),
    ("276-6484", "Angle", "Aluminum Angle"),
    ("276-5007", "Screw", "#8-32 × 1/2\" Star Drive Screw"),
    ("276-4993", "Screw", "#8-32 × 5/8\" Star Drive Screw"),
    ("276-4994", "Screw", "#8-32 × 3/4\" Star Drive Screw"),
    ("276-4995", "Screw", "#8-32 × 7/8\" Star Drive Screw"),
    ("276-4996", "Screw", "#8-32 × 1\" Star Drive Screw"),
    ("276-4997", "Screw", "#8-32 × 1-1/4\" Star Drive Screw"),
    ("276-4998", "Screw", "#8-32 × 1-1/2\" Star Drive Screw"),
    ("276-4999", "Screw", "#8-32 × 1-3/4\" Star Drive Screw"),
    ("276-5004", "Screw", "#8-32 × 2\" Star Drive Screw"),
    ("276-8016", "Screw", "#8-32 × 2-1/2\" Star Drive Screw"),
];

pub(super) const STRUCTURE: &[(&str, &str, &str)] = &[
    ("276-1149", "Shaft", "Standard Shaft"),
    ("276-7465", "Shaft", "High Strength Shaft"),
    ("276-2289", "Channel", "Aluminum C-Channel"),
];

// Store pages cover product families. Discontinued or specialized items use
// the official store search, never a URL supplied by a CAD file.
pub(super) fn page(kind: &str, sku: &str) -> Option<&'static str> {
    Some(match sku {
        "276-4810" => "276-4810",
        "276-4811" => "276-4811",
        "276-4831" => "276-4831",
        "276-4852" => "276-4852",
        "276-6050" => "276-6050",
        "276-4855" => "276-4855",
        "276-4842" | "276-7040" => "276-4842",
        "276-7465" | "276-8383" | "276-3441" => "hs-hardware",
        "217-6350" | "217-6351" | "217-6352" | "217-6353" | "217-6354" | "217-6355" => {
            "compression-wheels"
        }
        _ if sku.starts_with("217-") => return None,
        _ => match kind {
            "Motor" | "Cartridge" => "276-4840",
            "Wheel" => "wheels",
            "Shaft" => "drive-shafts",
            "Channel" | "Angle" | "Plate" | "Gusset" | "Flat bar" | "Angle bracket" => {
                "v5-structure"
            }
            "Gear" => "gears",
            "Shaft collar" => "v5-shaft-collars",
            "Chain" | "Sprocket" | "Sprocket insert" => "hs-sprockets-and-chain",
            "Shaft adapter" | "Gear insert" | "Shaft insert" => "hs-hardware",
            "Bearing" => "v5-bearings",
            "Spacer" | "Washer" => "spacers-washers",
            "Screw" | "Bolt" => "all-screws",
            "Nut" => "nuts-8-32",
            "Standoff" => "standoffs-8-32",
            "Rubber band" => "rubber-bands",
            _ => return None,
        },
    })
}
