//! Generate the phone's typed field constants without adding a runtime resource dependency.
use std::{env, fs, path::Path};

use ozton_scene::field_map::{ROBOT_TAG_CODES, field_map};

fn vector<const N: usize, T: ToString>(values: [T; N]) -> String {
    format!("SIMD{N}({})", values.map(|v| v.to_string()).join(", "))
}

fn swift_source() -> String {
    let map = field_map();
    let gps = &map.gps;
    let tags = &map.apriltag;
    let strips = gps
        .strips
        .iter()
        .map(|s| {
            format!(
                r#"            Strip(
                id: {}, phase: {},
                startTopCornerM: {},
                columnTangent: {},
                inwardNormal: {}
            ),"#,
                s.id,
                s.phase,
                vector(s.start_top_corner_m),
                vector(s.column_tangent),
                vector(s.inward_normal)
            )
        })
        .collect::<Vec<_>>()
        .join("\n");
    let cells = tags
        .bit_cells
        .chunks(6)
        .map(|row| {
            let entries = row
                .iter()
                .map(|&cell| vector(cell))
                .collect::<Vec<_>>()
                .join(", ");
            format!("        {entries},")
        })
        .collect::<Vec<_>>()
        .join("\n");
    let codes = ROBOT_TAG_CODES
        .chunks(6)
        .map(|row| {
            let entries = row
                .iter()
                .map(|code| format!("0x{code:09x}"))
                .collect::<Vec<_>>()
                .join(", ");
            format!("        {entries},")
        })
        .collect::<Vec<_>>()
        .join("\n");
    let [first, last] = tags.robot_id_range;
    format!(
        r#"// Generated from crates/ozton-game/catalog/game.toml by ozton-scene's field_swift example.
// See apriltag-LICENSE.txt for the tag36h11 bit layout.

extension GPSField {{
    static let portable = GPSField(
        schemaVersion: {},
        id: {:?},
        revision: {},
        innerWallM: {},
        stripTopM: {},
        rowHeightM: {},
        columnsPerStrip: {},
        lfsrSeed: {},
        lfsrTapMask: {},
        strips: [
{strips}
        ]
    )
}}

extension RobotTagFamily {{
    static let name = {:?}
    static let widthAtBorder = {}
    static let totalWidth = {}
    static let firstID: UInt32 = {first}
    static let lastID: UInt32 = {last}
    static let codes: [UInt64] = [
{codes}
    ]
    static let bitCells: [SIMD2<UInt32>] = [
{cells}
    ]
}}
"#,
        map.schema_version,
        map.identity.id,
        map.identity.revision,
        gps.inner_wall_m,
        gps.strip_top_m,
        gps.row_height_m,
        gps.columns_per_strip,
        gps.lfsr_seed,
        gps.lfsr_tap_mask,
        tags.family,
        tags.width_at_border,
        tags.total_width
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../ios/OztonHub/Vision/FieldMap.generated.swift");
    let source = swift_source();
    match env::args().nth(1).as_deref() {
        Some("--write") => fs::write(path, source)?,
        Some("--check") => {
            if fs::read_to_string(path)?.replace("\r\n", "\n") != source {
                return Err(
                    "Stale Swift field map. Run the field_swift example with --write.".into(),
                );
            }
        }
        _ => return Err("Specify --check or --write".into()),
    }
    Ok(())
}
