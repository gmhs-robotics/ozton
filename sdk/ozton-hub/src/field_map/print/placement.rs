use pdf_writer::Content;

use super::{FieldMap, LEFT, PAGE_WIDTH, line, map_label, ruler, text};

pub(super) fn placement_page(map: &FieldMap) -> Content {
    let tags = &map.apriltag.tags;
    let height_mm = tags[0].center_m()[2] * 1000.0;
    let edge_mm = tags[0].edge_m() * 1000.0;
    let center = tags[0].center_m();
    let offset_mm = center[0].abs().min(center[1].abs()) * 1000.0;
    let mut page = Content::new();
    text(
        &mut page,
        LEFT,
        738.0,
        25.0,
        "Ozton portable practice field",
    );
    map_label(&mut page, map);
    lines(
        &mut page,
        678.0,
        &[
            "1. Print tag pages on US Letter at Actual size (100%). Disable Fit or Shrink.",
            "2. Check the ruler and black square with a physical ruler before placing tags.",
            "3. Match the VEX wall numbers in the diagram to your field setup.",
            "4. Trim along the outer corner marks and keep the white quiet zone intact.",
            "5. Back each tag rigidly and mount it upright on the inside wall below the strip.",
        ],
    );
    text(
        &mut page,
        LEFT,
        579.0,
        11.0,
        &format!(
            "Tag centers are {height_mm:.0} mm above the floor and {offset_mm:.0} mm from the wall midpoint."
        ),
    );
    text(
        &mut page,
        LEFT,
        561.0,
        11.0,
        &format!(
            "Black squares measure {edge_mm:.1} mm per edge. Align each face to the strip plane."
        ),
    );
    plan_view(&mut page, map);
    ruler(&mut page, LEFT, 120.0);
    text(
        &mut page,
        LEFT,
        69.0,
        10.0,
        "Nominal practice placement. Survey the mounted targets before measuring pose accuracy.",
    );
    page
}

fn plan_view(page: &mut Content, map: &FieldMap) {
    let center = [PAGE_WIDTH / 2.0, 342.0];
    let half = 151.0;
    let project = |xy: [f32; 3]| {
        [
            center[0] + xy[0] * half / map.gps.inner_wall_m,
            center[1] + xy[1] * half / map.gps.inner_wall_m,
        ]
    };
    page.rect(center[0] - half, center[1] - half, 2.0 * half, 2.0 * half)
        .stroke();
    for strip in &map.gps.strips {
        let [nx, ny, _] = strip.inward_normal;
        let position = project([-nx * map.gps.inner_wall_m, -ny * map.gps.inner_wall_m, 0.0]);
        let label_x = position[0] - 17.0 - nx * 27.0;
        let label_y = position[1] - 3.0 - ny * 17.0;
        text(page, label_x, label_y, 10.0, &format!("Strip {}", strip.id));
        text(
            page,
            label_x,
            label_y - 11.0,
            8.0,
            &format!("{} deg", (u16::from(strip.id) % 4) * 90),
        );
    }
    for tag in &map.apriltag.tags {
        let [x, y] = project(tag.center_m());
        let dx = (x - center[0]) / half;
        let dy = (y - center[1]) / half;
        let [nx, ny] = if dx.abs() > dy.abs() {
            [dx.signum(), 0.0]
        } else {
            [0.0, dy.signum()]
        };
        let [x, y] = [x - nx * 16.0, y - ny * 16.0];
        page.rect(x - 12.0, y - 8.0, 24.0, 16.0).stroke();
        text(page, x - 8.5, y - 4.0, 10.0, &tag.id.to_string());
    }
    let [x, y] = center;
    line(page, [x, y], [x, y + 38.0]);
    line(page, [x - 4.0, y + 33.0], [x, y + 38.0]);
    line(page, [x + 4.0, y + 33.0], [x, y + 38.0]);
    line(page, [x, y], [x + 38.0, y]);
    line(page, [x + 33.0, y + 4.0], [x + 38.0, y]);
    line(page, [x + 33.0, y - 4.0], [x + 38.0, y]);
    text(page, x - 23.0, y + 47.0, 10.0, "+Y forward");
    text(page, x + 43.0, y - 3.0, 10.0, "+X right");
    text(
        page,
        center[0] - half,
        center[1] - half - 43.0,
        10.0,
        "Top view, looking down. Boxes show tag IDs.",
    );
}

fn lines(page: &mut Content, top: f32, lines: &[&str]) {
    for (index, line) in lines.iter().enumerate() {
        text(page, LEFT, top - index as f32 * 17.0, 11.0, line);
    }
}
