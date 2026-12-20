//! Vector US Letter handout generated from the same geometry as camera alignment.

mod placement;

use pdf_writer::{Content, Finish, Name, Pdf, Rect, Ref, Str};
use placement::placement_page;

use super::{AprilTags, FieldMap, Tag, practice_map};

const PAGE_WIDTH: f32 = 612.0;
const PAGE_HEIGHT: f32 = 792.0;
const POINTS_PER_METER: f32 = 72.0 / 0.0254;
const FONT: Name<'static> = Name(b"F1");
const LEFT: f32 = 40.0;

pub(crate) fn practice_kit() -> Vec<u8> {
    let map = practice_map();
    let pages = std::iter::once(placement_page(map))
        .chain(map.apriltag.tags.iter().map(|tag| tag_page(map, tag)))
        .chain(std::iter::once(license_page()));
    let mut pdf = Pdf::new();
    let (catalog, tree, font) = (Ref::new(1), Ref::new(2), Ref::new(3));
    pdf.catalog(catalog).pages(tree);
    pdf.type1_font(font).base_font(Name(b"Helvetica"));

    let mut ids = Vec::new();
    for (index, contents) in pages.enumerate() {
        let id = Ref::new(4 + 2 * index as i32);
        let stream = id.next();
        let mut page = pdf.page(id);
        page.parent(tree)
            .media_box(Rect::new(0.0, 0.0, PAGE_WIDTH, PAGE_HEIGHT))
            .contents(stream);
        page.resources().fonts().pair(FONT, font);
        page.finish();
        pdf.stream(stream, &contents.finish());
        ids.push(id);
    }
    let count = ids.len() as i32;
    pdf.pages(tree).kids(ids).count(count);
    pdf.finish()
}

fn tag_page(map: &FieldMap, tag: &Tag) -> Content {
    let mut page = Content::new();
    let title = format!("{} / tag {}", map.apriltag.family, tag.id);
    text(&mut page, LEFT, 738.0, 25.0, &title);
    map_label(&mut page, map);
    text(
        &mut page,
        LEFT,
        675.0,
        11.0,
        "This edge up. Keep the white margin inside the cut marks.",
    );
    let cell = tag.edge_m() * POINTS_PER_METER / f32::from(map.apriltag.width_at_border);
    let full = cell * f32::from(map.apriltag.total_width);
    let left = (PAGE_WIDTH - full) / 2.0;
    let bottom = (PAGE_HEIGHT - full) / 2.0;
    print_tag(&mut page, &map.apriltag, tag, left, bottom, cell);
    for (x, direction_x) in [(left, -1.0), (left + full, 1.0)] {
        for (y, direction_y) in [(bottom, -1.0), (bottom + full, 1.0)] {
            line(
                &mut page,
                [x + 2.0 * direction_x, y],
                [x + 8.0 * direction_x, y],
            );
            line(
                &mut page,
                [x, y + 2.0 * direction_y],
                [x, y + 8.0 * direction_y],
            );
        }
    }
    ruler(&mut page, LEFT, 83.0);
    page
}

fn print_tag(page: &mut Content, family: &AprilTags, tag: &Tag, left: f32, bottom: f32, cell: f32) {
    let margin = cell * f32::from(family.quiet_zone_cells());
    let edge = cell * f32::from(family.width_at_border);
    let left = left + margin;
    let bottom = bottom + margin;
    page.set_fill_gray(0.0)
        .rect(left, bottom, edge, edge)
        .fill_nonzero();
    page.set_fill_gray(1.0);
    for [x, y] in family.white_cells(tag) {
        let x = left + f32::from(x) * cell;
        let y = bottom + edge - f32::from(y + 1) * cell;
        page.rect(x, y, cell, cell);
    }
    page.fill_nonzero().set_fill_gray(0.0);
}

fn license_page() -> Content {
    let mut page = Content::new();
    text(&mut page, LEFT, 738.0, 25.0, "AprilTag attribution");
    let license = include_str!("../../companion/field-map/apriltag-LICENSE.txt");
    for (index, line) in license.lines().enumerate() {
        text(&mut page, LEFT, 700.0 - index as f32 * 15.0, 10.0, line);
    }
    page
}

fn map_label(page: &mut Content, map: &FieldMap) {
    let title = format!(
        "Field map {} / revision {}",
        map.identity.id, map.identity.revision
    );
    text(page, LEFT, 709.0, 12.0, &title);
}

fn ruler(page: &mut Content, x: f32, y: f32) {
    let end = x + 0.1 * POINTS_PER_METER;
    line(page, [x, y], [end, y]);
    for tick in 0..=10 {
        let tick_x = x + tick as f32 * 0.01 * POINTS_PER_METER;
        let height = if tick % 5 == 0 { 8.0 } else { 4.0 };
        line(page, [tick_x, y - height], [tick_x, y]);
    }
    text(page, x, y - 23.0, 10.0, "100 mm print scale");
}

fn line(page: &mut Content, [x, y]: [f32; 2], [end_x, end_y]: [f32; 2]) {
    page.move_to(x, y).line_to(end_x, end_y).stroke();
}

fn text(page: &mut Content, x: f32, y: f32, size: f32, label: &str) {
    page.begin_text()
        .set_font(FONT, size)
        .next_line(x, y)
        .show(Str(label.as_bytes()))
        .end_text();
}
