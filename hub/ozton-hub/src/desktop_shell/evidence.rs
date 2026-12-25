use ozton_sim_core::field::judging::{Decision, Finding};

use super::*;
use crate::{desktop_robot::project_point, scene};

pub(super) fn overlay(
    mut image: Div,
    matrix: glam::Mat4,
    size: [f32; 2],
    findings: &[Finding],
    p: Palette,
) -> Div {
    const HEIGHT: f32 = 23.;
    const MARGIN: f32 = 7.;
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
    let mut occupied = Vec::new();
    let mut leaders = Vec::new();
    for finding in findings.iter().rev() {
        let Some(mark) = &finding.mark else { continue };
        let [x, y, z] = mark.point_m.map(|v| v as f32);
        let Some((anchor, _)) = project_point(matrix, rect, scene::ground(x, y, z.max(0.012)))
        else {
            continue;
        };
        if !rect.contains(anchor) {
            continue;
        }
        let text = match &mark.label {
            Some(label) => format!("{} · {label}", finding.rule),
            None => finding.rule.clone(),
        };
        let width = (text.chars().count() as f32 * 6.5 + 18.).min(rect.width() - MARGIN * 2.);
        if width <= 0. || rect.height() < HEIGHT + 2. * MARGIN {
            continue;
        }
        let right = (anchor.x + 12.).clamp(MARGIN, rect.width() - MARGIN - width);
        let left = (anchor.x - width - 12.).clamp(MARGIN, rect.width() - MARGIN - width);
        let top = (anchor.y - HEIGHT - 10.).clamp(MARGIN, rect.height() - MARGIN - HEIGHT);
        let Some(label) = (0..=findings.len())
            .flat_map(|step| {
                let offset = step as f32 * (HEIGHT + MARGIN);
                [top - offset, top + offset].into_iter().flat_map(move |y| {
                    [right, left].map(|x| {
                        emath::Rect::from_min_size(emath::pos2(x, y), emath::vec2(width, HEIGHT))
                    })
                })
            })
            .find(|label| {
                rect.shrink(MARGIN).contains_rect(*label)
                    && occupied
                        .iter()
                        .all(|other| !label.expand(3.).intersects(*other))
            })
        else {
            continue;
        };
        occupied.push(label);
        let color = match finding.decision {
            Decision::Info => p.accent,
            Decision::Pass => p.green,
            Decision::Review => p.yellow,
            Decision::Fail | Decision::Violation => p.red,
        };
        let edge = emath::pos2(
            anchor.x.clamp(label.left(), label.right()),
            anchor.y.clamp(label.top(), label.bottom()),
        );
        leaders.push((edge, anchor, color));
        image = image.child(
            div()
                .absolute()
                .left(px(label.left()))
                .top(px(label.top()))
                .w(px(width))
                .h(px(HEIGHT))
                .flex()
                .items_center()
                .px_2()
                .rounded_md()
                .bg(p.panel)
                .border_1()
                .border_color(color)
                .text_xs()
                .text_color(p.text)
                .overflow_hidden()
                .whitespace_nowrap()
                .child(text),
        );
    }
    image.child(
        canvas(
            |_, _, _| {},
            move |bounds, _, window, _| {
                let point_at = |pt: emath::Pos2| bounds.origin + point(px(pt.x), px(pt.y));
                for (edge, anchor, color) in &leaders {
                    let direction = (*anchor - *edge).normalized();
                    let side = emath::vec2(-direction.y, direction.x) * 3.;
                    let back = *anchor - direction * 6.;
                    let mut leader = PathBuilder::stroke(px(1.2));
                    leader.move_to(point_at(*edge));
                    leader.line_to(point_at(*anchor));
                    leader.move_to(point_at(back + side));
                    leader.line_to(point_at(*anchor));
                    leader.line_to(point_at(back - side));
                    if let Ok(path) = leader.build() {
                        window.paint_path(path, *color);
                    }
                }
            },
        )
        .absolute()
        .size_full(),
    )
}
