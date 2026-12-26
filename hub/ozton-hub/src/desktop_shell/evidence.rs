use ozton_sim_core::field::judging::{Decision, Finding};

use super::*;
use crate::{desktop_robot::project_point, scene};

pub(super) fn overlay(
    mut image: Div,
    matrix: glam::Mat4,
    size: [f32; 2],
    findings: &[Finding],
    p: Palette,
    mut occupied: Vec<emath::Rect>,
    scale: f32,
) -> Div {
    let height = 23. * scale;
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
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
        let width = (text.chars().count() as f32 * 6.5 + 18.) * scale;
        let Some(label) = place_label(rect, anchor, emath::vec2(width, height), &occupied) else {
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
                .w(px(label.width()))
                .h(px(height))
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

fn place_label(
    viewport: emath::Rect,
    anchor: emath::Pos2,
    size: emath::Vec2,
    occupied: &[emath::Rect],
) -> Option<emath::Rect> {
    const MARGIN: f32 = 7.;
    let bounds = viewport.shrink(MARGIN);
    let width = size.x.min(bounds.width());
    let height = size.y;
    if width <= 0. || bounds.height() < height {
        return None;
    }
    let clamp_x = |x: f32| x.clamp(bounds.left(), (bounds.right() - width).max(bounds.left()));
    let right = clamp_x(anchor.x + 12.);
    let left = clamp_x(anchor.x - width - 12.);
    let top =
        (anchor.y - height - 10.).clamp(bounds.top(), (bounds.bottom() - height).max(bounds.top()));
    let stride = height + MARGIN;
    let rows = (bounds.height() / stride).ceil() as usize;
    (0..rows)
        .flat_map(|step| {
            let offset = step as f32 * stride;
            [top - offset, top + offset].into_iter().flat_map(move |y| {
                [right, left].map(|x| {
                    emath::Rect::from_min_size(emath::pos2(x, y), emath::vec2(width, height))
                })
            })
        })
        .find(|label| {
            bounds.contains_rect(*label)
                && occupied
                    .iter()
                    .all(|other| !label.expand(3.).intersects(*other))
        })
}

#[cfg(test)]
mod tests {
    use emath::{pos2, vec2, Rect};

    use super::place_label;

    #[test]
    fn referee_labels_leave_live_controls_and_prior_findings_clear() {
        let viewport = Rect::from_min_size(pos2(0., 0.), vec2(260., 144.));
        let loader = Rect::from_min_size(pos2(68., 45.), vec2(128., 25.));
        let place =
            |occupied: &[Rect]| place_label(viewport, pos2(130., 80.), vec2(105., 23.), occupied);
        assert!(place(&[]).unwrap().intersects(loader));
        let first = place(&[loader]).unwrap();
        let second = place(&[loader, first]).unwrap();
        for label in [first, second] {
            assert!(viewport.contains_rect(label));
            assert!(!label.intersects(loader));
        }
        assert!(!first.intersects(second));
        assert_eq!(place(&[viewport]), None);
    }
}
