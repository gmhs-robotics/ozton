use std::collections::HashSet;

use gpui::{prelude::*, *};
use ozton_simulator::field::judging::Decision;

use super::viewport;
use crate::{scene, shell::Hub, theme::Palette, ui as controls, workspaces::robot::project_point};

pub(crate) fn overlay(
    id: u64,
    scale: f32,
    size: [f32; 2],
    pane: &viewport::Pane,
    p: Palette,
    mut occupied: Vec<emath::Rect>,
    cx: &Context<Hub>,
) -> Option<Div> {
    let matrix = pane.matrix?;
    let height = 23. * scale;
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
    let mut layer = div().absolute().inset_0();
    for (index, (name, [x, y, _])) in pane.comparisons.iter().enumerate() {
        let Some((anchor, _)) =
            project_point(matrix, rect, scene::ground(*x as f32, *y as f32, 0.028))
                .filter(|(p, _)| rect.contains(*p))
        else {
            continue;
        };
        let width = (name.chars().count() as f32 * 6.5 + 18.) * scale;
        let Some(label) = place_label(rect, anchor, emath::vec2(width, height), &occupied) else {
            continue;
        };
        occupied.push(label);
        let color = scene::path_color(index + 1);
        layer = layer.child(
            div()
                .absolute()
                .left(px(label.left()))
                .top(px(label.top()))
                .max_w(px(label.width()))
                .h(px(height))
                .px_2()
                .flex()
                .items_center()
                .rounded_full()
                .border_1()
                .border_color(Rgba {
                    r: color.r,
                    g: color.g,
                    b: color.b,
                    a: color.a,
                })
                .bg(p.panel)
                .text_size(crate::theme::ui_px(12.))
                .text_color(p.text)
                .text_ellipsis()
                .child(name.clone()),
        );
    }
    let mut seen = HashSet::new();
    for (index, finding) in pane.findings.iter().enumerate().rev() {
        if matches!(finding.decision, Decision::Pass | Decision::Info)
            || !seen.insert(&finding.rule)
        {
            continue;
        }
        let anchor = finding
            .mark
            .as_ref()
            .and_then(|mark| {
                let [x, y, z] = mark.point_m.map(|v| v as f32);
                project_point(matrix, rect, scene::ground(x, y, z.max(0.012))).map(|v| v.0)
            })
            .filter(|point| rect.contains(*point))
            .unwrap_or(emath::pos2(0., 100. * scale));
        let text = finding.rule.clone();
        let width = (text.chars().count() as f32 * 6.5 + 18.) * scale;
        let Some(label) = place_label(rect, anchor, emath::vec2(width, height), &occupied) else {
            continue;
        };
        occupied.push(label);
        let color = super::rulebook::decision_color(finding.decision, p);
        let edition = pane.edition.clone();
        let finding = finding.clone();
        let description = format!("{} · {:?} · {}", text, finding.decision, finding.message);
        let action = div()
            .id(SharedString::from(format!("referee-rule-{id}-{index}")))
            .role(Role::Button)
            .aria_label(description.clone())
            .absolute()
            .left(px(label.left()))
            .top(px(label.top()))
            .w(px(label.width()))
            .h(px(height))
            .flex()
            .items_center()
            .justify_center()
            .rounded_full()
            .border_1()
            .border_color(color)
            .bg(p.panel)
            .text_size(crate::theme::ui_px(12.))
            .font_weight(FontWeight::SEMIBOLD)
            .text_color(p.text)
            .child(text)
            .occlude()
            .hover(move |el| el.bg(p.panel.blend(color.opacity(0.16))))
            .tooltip(move |w, cx| {
                gpui_component::tooltip::Tooltip::new(description.clone()).build(w, cx)
            })
            .on_click(cx.listener(move |hub, _, window, cx| {
                cx.stop_propagation();
                hub.focus.focus(window, cx);
                hub.open_rule(id, edition.clone(), finding.clone(), cx);
            }));
        layer = layer.child(controls::interactive(action, p));
    }
    Some(layer)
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
