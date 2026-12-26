//! Game commands anchored to the same frame and camera as the field image.
use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;

use super::{viewport, Source};
use crate::{
    scene,
    shell::Hub,
    theme::{ui_px, Palette},
    ui as controls,
    workspaces::robot::project_point,
};

pub(crate) fn overlay(
    pane: &viewport::Pane,
    id: u64,
    matrix: glam::Mat4,
    size: [f32; 2],
    scale: f32,
    p: Palette,
    cx: &Context<Hub>,
) -> (Div, Vec<emath::Rect>) {
    let mut scene = div().absolute().w(px(size[0])).h(px(size[1]));
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
    let height = 25. * scale;
    let mut occupied = Vec::new();
    for control in &pane.controls {
        let [x, y, z] = control.point_m.map(|v| v as f32);
        let Some((at, _)) = project_point(matrix, rect, scene::ground(x, y, z)) else {
            continue;
        };
        let readout_width = control
            .readout
            .as_ref()
            .map_or(0., |s| s.len().max(6) as f32 * 7. + 6.);
        let width = (control.label.chars().count() as f32 * 6.5 + 18. + readout_width) * scale;
        if !rect.contains(at) || width + 8. > size[0] || height + 8. > size[1] {
            continue;
        }
        let left = (at.x - width / 2.).clamp(4., size[0] - width - 4.);
        let gap = 9. * scale;
        let Some(label) = [at.y - gap - height, at.y + gap]
            .into_iter()
            .map(|top| {
                emath::Rect::from_min_size(emath::pos2(left, top), emath::vec2(width, height))
            })
            .find(|r| {
                rect.contains_rect(*r)
                    && occupied
                        .iter()
                        .all(|other| !r.expand(3.).intersects(*other))
            })
        else {
            continue;
        };
        occupied.push(label);
        let key = control.id;
        let tip = control.hint.clone();
        scene = scene
            .child(
                div()
                    .absolute()
                    .left(px(at.x))
                    .top(px(at.y.min(label.bottom())))
                    .w(px(1.))
                    .h(px(gap))
                    .bg(p.accent),
            )
            .child(
                controls::Button::Secondary
                    .render((key, id), true, p)
                    .min_h(px(height))
                    .px_0()
                    .absolute()
                    .left(px(left))
                    .top(px(label.top()))
                    .w(px(width))
                    .h(px(height))
                    .occlude()
                    .rounded(ui_px(4.))
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(p.text)
                    .bg(p.panel)
                    .gap_2()
                    .child(control.label.clone())
                    .when_some(control.readout.clone(), |el, text| {
                        el.child(div().text_color(p.muted).child(text))
                    })
                    .tooltip(move |w, cx| Tooltip::new(tip.clone()).build(w, cx))
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        cx.stop_propagation();
                        let Some(pane) = hub.views.get(&id) else {
                            return;
                        };
                        let Some(control) = pane.controls.iter().find(|c| c.id == key) else {
                            return;
                        };
                        let Some(tab) = hub.model.field.tab_mut(id) else {
                            return;
                        };
                        if let Source::Simulation(sim) = &mut tab.source {
                            if sim.running() && tab.replay.follow_live {
                                sim.activate_control(control);
                                hub.model.field.focus(id);
                                hub.focus.focus(w, cx);
                                cx.notify();
                            }
                        }
                    })),
            );
    }
    (scene, occupied)
}
