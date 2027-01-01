//! Live game controls, 3D hover tags, and anchored quick-control popovers for the Field viewport.
mod loader;
mod scoring;

use gpui::{prelude::*, *};
use ozton_simulator::games::override_game::{
    loaders::{Controls, DropPlan, Lift, Loader, Pin, Status},
    wire::{Details, ToggleState},
    Goal, GoalKind, LoaderId, ToggleId,
};

use self::{
    loader::loader_popover,
    scoring::{goal_card, toggle_card},
};
use super::{viewport, Source};
use crate::{
    app::keybindings::{Keybindings, ShortcutAction},
    scene::{
        self,
        field_picking::{loader_live_height, nearest_alliance_loader, FieldPickTarget},
    },
    shell::{
        commands::{Command, SimFieldCommand},
        Hub,
    },
    sim::field_actions::{
        loader_id_for, parse_override_details, plan_summary, station_name, FieldActionOutcome,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon_sized, segment, segments, tooltip, Button, ButtonSize},
    workspaces::robot::project_point,
};

#[allow(clippy::too_many_arguments)]
pub(crate) fn overlay(
    pane: &viewport::Pane,
    id: u64,
    matrix: glam::Mat4,
    size: [f32; 2],
    scale: f32,
    current_plan: Option<DropPlan>,
    keybindings: &Keybindings,
    p: Palette,
    cx: &Context<Hub>,
) -> (Div, Vec<emath::Rect>) {
    let mut layer = div().absolute().w(px(size[0])).h(px(size[1]));
    let rect = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(size[0], size[1]));
    let details = pane.sim_score.as_ref().and_then(parse_override_details);
    let mut occupied = Vec::new();

    let popover_target = pane.sim_popover_open.then_some(pane.sim_selected).flatten();
    let mut loader_pill_ids = Vec::new();

    // 1. Subtle anchor pills for controllable loaders (click opens quick-control popover;
    //    Shift+Click or double-click toggles lift directly).
    let pill_h = 25. * scale;
    for control in &pane.controls {
        let loader_id = LoaderId::ALL
            .into_iter()
            .find(|candidate| candidate.zone_id() == control.id);
        if let Some(lid) = loader_id {
            if popover_target == Some(FieldPickTarget::Loader(lid)) {
                continue;
            }
            loader_pill_ids.push(lid);
        }
        let [x, y, z] = control.point_m.map(|v| v as f32);
        let Some((at, _)) = project_point(matrix, rect, scene::ground(x, y, z)) else {
            continue;
        };
        let readout_width = control
            .readout
            .as_ref()
            .map_or(0., |s| s.len().max(6) as f32 * 7. + 6.);
        let width = (control.label.chars().count() as f32 * 6.5 + 22. + readout_width) * scale;
        if !rect.contains(at) || width + 8. > size[0] || pill_h + 8. > size[1] {
            continue;
        }
        let left = (at.x - width / 2.).clamp(4., size[0] - width - 4.);
        let gap = 9. * scale;
        let Some(label_rect) = [at.y - gap - pill_h, at.y + gap]
            .into_iter()
            .map(|top| {
                emath::Rect::from_min_size(emath::pos2(left, top), emath::vec2(width, pill_h))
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
        occupied.push(label_rect);

        let is_selected = loader_id.is_some_and(|lid| {
            pane.sim_selected == Some(FieldPickTarget::Loader(lid))
                || (pane.sim_selected.is_none()
                    && current_plan.is_some_and(|plan| {
                        FieldPickTarget::Loader(lid).loader_end() == Some(plan.loader)
                    }))
        });
        let is_hovered =
            loader_id.is_some_and(|lid| pane.sim_hover == Some(FieldPickTarget::Loader(lid)));
        let key = control.id;
        let toggle = loader_id.and_then(|_| serde_json::from_str(&control.payload).ok());
        let tip = if loader_id.is_some() {
            "Click for loader controls · Shift+Click to toggle lift · Ctrl+Drag any movable body"
                .to_owned()
        } else {
            control.hint.clone()
        };
        layer = layer
            .child(
                div()
                    .absolute()
                    .left(px(at.x))
                    .top(px(at.y.min(label_rect.bottom())))
                    .w(px(1.))
                    .h(px(gap))
                    .bg(if is_selected || is_hovered {
                        p.accent
                    } else {
                        p.outline
                    }),
            )
            .child(
                crate::ui::interactive(div().id((key, id)), p)
                    .role(Role::Button)
                    .aria_selected(is_selected)
                    .flex()
                    .items_center()
                    .border_1()
                    .border_color(if is_selected { p.accent } else { p.border })
                    .bg(if is_selected { p.panel } else { p.raised })
                    .text_color(p.text)
                    .min_h(px(pill_h))
                    .px_1p5()
                    .absolute()
                    .left(px(left))
                    .top(px(label_rect.top()))
                    .w(px(width))
                    .h(px(pill_h))
                    .occlude()
                    .rounded(ui_px(4.))
                    .when(is_hovered && !is_selected, |el| el.border_color(p.accent))
                    .text_size(ui_px(12.))
                    .font_weight(FontWeight::MEDIUM)
                    .gap_1p5()
                    .when(is_selected, |el| {
                        el.child(div().size(ui_px(6.)).rounded_full().bg(p.accent))
                    })
                    .child(control.label.clone())
                    .when_some(control.readout.clone(), |el, text| {
                        el.child(
                            div()
                                .font_family(mono_font())
                                .text_color(p.muted)
                                .child(text),
                        )
                    })
                    .tooltip(tooltip(tip))
                    .on_mouse_down(
                        MouseButton::Left,
                        cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                            cx.stop_propagation();
                            if let Some(lid) = loader_id {
                                let instant_toggle = e.modifiers.shift || e.click_count >= 2;
                                if instant_toggle {
                                    hub.dispatch(
                                        Command::SimField(
                                            id,
                                            SimFieldCommand::SendPlan(lid, toggle),
                                        ),
                                        w,
                                        cx,
                                    );
                                    if let Some(pane) = hub.views.get_mut(&id) {
                                        pane.sim_selected = Some(FieldPickTarget::Loader(lid));
                                        pane.dirty = true;
                                    }
                                } else {
                                    hub.dispatch(
                                        Command::SimField(
                                            id,
                                            SimFieldCommand::Select(
                                                FieldPickTarget::Loader(lid),
                                                true,
                                            ),
                                        ),
                                        w,
                                        cx,
                                    );
                                }
                                hub.model.field.focus(id);
                                hub.focus.focus(w, cx);
                                cx.notify();
                                return;
                            }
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
                        }),
                    ),
            );
    }

    // 2. Subtle hover tag when hovering any 3D field element without an open popover/pill.
    if let Some(hover) = pane.sim_hover {
        let already_pill =
            matches!(hover, FieldPickTarget::Loader(lid) if loader_pill_ids.contains(&lid));
        if popover_target != Some(hover) && !already_pill {
            if let Some((tag, tag_rect)) =
                hover_tag(hover, details.as_ref(), matrix, rect, scale, p)
            {
                occupied.push(tag_rect);
                layer = layer.child(tag);
            }
        }
    }

    // 3. Anchored quick-control popover for the selected loader, goal, or toggle.
    if let Some(target) = popover_target {
        if let Some((popover, pop_rect)) = anchored_popover(
            id,
            target,
            details.as_ref(),
            current_plan.unwrap_or_default(),
            keybindings,
            matrix,
            rect,
            scale,
            p,
            cx,
        ) {
            occupied.push(pop_rect);
            layer = layer.child(popover);
        }
    }

    (layer, occupied)
}

fn hover_tag(
    target: FieldPickTarget,
    details: Option<&Details>,
    matrix: glam::Mat4,
    rect: emath::Rect,
    scale: f32,
    p: Palette,
) -> Option<(Div, emath::Rect)> {
    let [x, y, z] = target.anchor_m(details).map(|v| v as f32);
    let (at, _) = project_point(matrix, rect, scene::ground(x, y, z))?;
    if !rect.contains(at) {
        return None;
    }
    let text = match target {
        FieldPickTarget::Loader(lid) => {
            let status = details.and_then(|d| d.loaders.as_ref());
            let west = lid.center_m()[0] < 0.0;
            let end = target.loader_end().unwrap_or(Loader::North);
            let mm = loader_live_height(lid, status) * 1000.0;
            let name = station_name(end, west);
            if target.is_controllable_loader(status) {
                format!("{name} · {mm:.0} mm")
            } else {
                format!("{name} · {mm:.0} mm · opponent")
            }
        }
        FieldPickTarget::Goal(goal) => {
            let mm = goal.kind.height().value * 1000.0;
            format!(
                "{} · {} · {mm:.0} mm",
                format_goal_name(goal),
                goal_kind_label(goal.kind)
            )
        }
        FieldPickTarget::Toggle(tid) => {
            let state = details
                .and_then(|d| d.toggle_states.get(tid.quadrant()).copied())
                .unwrap_or_default();
            format!("{tid:?} toggle · {}", toggle_state_label(state))
        }
    };
    let h = 22. * scale;
    let w = (text.chars().count() as f32 * 6.4 + 16.) * scale;
    let left = (at.x - w / 2.).clamp(6., (rect.width() - w - 6.).max(6.));
    let top = (at.y - h - 10. * scale).clamp(6., (rect.height() - h - 6.).max(6.));
    let tag_rect = emath::Rect::from_min_size(emath::pos2(left, top), emath::vec2(w, h));
    let el = div()
        .absolute()
        .left(px(left))
        .top(px(top))
        .h(px(h))
        .px_2()
        .flex()
        .items_center()
        .rounded(ui_px(4.))
        .border_1()
        .border_color(p.outline)
        .bg(p.panel)
        .shadow_sm()
        .text_size(ui_px(11.5))
        .font_weight(FontWeight::MEDIUM)
        .text_color(p.text)
        .child(text);
    Some((el, tag_rect))
}

#[allow(clippy::too_many_arguments)]
fn anchored_popover(
    id: u64,
    target: FieldPickTarget,
    details: Option<&Details>,
    plan: DropPlan,
    keybindings: &Keybindings,
    matrix: glam::Mat4,
    rect: emath::Rect,
    scale: f32,
    p: Palette,
    cx: &Context<Hub>,
) -> Option<(Div, emath::Rect)> {
    let [x, y, z] = target.anchor_m(details).map(|v| v as f32);
    let (at, _) = project_point(matrix, rect, scene::ground(x, y, z))?;
    let status = details.and_then(|d| d.loaders.as_ref());
    let est_w = match target {
        FieldPickTarget::Loader(_) => 256. * scale,
        FieldPickTarget::Goal(_) | FieldPickTarget::Toggle(_) => 228. * scale,
    };
    let est_h = match target {
        FieldPickTarget::Loader(_) if target.is_controllable_loader(status) => 228. * scale,
        _ => 126. * scale,
    };
    let margin = 10. * scale;
    let max_left = (rect.width() - est_w - margin).max(margin);
    let max_top = (rect.height() - est_h - margin).max(margin);
    // Prefer placing the card to the right of the anchor; flip left if near the right edge.
    let offset = 16. * scale;
    let preferred_x = if at.x + offset + est_w <= rect.width() - margin {
        at.x + offset
    } else if at.x - offset - est_w >= margin {
        at.x - offset - est_w
    } else {
        at.x - est_w * 0.5
    };
    let left = preferred_x.clamp(margin, max_left);
    let top = (at.y - est_h * 0.35).clamp(margin, max_top);
    let pop_rect = emath::Rect::from_min_size(emath::pos2(left, top), emath::vec2(est_w, est_h));

    let body = match target {
        FieldPickTarget::Loader(lid) => loader_popover(id, lid, status, plan, keybindings, p, cx),
        FieldPickTarget::Goal(goal) => goal_card(id, goal, details, p, cx),
        FieldPickTarget::Toggle(tid) => toggle_card(id, tid, details, p, cx),
    };

    let card = div()
        .absolute()
        .left(px(left))
        .top(px(top))
        .w(px(est_w))
        .occlude()
        .rounded_lg()
        .border_1()
        .border_color(p.outline)
        .bg(p.panel)
        .shadow_lg()
        .p_2p5()
        .flex()
        .flex_col()
        .gap_2()
        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
        .child(body);

    Some((card, pop_rect))
}

fn close_button(id: u64, p: Palette, cx: &Context<Hub>) -> gpui_component::button::Button {
    Button::Quiet
        .icon_component(
            ("field-popover-close", id),
            ButtonSize::IconSm,
            true,
            p,
            "close",
        )
        .accessibility_label("Close field control popover")
        .tooltip(crate::ui::shortcut_hint("Close", "Esc"))
        .on_click(cx.listener(move |hub, _, _, cx| {
            cx.stop_propagation();
            if let Some(pane) = hub.views.get_mut(&id) {
                pane.sim_selected = None;
                pane.sim_popover_open = false;
                pane.dirty = true;
                cx.notify();
            }
        }))
}

fn info_row(label: &str, value: impl Into<SharedString>, dot: Option<Rgba>, p: Palette) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_2()
        .text_size(ui_px(11.5))
        .child(div().text_color(p.muted).child(label.to_owned()))
        .child(
            div()
                .flex()
                .items_center()
                .gap_1()
                .font_family(mono_font())
                .text_color(p.text)
                .when_some(dot, |el, c| {
                    el.child(div().size(ui_px(6.)).rounded_full().bg(c))
                })
                .child(value.into()),
        )
}

fn format_goal_name(goal: Goal) -> String {
    let raw = goal.id.as_str();
    if raw == "midfield" {
        return "Midfield Goal".into();
    }
    let words: Vec<String> = raw
        .split('_')
        .map(|w| {
            let mut chars = w.chars();
            match chars.next() {
                Some(first) => format!("{}{}", first.to_ascii_uppercase(), chars.as_str()),
                None => String::new(),
            }
        })
        .collect();
    format!("{} Goal", words.join(" "))
}

fn format_quadrant_name(quadrant: &str) -> String {
    quadrant
        .split('_')
        .map(|w| {
            let mut chars = w.chars();
            match chars.next() {
                Some(first) => format!("{}{}", first.to_ascii_uppercase(), chars.as_str()),
                None => String::new(),
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn goal_kind_label(kind: GoalKind) -> &'static str {
    match kind {
        GoalKind::Red => "Red goal",
        GoalKind::Blue => "Blue goal",
        GoalKind::Neutral => "Neutral goal",
        GoalKind::Midfield => "Midfield goal",
    }
}

fn toggle_state_label(state: ToggleState) -> &'static str {
    match state {
        ToggleState::Neutral => "Neutral",
        ToggleState::Red => "Red",
        ToggleState::Blue => "Blue",
    }
}

fn toggle_state_color(state: ToggleState, p: Palette) -> Rgba {
    match state {
        ToggleState::Neutral => p.yellow,
        ToggleState::Red => p.red,
        ToggleState::Blue => p.blue,
    }
}

impl Hub {
    pub(crate) fn apply_field_action_outcome(&mut self, outcome: FieldActionOutcome) {
        match outcome {
            FieldActionOutcome::Selected { label, .. } => self.model.notify(label),
            FieldActionOutcome::Command { feedback, .. } => self.model.notify(feedback),
            FieldActionOutcome::Blocked(reason) => self.model.fail(reason),
        }
    }

    pub(crate) fn select_sim_field_target(
        &mut self,
        id: u64,
        target: FieldPickTarget,
        open_popover: bool,
        cx: &mut Context<Self>,
    ) {
        if let FieldPickTarget::Loader(lid) = target {
            if let Some(end) = target.loader_end() {
                if let Some(tab) = self.model.field.tab_mut(id) {
                    if let Source::Simulation(sim) = &mut tab.source {
                        if sim.running() && tab.replay.follow_live {
                            let details = sim.latest_override_details();
                            let status = details.as_ref().and_then(|d| d.loaders.as_ref());
                            if FieldPickTarget::Loader(lid).is_controllable_loader(status) {
                                sim.select_override_loader(end);
                            }
                        }
                    }
                }
            }
        }
        if let Some(pane) = self.views.get_mut(&id) {
            pane.sim_selected = Some(target);
            pane.sim_popover_open = open_popover;
            pane.dirty = true;
        }
        cx.notify();
    }

    pub(crate) fn run_sim_field_action(
        &mut self,
        id: u64,
        action: impl FnOnce(&mut crate::sim::Sim) -> FieldActionOutcome,
        cx: &mut Context<Self>,
    ) {
        let outcome = self.model.field.tab_mut(id).and_then(|tab| {
            let Source::Simulation(sim) = &mut tab.source else {
                return None;
            };
            (sim.running() && tab.replay.follow_live).then(|| action(sim))
        });
        if let Some(outcome) = outcome {
            self.apply_field_action_outcome(outcome);
            if let Some(pane) = self.views.get_mut(&id) {
                pane.dirty = true;
            }
            cx.notify();
        }
    }
}
