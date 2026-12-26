//! Live game controls, 3D hover tags, and anchored quick-control popovers for the Field viewport.
use gpui::{prelude::*, *};
use ozton_sim_core::games::override_game::{
    controls::drop_blocker,
    loaders::{Controls, DropPlan, Entry, Lift, Loader, Pin, Status},
    wire::{Details, ToggleState},
    Goal, GoalKind, LoaderId, ToggleId,
};

use super::{viewport, Source};
use crate::{
    app::keybindings::{Keybindings, ShortcutAction},
    scene::{
        self,
        field_picking::{loader_live_height, nearest_alliance_loader, FieldPickTarget},
    },
    shell::Hub,
    sim::field_actions::{
        loader_id_for, parse_override_details, plan_summary, station_name, FieldActionOutcome,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon_sized, segment, segments, tooltip, tooltip_with_kbd, Button, ButtonSize},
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
        let tip = if loader_id.is_some() {
            "Click for loader controls · Shift+Click to toggle lift".to_owned()
        } else {
            control.hint.clone()
        };
        let variant = if is_selected {
            Button::Selected
        } else {
            Button::Secondary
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
                variant
                    .render((key, id), true, p)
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
                                let end = FieldPickTarget::Loader(lid)
                                    .loader_end()
                                    .unwrap_or(Loader::North);
                                let instant_toggle = e.modifiers.shift || e.click_count >= 2;
                                if instant_toggle {
                                    hub.run_sim_field_action(
                                        id,
                                        move |sim| sim.toggle_override_loader(end),
                                        cx,
                                    );
                                    if let Some(pane) = hub.views.get_mut(&id) {
                                        pane.sim_selected = Some(FieldPickTarget::Loader(lid));
                                        pane.dirty = true;
                                    }
                                } else {
                                    hub.select_sim_field_target(
                                        id,
                                        FieldPickTarget::Loader(lid),
                                        true,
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
        FieldPickTarget::Loader(_) if target.is_controllable_loader(status) => 176. * scale,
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

fn close_button(id: u64, p: Palette, cx: &Context<Hub>) -> Stateful<Div> {
    Button::Quiet
        .builder(("field-popover-close", id), p)
        .size(ButtonSize::IconSm)
        .left_icon("close")
        .aria_label("Close field control popover")
        .tooltip_with_kbd("Close", "Esc")
        .into_div()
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

fn loader_popover(
    id: u64,
    loader_id: LoaderId,
    status: Option<&Status>,
    plan: DropPlan,
    keybindings: &Keybindings,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
    let west = loader_id.center_m()[0] < 0.0;
    let end = FieldPickTarget::Loader(loader_id)
        .loader_end()
        .unwrap_or(Loader::North);
    let team_color = if west { p.red } else { p.blue };
    let height_mm = loader_live_height(loader_id, status) * 1000.0;
    let title = station_name(end, west);

    let header = div()
        .flex()
        .items_center()
        .justify_between()
        .gap_1p5()
        .child(
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .min_w_0()
                .child(div().size(ui_px(8.)).rounded_full().bg(team_color))
                .child(
                    div()
                        .text_size(ui_px(12.5))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .truncate()
                        .child(title),
                )
                .child(
                    div()
                        .font_family(mono_font())
                        .text_size(ui_px(11.5))
                        .text_color(p.muted)
                        .child(format!("{height_mm:.0} mm")),
                ),
        )
        .child(close_button(id, p, cx));

    let Some(c) = status.and_then(|s| s.controls.as_ref()) else {
        return div().flex().flex_col().gap_1p5().child(header).child(
            div()
                .text_size(ui_px(11.5))
                .text_color(p.muted)
                .child("Match loading is closed this period."),
        );
    };

    if c.west != west {
        let own_loader = loader_id_for(end, c.west);
        let own_name = station_name(end, c.west);
        return div()
            .flex()
            .flex_col()
            .gap_2()
            .child(header)
            .child(
                div()
                    .text_size(ui_px(11.5))
                    .text_color(p.muted)
                    .child("Opponent station · read-only"),
            )
            .child(
                Button::Secondary
                    .builder(("switch-own-loader", id), p)
                    .size(ButtonSize::Sm)
                    .label(format!("Control {own_name}"))
                    .into_div()
                    .w_full()
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        cx.stop_propagation();
                        hub.select_sim_field_target(
                            id,
                            FieldPickTarget::Loader(own_loader),
                            true,
                            cx,
                        );
                    })),
            );
    }

    let idx = end as usize;
    let active_lift = c.lifts[idx];
    let pending = c.pending[idx];

    // Lift mode SegmentedControl (Up / Down / Auto) + North/South quick switch
    let lift_bar = segments(p).w_full().children(
        [
            (
                Lift::Up,
                "Up",
                "Raise loader",
                ShortcutAction::ToggleLoaderLift,
            ),
            (
                Lift::Down,
                "Down",
                "Lower loader",
                ShortcutAction::ToggleLoaderLift,
            ),
            (
                Lift::Auto,
                "Auto",
                "Restore automatic lift",
                ShortcutAction::AutoLoaderLift,
            ),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, (lift, label, tip, kbd))| {
            segment(
                ("field-lift", id * 8 + i as u64),
                active_lift == lift,
                true,
                p,
            )
            .flex_1()
            .child(label)
            .tooltip(tooltip_with_kbd(tip, keybindings.display_for(kbd), p))
            .on_click(cx.listener(move |hub, _, _, cx| {
                cx.stop_propagation();
                hub.run_sim_field_action(id, move |sim| sim.send_override_lift(end, lift), cx);
            }))
        }),
    );

    let station_switch = segments(p).w_full().children(
        [
            (
                Loader::North,
                "North",
                "Select North loader",
                ShortcutAction::SelectNorthLoader,
            ),
            (
                Loader::South,
                "South",
                "Select South loader",
                ShortcutAction::SelectSouthLoader,
            ),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, (station, label, tip, kbd))| {
            let target_lid = loader_id_for(station, c.west);
            segment(
                ("field-station", id * 4 + i as u64),
                end == station,
                true,
                p,
            )
            .flex_1()
            .min_h(ui_px(22.))
            .text_size(ui_px(11.5))
            .child(label)
            .tooltip(tooltip_with_kbd(tip, keybindings.display_for(kbd), p))
            .on_click(cx.listener(move |hub, _, _, cx| {
                cx.stop_propagation();
                hub.select_sim_field_target(id, FieldPickTarget::Loader(target_lid), true, cx);
            }))
        }),
    );

    let mut content = div()
        .flex()
        .flex_col()
        .gap_2()
        .child(header)
        .child(station_switch)
        .child(lift_bar);

    if pending > 0 {
        content = content.child(
            Button::Destructive
                .builder(("field-cancel-pending", id), p)
                .size(ButtonSize::Sm)
                .label(format!("Cancel {pending} pending"))
                .tooltip_with_kbd(
                    "Cancel pending drops",
                    keybindings.display_for(ShortcutAction::CancelLoaderDrop),
                )
                .into_div()
                .w_full()
                .on_click(cx.listener(move |hub, _, _, cx| {
                    cx.stop_propagation();
                    hub.run_sim_field_action(id, move |sim| sim.cancel_override_pending(end), cx);
                })),
        );
        return content;
    }

    let side_blocked = plan.entry == Entry::Back && active_lift == Lift::Down;
    // Quick-drop stock row: pins + cup
    let mut stock_row = div().flex().flex_wrap().gap_1();
    for (idx_pin, &(pin, count)) in c.pins.iter().enumerate() {
        let enabled = count > 0 && !side_blocked;
        let pin_color = match pin {
            Pin::Red => p.red,
            Pin::Blue => p.blue,
            Pin::Yellow => p.yellow,
        };
        let pin_label = match pin {
            Pin::Red => "Red",
            Pin::Blue => "Blue",
            Pin::Yellow => "Yellow",
        };
        let tip = if side_blocked {
            "Select Auto or Up for side loading".to_owned()
        } else if count == 0 {
            format!("No {pin_label} pins left")
        } else {
            format!("Drop 1 {pin_label} pin ({count} remaining)")
        };
        stock_row = stock_row.child(
            Button::Secondary
                .render_sized(
                    ("field-drop-pin", id * 8 + idx_pin as u64),
                    ButtonSize::Xs,
                    enabled,
                    p,
                )
                .flex_1()
                .min_w(ui_px(52.))
                .gap_1()
                .child(div().size(ui_px(7.)).rounded_full().bg(pin_color))
                .child(pin_label)
                .child(
                    div()
                        .font_family(mono_font())
                        .text_color(if enabled { p.muted } else { p.dim })
                        .child(count.to_string()),
                )
                .tooltip(tooltip(tip))
                .when(enabled, |el| {
                    el.on_click(cx.listener(move |hub, _, _, cx| {
                        cx.stop_propagation();
                        hub.run_sim_field_action(
                            id,
                            move |sim| sim.quick_drop_override(end, Some(pin), false),
                            cx,
                        );
                    }))
                }),
        );
    }

    let cup_enabled = c.cups > 0 && !side_blocked;
    let cup_tip = if side_blocked {
        "Select Auto or Up for side loading".to_owned()
    } else if c.cups == 0 {
        "No cups left".to_owned()
    } else {
        format!("Drop 1 cup ({} remaining)", c.cups)
    };
    stock_row = stock_row.child(
        Button::Secondary
            .render_sized(("field-drop-cup", id), ButtonSize::Xs, cup_enabled, p)
            .flex_1()
            .min_w(ui_px(52.))
            .gap_1()
            .child(
                div()
                    .size(ui_px(7.))
                    .rounded_sm()
                    .border_1()
                    .border_color(p.outline)
                    .bg(p.bg),
            )
            .child("Cup")
            .child(
                div()
                    .font_family(mono_font())
                    .text_color(if cup_enabled { p.muted } else { p.dim })
                    .child(c.cups.to_string()),
            )
            .tooltip(tooltip(cup_tip))
            .when(cup_enabled, |el| {
                el.on_click(cx.listener(move |hub, _, _, cx| {
                    cx.stop_propagation();
                    hub.run_sim_field_action(
                        id,
                        move |sim| sim.quick_drop_override(end, None, true),
                        cx,
                    );
                }))
            }),
    );

    let mut plan_for_end = plan;
    plan_for_end.loader = end;
    let blocker = drop_blocker(&plan_for_end, c);
    let drop_enabled = blocker.is_none();
    let drop_label = if plan_for_end.pin.is_some() || plan_for_end.cup {
        format!(
            "Drop {} × {}",
            plan_summary(&plan_for_end),
            plan_for_end.quantity
        )
    } else {
        "Drop Current Plan".into()
    };

    content = content.child(stock_row).child(
        Button::Primary
            .builder(("field-drop-plan", id), p)
            .size(ButtonSize::Sm)
            .enabled(drop_enabled)
            .label(drop_label)
            .tooltip_with_kbd(
                "Drop current load plan",
                keybindings.display_for(ShortcutAction::DropLoaderPlan),
            )
            .into_div()
            .w_full()
            .when(drop_enabled, |el| {
                el.on_click(cx.listener(move |hub, _, _, cx| {
                    cx.stop_propagation();
                    hub.run_sim_field_action(id, move |sim| sim.drop_override_plan(Some(end)), cx);
                }))
            }),
    );

    if let Some(reason) = blocker {
        content = content.child(
            div()
                .text_size(ui_px(11.))
                .text_color(p.muted)
                .child(reason),
        );
    }

    content
}

fn goal_card(id: u64, goal: Goal, details: Option<&Details>, p: Palette, cx: &Context<Hub>) -> Div {
    let kind_color = match goal.kind {
        GoalKind::Red => p.red,
        GoalKind::Blue => p.blue,
        GoalKind::Neutral => p.yellow,
        GoalKind::Midfield => p.accent,
    };
    let height_mm = goal.kind.height().value * 1000.0;

    let header = div()
        .flex()
        .items_center()
        .justify_between()
        .gap_1p5()
        .child(
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .min_w_0()
                .child(div().size(ui_px(8.)).rounded_full().bg(kind_color))
                .child(
                    div()
                        .text_size(ui_px(12.5))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .truncate()
                        .child(format_goal_name(goal)),
                ),
        )
        .child(close_button(id, p, cx));

    let mut rows = div()
        .flex()
        .flex_col()
        .gap_1()
        .child(info_row("Type", goal_kind_label(goal.kind), None, p))
        .child(info_row("Height", format!("{height_mm:.0} mm"), None, p));

    if let Some(details) = details {
        if let Some(quadrant) = goal.id.quadrant() {
            let state = details
                .toggle_states
                .get(quadrant)
                .copied()
                .unwrap_or_default();
            rows = rows.child(info_row(
                "Quadrant toggle",
                toggle_state_label(state),
                Some(toggle_state_color(state, p)),
                p,
            ));
        } else {
            rows = rows.child(info_row(
                "Midfield robots",
                format!(
                    "R {} · B {}",
                    details.red_midfield_robots, details.blue_midfield_robots
                ),
                None,
                p,
            ));
        }
        rows = rows.child(info_row(
            "Field placed",
            format!(
                "{} pins · {} cups",
                details.placed_pins, details.placed_cups
            ),
            None,
            p,
        ));
    }

    let mut card = div().flex().flex_col().gap_2().child(header).child(rows);
    if let Some(c) = details
        .and_then(|d| d.loaders.as_ref())
        .and_then(|s| s.controls.as_ref())
    {
        card = card.child(nearby_loader_button(id, goal.center.to_array(), c, p, cx));
    }
    card
}

fn toggle_card(
    id: u64,
    toggle_id: ToggleId,
    details: Option<&Details>,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
    let state = details
        .and_then(|d| d.toggle_states.get(toggle_id.quadrant()).copied())
        .unwrap_or_default();
    let state_color = toggle_state_color(state, p);

    let header = div()
        .flex()
        .items_center()
        .justify_between()
        .gap_1p5()
        .child(
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .min_w_0()
                .child(div().size(ui_px(8.)).rounded_full().bg(state_color))
                .child(
                    div()
                        .text_size(ui_px(12.5))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child(format!("{toggle_id:?} Toggle")),
                ),
        )
        .child(close_button(id, p, cx));

    let mut rows = div()
        .flex()
        .flex_col()
        .gap_1()
        .child(info_row(
            "State",
            toggle_state_label(state),
            Some(state_color),
            p,
        ))
        .child(info_row(
            "Quadrant",
            format_quadrant_name(toggle_id.quadrant()),
            None,
            p,
        ));

    if let Some(details) = details {
        if let Some(angle) = details.toggle_angles_rad.get(toggle_id.quadrant()) {
            rows = rows.child(info_row(
                "Angle",
                format!("{:+.0}°", angle.to_degrees()),
                None,
                p,
            ));
        }
        rows = rows.child(info_row(
            "Midfield robots",
            format!(
                "R {} · B {}",
                details.red_midfield_robots, details.blue_midfield_robots
            ),
            None,
            p,
        ));
    }

    let mut card = div().flex().flex_col().gap_2().child(header).child(rows);
    if let Some(c) = details
        .and_then(|d| d.loaders.as_ref())
        .and_then(|s| s.controls.as_ref())
    {
        card = card.child(nearby_loader_button(
            id,
            toggle_id.position().to_array(),
            c,
            p,
            cx,
        ));
    }
    card
}

fn nearby_loader_button(
    id: u64,
    point_xy: [f64; 2],
    controls: &Controls,
    p: Palette,
    cx: &Context<Hub>,
) -> Stateful<Div> {
    let nearest = nearest_alliance_loader(point_xy, controls.west);
    let end = FieldPickTarget::Loader(nearest)
        .loader_end()
        .unwrap_or(Loader::North);
    let label = format!("Control {}", station_name(end, controls.west));
    Button::Secondary
        .render_sized(("field-jump-loader", id), ButtonSize::Sm, true, p)
        .w_full()
        .gap_1p5()
        .child(icon_sized("sliders", p.muted, 13.))
        .child(label)
        .on_click(cx.listener(move |hub, _, _, cx| {
            cx.stop_propagation();
            hub.select_sim_field_target(id, FieldPickTarget::Loader(nearest), true, cx);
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
