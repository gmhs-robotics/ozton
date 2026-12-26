use super::*;
use crate::shell::commands::{Command, SimFieldCommand};

pub(super) fn loader_popover(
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
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        cx.stop_propagation();
                        hub.dispatch(
                            Command::SimField(
                                id,
                                SimFieldCommand::Select(FieldPickTarget::Loader(own_loader), true),
                            ),
                            window,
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
            .on_click(cx.listener(move |hub, _, window, cx| {
                cx.stop_propagation();
                hub.dispatch(
                    Command::SimField(id, SimFieldCommand::SetLift(end, lift)),
                    window,
                    cx,
                );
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
            .on_click(cx.listener(move |hub, _, window, cx| {
                cx.stop_propagation();
                hub.dispatch(
                    Command::SimField(
                        id,
                        SimFieldCommand::Select(FieldPickTarget::Loader(target_lid), true),
                    ),
                    window,
                    cx,
                );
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
                .on_click(cx.listener(move |hub, _, window, cx| {
                    cx.stop_propagation();
                    hub.dispatch(
                        Command::SimField(id, SimFieldCommand::CancelPending(end)),
                        window,
                        cx,
                    );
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
                    el.on_click(cx.listener(move |hub, _, window, cx| {
                        cx.stop_propagation();
                        hub.dispatch(
                            Command::SimField(
                                id,
                                SimFieldCommand::QuickDrop(end, Some(pin), false),
                            ),
                            window,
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
                el.on_click(cx.listener(move |hub, _, window, cx| {
                    cx.stop_propagation();
                    hub.dispatch(
                        Command::SimField(id, SimFieldCommand::QuickDrop(end, None, true)),
                        window,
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
                el.on_click(cx.listener(move |hub, _, window, cx| {
                    cx.stop_propagation();
                    hub.dispatch(
                        Command::SimField(id, SimFieldCommand::Drop(end)),
                        window,
                        cx,
                    );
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
