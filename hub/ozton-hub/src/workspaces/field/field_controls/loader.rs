mod plan;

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

    if status.is_none_or(|s| s.controls_for(loader_id).is_err()) {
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
                    .component_sized(("switch-own-loader", id), ButtonSize::Sm, true, p)
                    .label(format!("Control {own_name}"))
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
            let request = c.lift(end, lift).ok();
            segment(
                ("field-lift", id * 8 + i as u64),
                active_lift == lift,
                request.is_some(),
            )
            .flex_1()
            .child(label)
            .tooltip(crate::ui::shortcut_hint(tip, keybindings.display_for(kbd)))
            .when_some(request, |el, plan| {
                el.on_click(cx.listener(move |hub, _, window, cx| {
                    cx.stop_propagation();
                    hub.dispatch(
                        Command::SimField(id, SimFieldCommand::SendPlan(loader_id, Some(plan))),
                        window,
                        cx,
                    );
                }))
            })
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
            segment(("field-station", id * 4 + i as u64), end == station, true)
                .flex_1()
                .min_h(ui_px(22.))
                .text_size(ui_px(11.5))
                .child(label)
                .tooltip(crate::ui::shortcut_hint(tip, keybindings.display_for(kbd)))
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
        .child(lift_bar)
        .child(
            div()
                .text_size(ui_px(11.))
                .text_color(p.muted)
                .child("Ctrl+drag any movable body."),
        );

    if let Ok(cancel) = c.cancel(end) {
        content = content.child(
            Button::Destructive
                .component_sized(("field-cancel-pending", id), ButtonSize::Sm, true, p)
                .label(format!("Cancel {pending} pending"))
                .tooltip(crate::ui::shortcut_hint(
                    "Cancel pending drops",
                    keybindings.display_for(ShortcutAction::CancelLoaderDrop),
                ))
                .w_full()
                .on_click(cx.listener(move |hub, _, window, cx| {
                    cx.stop_propagation();
                    hub.dispatch(
                        Command::SimField(id, SimFieldCommand::SendPlan(loader_id, Some(cancel))),
                        window,
                        cx,
                    );
                })),
        );
        return content;
    }

    content.child(plan::editor(
        id,
        loader_id,
        end,
        plan,
        c,
        keybindings,
        p,
        cx,
    ))
}
