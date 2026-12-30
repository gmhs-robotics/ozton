use super::*;
use crate::sim::field_actions::LoadEdit;

#[allow(clippy::too_many_arguments)]
pub(super) fn editor(
    id: u64,
    station: LoaderId,
    end: Loader,
    mut plan: DropPlan,
    controls: &Controls,
    keybindings: &Keybindings,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
    plan.loader = end;
    let mut stock = div().flex().flex_wrap().gap_1();
    for (index, &(pin, count)) in controls.pins.iter().enumerate() {
        let (label, color) = match pin {
            Pin::Red => ("Red", p.red),
            Pin::Blue => ("Blue", p.blue),
            Pin::Yellow => ("Yellow", p.yellow),
        };
        stock = stock.child(
            edit_button(
                ("field-load-pin", id * 8 + index as u64),
                plan.pin == Some(pin),
                LoadEdit::Pin(pin),
                id,
                station,
                p,
                cx,
            )
            .flex_1()
            .gap_1()
            .child(div().size(ui_px(7.)).rounded_full().bg(color))
            .child(label)
            .child(div().font_family(mono_font()).child(count.to_string()))
            .accessibility_label(format!("{label} pin, {count} remaining")),
        );
    }
    stock = stock.child(
        edit_button(
            ("field-load-cup", id),
            plan.cup,
            LoadEdit::Cup,
            id,
            station,
            p,
            cx,
        )
        .flex_1()
        .gap_1()
        .child("Cup")
        .child(
            div()
                .font_family(mono_font())
                .child(controls.cups.to_string()),
        )
        .accessibility_label(format!("Cup, {} remaining", controls.cups)),
    );

    let mut options = div().flex().flex_wrap().gap_1();
    if let Some(pin) = plan.pin.filter(|pin| *pin != Pin::Yellow) {
        options = options.child(
            edit_button(
                ("field-load-color", id),
                plan.color_up,
                LoadEdit::ColorUp,
                id,
                station,
                p,
                cx,
            )
            .label(format!("{pin:?} end up")),
        );
    }
    if plan.cup {
        options = options.child(
            edit_button(
                ("field-load-gray", id),
                plan.gray_up,
                LoadEdit::GrayUp,
                id,
                station,
                p,
                cx,
            )
            .label("Gray end up"),
        );
    }

    let request = controls.evaluate(plan);
    let blocker = request.as_ref().err().map(ToString::to_string);
    let request = request.ok();
    let enabled = blocker.is_none();
    let label = if plan.pin.is_some() || plan.cup {
        format!("Drop {} × {}", plan_summary(&plan), plan.quantity)
    } else {
        "Drop".into()
    };

    div()
        .flex()
        .flex_col()
        .gap_2()
        .child(stock)
        .when(plan.pin.is_some() && plan.cup, |el| {
            el.child(
                div()
                    .text_size(ui_px(11.))
                    .text_color(p.muted)
                    .child("Drop order · first → last"),
            )
            .child(
                div().flex().gap_1().children(
                    [(true, "Pin → Cup"), (false, "Cup → Pin")]
                        .into_iter()
                        .enumerate()
                        .map(|(index, (pin_first, label))| {
                            edit_button(
                                ("field-load-order", id * 2 + index as u64),
                                plan.pin_below == pin_first,
                                LoadEdit::PinFirst(pin_first),
                                id,
                                station,
                                p,
                                cx,
                            )
                            .flex_1()
                            .label(label)
                        }),
                ),
            )
        })
        .when(
            plan.pin.is_some_and(|pin| pin != Pin::Yellow) || plan.cup,
            |el| el.child(options),
        )
        .child(
            Button::Primary
                .component_sized(("field-drop-plan", id), ButtonSize::Sm, enabled, p)
                .label(label)
                .tooltip(crate::ui::shortcut_hint(
                    "Drop the selected pieces",
                    keybindings.display_for(ShortcutAction::DropLoaderPlan),
                ))
                .w_full()
                .when(enabled, |el| {
                    el.on_click(cx.listener(move |hub, _, window, cx| {
                        cx.stop_propagation();
                        hub.dispatch(
                            Command::SimField(id, SimFieldCommand::SendPlan(station, request)),
                            window,
                            cx,
                        );
                    }))
                }),
        )
        .when_some(blocker, |el, reason| {
            el.child(
                div()
                    .text_size(ui_px(11.))
                    .text_color(p.muted)
                    .child(reason),
            )
        })
}

fn edit_button(
    element_id: impl Into<ElementId>,
    selected: bool,
    edit: LoadEdit,
    id: u64,
    station: LoaderId,
    p: Palette,
    cx: &Context<Hub>,
) -> gpui_component::button::Button {
    let kind = if selected {
        Button::Selected
    } else {
        Button::Secondary
    };
    kind.component_sized(element_id, ButtonSize::Xs, true, p)
        .toggled(selected)
        .on_click(cx.listener(move |hub, _, window, cx| {
            cx.stop_propagation();
            hub.dispatch(
                Command::SimField(id, SimFieldCommand::EditLoad(station, edit)),
                window,
                cx,
            );
        }))
}
