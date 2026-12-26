use super::*;
use crate::shell::commands::{Command, SimFieldCommand};

pub(super) fn goal_card(
    id: u64,
    goal: Goal,
    details: Option<&Details>,
    p: Palette,
    cx: &Context<Hub>,
) -> Div {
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

pub(super) fn toggle_card(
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
) -> gpui_component::button::Button {
    let nearest = nearest_alliance_loader(point_xy, controls.west);
    let end = FieldPickTarget::Loader(nearest)
        .loader_end()
        .unwrap_or(Loader::North);
    let label = format!("Control {}", station_name(end, controls.west));
    Button::Secondary
        .component_sized(("field-jump-loader", id), ButtonSize::Sm, true, p)
        .w_full()
        .gap_1p5()
        .child(icon_sized("sliders", p.muted, 13.))
        .child(label)
        .on_click(cx.listener(move |hub, _, window, cx| {
            cx.stop_propagation();
            hub.dispatch(
                Command::SimField(
                    id,
                    SimFieldCommand::Select(FieldPickTarget::Loader(nearest), true),
                ),
                window,
                cx,
            );
        }))
}
