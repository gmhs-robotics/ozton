//! North-up projection shared by all markers and hit targets.
use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;
use ozton_sim_core::games::override_game::{
    loaders::{Loader, Status},
    wire::{Details, ToggleState},
    Goal, GoalKind, LoaderId, OverrideField, ToggleId, MIDFIELD_TAPE_POLYGON,
};

use crate::{
    theme::{ui_px, Palette},
    Form,
};

mod station;

const GOAL_SIZE: f32 = 0.10;
const INSET: f32 = 0.10;
const SPAN: f32 = 1. - 2. * INSET;

#[derive(Clone, Copy)]
struct Field([f64; 2]);

impl Field {
    fn project(self, [x, y]: [f64; 2]) -> [f32; 2] {
        let [w, h] = self.0;
        [
            0.5 + (x / w) as f32 * SPAN / 2.,
            0.5 - (y / h) as f32 * SPAN / 2.,
        ]
    }

    fn floor(self, p: Palette) -> Div {
        let tape = MIDFIELD_TAPE_POLYGON.map(|pt| self.project(pt));
        div()
            .relative()
            .w_full()
            .max_w(ui_px(264.))
            .aspect_square()
            .child(
                div()
                    .absolute()
                    .inset(relative(INSET))
                    .bg(p.bg)
                    .border_1()
                    .border_color(p.outline),
            )
            .child(
                canvas(
                    |_, _, _| (),
                    move |bounds, _, window, _| {
                        let mut path = PathBuilder::stroke(px(1.5));
                        let at = |[x, y]: [f32; 2]| {
                            point(
                                bounds.left() + bounds.size.width * x,
                                bounds.top() + bounds.size.height * y,
                            )
                        };
                        path.move_to(at(tape[0]));
                        for pt in &tape[1..] {
                            path.line_to(at(*pt));
                        }
                        path.close();
                        if let Ok(line) = path.build() {
                            window.paint_path(line, p.outline);
                        }
                    },
                )
                .absolute()
                .size_full(),
            )
    }
}

fn marker([x, y]: [f32; 2], w: f32, h: f32) -> Div {
    div()
        .absolute()
        .left(relative(x - w / 2.))
        .top(relative(y - h / 2.))
        .w(relative(w))
        .h(relative(h))
        .flex()
        .items_center()
        .justify_center()
}

pub(super) fn map(
    ui: &mut Form,
    details: &Details,
    status: &Status,
    selected: &mut Loader,
    half: [f64; 2],
) {
    let p = ui.p;
    let field = Field(half);
    ui.container(div().flex().flex_none().w_full().justify_center(), |ui| {
        ui.container(field.floor(p), |ui| {
            for &goal in OverrideField::MATCH_PORTABLE.goals() {
                ui.push(housing(field, goal, details, p));
            }
            for id in ToggleId::ALL {
                let state = details.toggle_states.get(id.quadrant()).copied();
                ui.push(toggle(field, id, state, p));
            }
            for id in LoaderId::ALL {
                station::show(ui, field, id, status, selected);
            }
        });
    });
}

fn housing(field: Field, goal: Goal, details: &Details, p: Palette) -> impl IntoElement {
    let (name, ink) = match goal.kind {
        GoalKind::Red => ("red", p.red),
        GoalKind::Blue => ("blue", p.blue),
        GoalKind::Neutral => ("neutral", p.outline),
        GoalKind::Midfield => ("midfield", p.text),
    };
    let id = goal.id.as_str();
    let height = goal.kind.height().value * 1000.;
    let label = match goal.id.quadrant() {
        Some(q) => {
            let mut label = format!("{} · {name} goal · {height:.0} mm", id.replace('_', " "));
            if let Some(state) = details.toggle_states.get(q) {
                label.push_str(&format!(" · {state:?} toggle"));
            }
            label
        }
        None => format!(
            "Midfield goal · {height:.0} mm · Robots R {} / B {}",
            details.red_midfield_robots, details.blue_midfield_robots
        ),
    };
    marker(field.project(goal.center.to_array()), GOAL_SIZE, GOAL_SIZE)
        .id(id)
        .role(Role::Image)
        .aria_label(label.clone())
        .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
        .rounded(ui_px(6.))
        .bg(ink)
        .child(div().size(relative(0.56)).rounded_full().bg(p.deep))
}

fn toggle(field: Field, id: ToggleId, state: Option<ToggleState>, p: Palette) -> impl IntoElement {
    let (ink, text, name) = match state {
        Some(ToggleState::Red) => (p.red, "R", "red"),
        Some(ToggleState::Blue) => (p.blue, "B", "blue"),
        Some(ToggleState::Neutral) => (p.yellow, "–", "neutral"),
        None => (p.outline, "?", "unavailable"),
    };
    let label = format!("{id:?} toggle · {name}");
    let (w, h) = if matches!(id, ToggleId::North | ToggleId::South) {
        (0.20, 0.11)
    } else {
        (0.11, 0.20)
    };
    marker(field.project(id.position().to_array()), w, h)
        .id(id.as_str())
        .role(Role::Image)
        .aria_label(label.clone())
        .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
        .rounded_sm()
        .border_2()
        .border_color(ink)
        .bg(p.panel)
        .text_size(ui_px(12.))
        .line_height(ui_px(14.))
        .font_weight(FontWeight::SEMIBOLD)
        .text_color(p.text)
        .child(text)
}

#[cfg(test)]
mod tests {
    use ozton_sim_core::games::ProjectGame;

    use super::{station, Field, LoaderId, OverrideField, GOAL_SIZE};

    #[test]
    fn loader_targets_fit_the_field_and_clear_all_goals() {
        let game = ProjectGame::find("override").unwrap();
        let field = Field(game.half_extents_m());
        for id in LoaderId::ALL {
            let [x, y] = field.project(id.center_m());
            let r = station::TARGET / 2.;
            assert!((r..=1. - r).contains(&x) && (r..=1. - r).contains(&y));
            assert_eq!(
                x < 0.5,
                matches!(id, LoaderId::WestNorth | LoaderId::WestSouth)
            );
            assert_eq!(
                y < 0.5,
                matches!(id, LoaderId::WestNorth | LoaderId::EastNorth)
            );
            for goal in OverrideField::MATCH_PORTABLE.goals() {
                let [gx, gy] = field.project(goal.center.to_array());
                assert!((x - gx).abs().max((y - gy).abs()) > r + GOAL_SIZE / 2.);
            }
        }
    }
}
