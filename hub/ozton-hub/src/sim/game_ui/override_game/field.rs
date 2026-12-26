//! Invisible hit regions project through the same camera as the rendered field.
use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;
use ozton_sim_core::games::override_game::{
    loaders::{Loader, Status},
    wire::{Details, ToggleState},
    Goal, GoalKind, LoaderId, OverrideField, ToggleId,
};

use crate::{
    render3d::{Camera, Camera3D, Mat4, Projection, Vec3},
    scene::ground,
    theme::ui_px,
    workspaces::robot::project_point,
    Form,
};

mod station;

const GOAL_SIZE: f32 = 0.10;

#[derive(Clone, Copy)]
struct Field(Mat4);

fn camera(half: [f64; 2]) -> Camera3D {
    // Include the perimeter and room to select the two edge stations.
    let span = 2. * half[0].max(half[1]) as f32 / (1. - station::TARGET);
    Camera3D {
        position: Vec3::Y * 5.,
        target: Vec3::ZERO,
        up: -Vec3::Z,
        projection: Projection::Orthographics,
        fovy: span,
        aspect: Some(1.),
        ..Default::default()
    }
}

impl Field {
    fn project(self, [x, y]: [f64; 2]) -> [f32; 2] {
        let bounds = emath::Rect::from_min_size(emath::Pos2::ZERO, emath::vec2(1., 1.));
        let (at, _) = project_point(self.0, bounds, ground(x as f32, y as f32, 0.))
            .expect("ground plane is inside orthographic clip range");
        [at.x, at.y]
    }
}

fn marker([x, y]: [f32; 2], w: f32, h: f32) -> Div {
    div()
        .absolute()
        .left(relative(x - w / 2.))
        .top(relative(y - h / 2.))
        .w(relative(w))
        .h(relative(h))
}

pub(super) fn map(
    ui: &mut Form,
    details: &Details,
    status: &Status,
    selected: &mut Loader,
    half: [f64; 2],
) {
    let camera = camera(half);
    let Some(image) = ui.game_view(camera) else {
        if status.controls.is_some() {
            ui.segmented(|ui| {
                ui.seg(selected, Loader::North, "North");
                ui.seg(selected, Loader::South, "South");
            });
        }
        return;
    };
    let field = Field(camera.matrix());
    ui.container(div().flex().flex_none().w_full().justify_center(), |ui| {
        ui.container(
            div()
                .relative()
                .w_full()
                .max_w(ui_px(264.))
                .aspect_square()
                .child(image),
            |ui| {
                for &goal in OverrideField::MATCH_PORTABLE.goals() {
                    ui.push(housing(field, goal, details));
                }
                for id in ToggleId::ALL {
                    let state = details.toggle_states.get(id.quadrant()).copied();
                    ui.push(toggle(field, id, state));
                }
                for id in LoaderId::ALL {
                    station::show(ui, field, id, status, selected);
                }
            },
        );
    });
}

fn housing(field: Field, goal: Goal, details: &Details) -> impl IntoElement {
    let name = match goal.kind {
        GoalKind::Red => "red",
        GoalKind::Blue => "blue",
        GoalKind::Neutral => "neutral",
        GoalKind::Midfield => "midfield",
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
}

fn toggle(field: Field, id: ToggleId, state: Option<ToggleState>) -> impl IntoElement {
    let name = match state {
        Some(ToggleState::Red) => "red",
        Some(ToggleState::Blue) => "blue",
        Some(ToggleState::Neutral) => "neutral",
        None => "unavailable",
    };
    let label = format!("{id:?} toggle · {name}");
    marker(field.project(id.position().to_array()), 0.12, 0.12)
        .id(id.as_str())
        .role(Role::Image)
        .aria_label(label.clone())
        .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
}
#[cfg(test)]
mod tests {
    use ozton_sim_core::games::ProjectGame;

    use super::{camera, station, Camera, Field, LoaderId, OverrideField, GOAL_SIZE};

    #[test]
    fn loader_targets_fit_the_field_and_clear_all_goals() {
        let game = ProjectGame::find("override").unwrap();
        let field = Field(camera(game.half_extents_m()).matrix());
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
