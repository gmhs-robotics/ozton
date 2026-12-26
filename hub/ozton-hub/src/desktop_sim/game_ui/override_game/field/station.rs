use ozton_sim_core::games::override_game::controls::LOADER_STROKE_M;

use super::*;
use crate::desktop_shell::controls::{toggled, Button};

pub(super) const TARGET: f32 = 0.20;

pub(super) fn show(
    ui: &mut Form,
    field: Field,
    id: LoaderId,
    status: &Status,
    selected: &mut Loader,
) {
    let p = ui.p;
    let [x, y] = id.center_m();
    let west = x < 0.;
    let north = y > 0.;
    let loader = if north { Loader::North } else { Loader::South };
    let team = if west { "Red" } else { "Blue" };
    let ink = if west { p.red } else { p.blue };
    let height = status.height(!west, north).max(0.);
    let travel = (height / LOADER_STROKE_M).clamp(0., 1.) as f32;
    let label = format!("{team} {loader:?} loader · {:.0} mm", height * 1000.);
    let at = field.project([x, y]);
    let Some(controls) = status.controls.as_ref().filter(|c| c.west == west) else {
        ui.push(
            marker(at, 0.07, 0.14)
                .id(id.zone_id())
                .role(Role::Image)
                .aria_label(label.clone())
                .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
                .rounded_sm()
                .border_1()
                .border_color(ink)
                .bg(p.panel)
                .child(gauge(ink, travel, p)),
        );
        return;
    };
    let pending = controls.pending[loader as usize];
    let mut label = format!("{label} · {:?}", controls.lifts[loader as usize]);
    if pending > 0 {
        label.push_str(&format!(" · {pending} pending"));
    }
    let active = loader == *selected;
    let kind = if active {
        Button::Selected
    } else {
        Button::Secondary
    };
    ui.container(marker(at, TARGET, TARGET), |ui| {
        let pressed = ui.custom_action(id.zone_id(), |key, enabled| {
            kind.render(key, enabled, p)
                .role(Role::RadioButton)
                .aria_toggled(toggled(active))
                .aria_label(format!("Select {label}"))
                .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
                .size_full()
                .min_h_0()
                .px_0()
                .gap_1()
                .child(gauge(ink, travel, p))
                .child(if north { "N" } else { "S" })
        });
        if pressed {
            *selected = loader;
        }
    });
}

// The carriage follows measured travel, including a slide held short of its target.
fn gauge(ink: Rgba, travel: f32, p: Palette) -> Div {
    div()
        .w(ui_px(6.))
        .h(relative(0.64))
        .rounded_sm()
        .bg(p.border)
        .relative()
        .child(
            div()
                .absolute()
                .bottom(relative(0.75 * travel))
                .w_full()
                .h(relative(0.25))
                .bg(ink)
                .rounded_sm(),
        )
}
