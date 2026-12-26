use super::*;
use crate::desktop_shell::controls::{self, toggled};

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
    let height = status.height(!west, north).max(0.);
    let label = format!("{team} {loader:?} loader · {:.0} mm", height * 1000.);
    let at = field.project([x, y]);
    let Some(controls) = status.controls.as_ref().filter(|c| c.west == west) else {
        ui.push(
            marker(at, TARGET, TARGET)
                .id(id.zone_id())
                .role(Role::Image)
                .aria_label(label.clone())
                .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx)),
        );
        return;
    };
    let pending = controls.pending[loader as usize];
    let mut label = format!("{label} · {:?}", controls.lifts[loader as usize]);
    if pending > 0 {
        label.push_str(&format!(" · {pending} pending"));
    }
    let active = loader == *selected;
    if ui.custom_action(id.zone_id(), |key, enabled| {
        marker(at, TARGET, TARGET)
            .id(key)
            .role(Role::RadioButton)
            .aria_toggled(toggled(active))
            .aria_label(format!("Select {label}"))
            .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
            .when(enabled, |el| {
                controls::interactive(el, p).hover(move |s| s.border_color(p.accent))
            })
            .rounded_sm()
            .border_1()
            .border_color(if active { p.accent } else { rgba(0) })
            .flex()
            .items_center()
            .when(!west, |el| el.justify_end())
            .child(
                div()
                    .text_size(ui_px(11.))
                    .text_color(if active { p.on_action } else { p.text })
                    .bg(if active { p.accent } else { p.panel })
                    .px_0p5()
                    .rounded_sm()
                    .child(if north { "N" } else { "S" }),
            )
    }) {
        *selected = loader;
    }
}
