//! Floating quick Smart Port assignment popover anchored next to a clicked 3D motor/sensor.
use gpui::{prelude::*, *};
use ozton_robot::MotorKind;

use super::super::Hub;
use crate::{
    desktop_robot::RobotSelection,
    desktop_sim_config::compact_cad_label,
    theme::{self, Palette},
};

impl Hub {
    pub(super) fn cad_port_popover(
        &self,
        anchor: emath::Pos2,
        rect: emath::Rect,
        p: Palette,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        if !self.model.robot_ui.port_popover_open {
            return None;
        }
        let Some(RobotSelection::CadComponent(id)) = &self.model.robot_ui.selection else {
            return None;
        };
        let bundle = self.model.sim_config.bundle()?;
        let (name, is_motor) = bundle
            .constraints
            .motors
            .iter()
            .find(|m| m.id == *id)
            .map(|m| (compact_cad_label(&m.name), true))
            .or_else(|| {
                bundle
                    .constraints
                    .sensors
                    .iter()
                    .find(|s| s.id == *id)
                    .map(|s| (compact_cad_label(&s.name), false))
            })?;
        let current_port = bundle
            .hardware
            .components
            .get(id)
            .and_then(|c| c.smart_port);
        let current_gs = bundle
            .hardware
            .components
            .get(id)
            .and_then(|c| c.gearset)
            .or_else(|| {
                bundle
                    .constraints
                    .motors
                    .iter()
                    .find(|m| m.id == *id)
                    .map(|m| m.default_gearset.robot_kind())
            });

        let pop_w = 228.0_f32;
        let pop_h = if is_motor { 176.0 } else { 142.0 };
        let left = (anchor.x + 16.0).clamp(8.0, (rect.width() - pop_w - 8.0).max(8.0));
        let top = (anchor.y - 24.0).clamp(8.0, (rect.height() - pop_h - 8.0).max(8.0));

        let mut grid = div().flex().flex_col().gap_1();
        for row_idx in 0..3 {
            let mut row = div().flex().gap_1();
            for port in 1 + row_idx * 7..=7 + row_idx * 7 {
                let active = current_port == Some(port);
                let available = active || bundle.can_wire_cad_port(id, port);
                let cid = id.clone();
                row = row.child(
                    div()
                        .id(("pop-port", port as usize))
                        .flex_1()
                        .h(px(24.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded_sm()
                        .border_1()
                        .font_family(theme::mono_font())
                        .text_size(px(11.))
                        .font_weight(if active {
                            FontWeight::BOLD
                        } else {
                            FontWeight::MEDIUM
                        })
                        .bg(if active { p.accent } else { p.bg })
                        .border_color(if active { p.accent } else { p.border })
                        .text_color(if active {
                            p.on_action
                        } else if available {
                            p.text
                        } else {
                            p.dimmer
                        })
                        .when(!available, |el| el.opacity(0.4))
                        .when(available, |el| {
                            el.cursor_pointer()
                                .hover(move |s| s.border_color(p.outline))
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    cx.stop_propagation();
                                    let next = if active { None } else { Some(port) };
                                    hub.model.sim_config.wire_cad_component(&cid, next);
                                    if let Some(view) = hub.views.get_mut(&0) {
                                        view.dirty = true;
                                    }
                                    cx.notify();
                                }))
                        })
                        .child(format!("{port:02}")),
                );
            }
            grid = grid.child(row);
        }

        let mut body = div()
            .id("cad-port-popover")
            .occlude()
            .absolute()
            .left(px(left))
            .top(px(top))
            .w(px(pop_w))
            .p_2p5()
            .rounded_lg()
            .border_1()
            .border_color(p.outline)
            .bg(p.panel)
            .shadow_md()
            .flex()
            .flex_col()
            .gap_2()
            .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(
                        div()
                            .min_w_0()
                            .truncate()
                            .text_size(px(12.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child(name),
                    )
                    .child(
                        div()
                            .id("pop-close")
                            .px_1p5()
                            .rounded_sm()
                            .cursor_pointer()
                            .text_color(p.dim)
                            .hover(move |s| s.bg(p.raised).text_color(p.text))
                            .child("×")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                cx.stop_propagation();
                                hub.model.robot_ui.port_popover_open = false;
                                cx.notify();
                            })),
                    ),
            )
            .child(grid);

        if is_motor {
            let mut gs_row = div().flex().items_center().gap_1();
            for (idx, (gs, label)) in [
                (MotorKind::Red, "100"),
                (MotorKind::Green, "200"),
                (MotorKind::Blue, "600"),
                (MotorKind::Exp, "5.5W"),
            ]
            .into_iter()
            .enumerate()
            {
                let active = current_gs == Some(gs);
                let cid = id.clone();
                gs_row = gs_row.child(
                    div()
                        .id(("pop-gs", idx))
                        .flex_1()
                        .h(px(22.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded_sm()
                        .border_1()
                        .text_size(px(10.))
                        .font_weight(FontWeight::MEDIUM)
                        .bg(if active { p.raised } else { p.bg })
                        .border_color(if active { p.accent } else { p.border })
                        .text_color(if active { p.accent } else { p.muted })
                        .cursor_pointer()
                        .child(label)
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            cx.stop_propagation();
                            hub.model.sim_config.set_cad_motor_gearset(&cid, gs);
                            cx.notify();
                        })),
                );
            }
            body = body.child(gs_row);
        }

        if current_port.is_some() {
            let cid = id.clone();
            body = body.child(
                div()
                    .id("pop-unwire")
                    .h(px(22.))
                    .flex()
                    .items_center()
                    .justify_center()
                    .rounded_sm()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.bg)
                    .text_size(px(11.))
                    .text_color(p.muted)
                    .cursor_pointer()
                    .hover(move |s| s.border_color(p.danger).text_color(p.danger))
                    .child("Unwire port")
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        cx.stop_propagation();
                        hub.model.sim_config.wire_cad_component(&cid, None);
                        if let Some(view) = hub.views.get_mut(&0) {
                            view.dirty = true;
                        }
                        cx.notify();
                    })),
            );
        }

        Some(body)
    }
}
