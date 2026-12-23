//! Floating quick polycarbonate material & component popover anchored to a clicked 3D CAD part.
use gpui::{prelude::*, *};
use ozton_sim_core::{
    components::polycarbonate::{THICKNESS_0_070_IN_M, THICKNESS_1_16_IN_M, THICKNESS_1_32_IN_M},
    PolycarbonateFinish,
};

use super::super::Hub;
use crate::{
    desktop_robot::{RobotSection, RobotSelection},
    theme::{self, Palette},
};

impl Hub {
    pub(super) fn cad_part_popover(
        &self,
        anchor: emath::Pos2,
        rect: emath::Rect,
        p: Palette,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        if !self.model.robot_ui.part_popover_open {
            return None;
        }
        let Some(RobotSelection::CadPart(part)) = &self.model.robot_ui.selection else {
            return None;
        };
        let bundle = self.model.sim_config.bundle()?;
        let existing = bundle
            .overrides
            .components
            .polycarbonates
            .iter()
            .find(|(_, poly)| poly.occurrence == part.occurrence);

        let pop_w = 252.0_f32;
        let pop_h = if existing.is_some() { 206.0 } else { 150.0 };
        let left = (anchor.x + 16.0).clamp(8.0, (rect.width() - pop_w - 8.0).max(8.0));
        let top = (anchor.y - 24.0).clamp(8.0, (rect.height() - pop_h - 8.0).max(8.0));

        let title = if part.label.is_empty() {
            "Custom CAD Part".to_owned()
        } else {
            part.label.clone()
        };
        let detected_in = part.min_thickness_m / ozton_sim_core::spec::INCH_M;
        let area_in2 =
            part.planar_area_m2 / (ozton_sim_core::spec::INCH_M * ozton_sim_core::spec::INCH_M);

        let mut body = div()
            .id("cad-part-popover")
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
                            .child(title),
                    )
                    .child(
                        div()
                            .id("part-pop-close")
                            .px_1p5()
                            .rounded_sm()
                            .cursor_pointer()
                            .text_color(p.dim)
                            .hover(move |s| s.bg(p.raised).text_color(p.text))
                            .child("×")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                cx.stop_propagation();
                                hub.model.robot_ui.part_popover_open = false;
                                if matches!(
                                    hub.model.robot_ui.selection,
                                    Some(RobotSelection::CadPart(..))
                                ) {
                                    hub.model.robot_ui.selection = None;
                                }
                                if let Some(view) = hub.views.get_mut(&0) {
                                    view.dirty = true;
                                }
                                cx.notify();
                            })),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .font_family(theme::mono_font())
                    .text_size(px(10.))
                    .text_color(p.dim)
                    .child(format!("body: {}", part.body_id))
                    .child(format!("{detected_in:.3}\" · {area_in2:.1} in²")),
            );

        if let Some((poly_id, poly)) = existing {
            let legal = poly.is_vex_legal();
            let badge_col = if legal { p.green } else { p.yellow };
            let badge_text = if legal {
                format!("VEX Legal · {:.3}\"", poly.thickness_in())
            } else {
                format!("Exceeds 0.070\" · {:.3}\"", poly.thickness_in())
            };
            let mass_str = poly
                .effective_mass_kg()
                .map(|m| format!("{:.1} g", m * 1000.0))
                .unwrap_or_else(|| "CAD mass".into());
            body = body.child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .gap_1()
                    .child(
                        div()
                            .px_1p5()
                            .py_0p5()
                            .rounded_sm()
                            .border_1()
                            .border_color(badge_col)
                            .bg(p.bg)
                            .font_family(theme::mono_font())
                            .text_size(px(10.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(badge_col)
                            .child(badge_text),
                    )
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(px(10.))
                            .text_color(p.muted)
                            .child(mass_str),
                    ),
            );

            // Standard VEX sheet thickness presets
            let mut gauge_row = div().flex().items_center().gap_1();
            for (idx, (label, thick_m)) in [
                ("1/32\"", THICKNESS_1_32_IN_M),
                ("1/16\"", THICKNESS_1_16_IN_M),
                ("0.070\"", THICKNESS_0_070_IN_M),
            ]
            .into_iter()
            .enumerate()
            {
                let active = (poly.thickness_m - thick_m).abs() < 4e-5;
                let occ = part.occurrence.clone();
                gauge_row = gauge_row.child(
                    div()
                        .id(("poly-gauge", idx))
                        .flex_1()
                        .h(px(22.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded_sm()
                        .border_1()
                        .font_family(theme::mono_font())
                        .text_size(px(10.))
                        .bg(if active { p.raised } else { p.bg })
                        .border_color(if active { p.accent } else { p.border })
                        .text_color(if active { p.accent } else { p.muted })
                        .cursor_pointer()
                        .child(label)
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            cx.stop_propagation();
                            hub.model
                                .sim_config
                                .update_polycarbonate_thickness(&occ, thick_m);
                            if let Some(view) = hub.views.get_mut(&0) {
                                view.dirty = true;
                            }
                            cx.notify();
                        })),
                );
            }
            body = body.child(gauge_row);

            // Finish selector (Clear / Tinted / Frosted / Black)
            let mut finish_row = div().flex().items_center().gap_1();
            for (idx, finish) in PolycarbonateFinish::ALL.into_iter().enumerate() {
                let active = poly.finish == finish;
                let occ = part.occurrence.clone();
                finish_row = finish_row.child(
                    div()
                        .id(("poly-finish", idx))
                        .flex_1()
                        .h(px(22.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded_sm()
                        .border_1()
                        .text_size(px(10.))
                        .bg(if active { p.raised } else { p.bg })
                        .border_color(if active { p.accent } else { p.border })
                        .text_color(if active { p.accent } else { p.muted })
                        .cursor_pointer()
                        .child(finish.label())
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            cx.stop_propagation();
                            hub.model
                                .sim_config
                                .update_polycarbonate_finish(&occ, finish);
                            if let Some(view) = hub.views.get_mut(&0) {
                                view.dirty = true;
                            }
                            cx.notify();
                        })),
                );
            }
            body = body.child(finish_row);

            // Sidebar details + remove buttons
            let pid = poly_id.clone();
            let occ_remove = part.occurrence.clone();
            body = body.child(
                div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .child(
                        div()
                            .id("poly-open-sidebar")
                            .flex_1()
                            .h(px(24.))
                            .flex()
                            .items_center()
                            .justify_center()
                            .rounded_sm()
                            .border_1()
                            .border_color(p.border)
                            .bg(p.bg)
                            .text_size(px(11.))
                            .text_color(p.text)
                            .cursor_pointer()
                            .hover(move |s| s.border_color(p.accent).text_color(p.accent))
                            .child("Edit in sidebar")
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                cx.stop_propagation();
                                hub.model.robot_ui.set_section(RobotSection::Mechanics);
                                hub.model.robot_ui.selection =
                                    Some(RobotSelection::Polycarbonate(pid.clone()));
                                hub.model.sim_config.select_polycarbonate(&pid);
                                hub.model.field.hide_sidebar = false;
                                hub.model.field.show_inspector_drawer = true;
                                cx.notify();
                            })),
                    )
                    .child(
                        div()
                            .id("poly-remove")
                            .h(px(24.))
                            .px_2()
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
                            .child("Remove")
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                cx.stop_propagation();
                                hub.model
                                    .sim_config
                                    .remove_polycarbonate_by_occurrence(&occ_remove);
                                if let Some(view) = hub.views.get_mut(&0) {
                                    view.dirty = true;
                                }
                                cx.notify();
                            })),
                    ),
            );
        } else {
            let part_clone = part.clone();
            body = body
                .child(
                    div()
                        .id("poly-assign-default")
                        .h(px(28.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .rounded_sm()
                        .bg(p.accent)
                        .text_size(px(11.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.on_action)
                        .cursor_pointer()
                        .child("Set as Polycarbonate (0.070\" Clear)")
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            cx.stop_propagation();
                            hub.model.sim_config.set_cad_part_polycarbonate(
                                &part_clone,
                                PolycarbonateFinish::Clear,
                            );
                            if let Some(view) = hub.views.get_mut(&0) {
                                view.dirty = true;
                            }
                            cx.notify();
                        })),
                )
                .child({
                    let mut quick = div().flex().items_center().gap_1();
                    for (idx, finish) in [
                        PolycarbonateFinish::Tinted,
                        PolycarbonateFinish::Frosted,
                        PolycarbonateFinish::Black,
                    ]
                    .into_iter()
                    .enumerate()
                    {
                        let p_arg = part.clone();
                        quick = quick.child(
                            div()
                                .id(("poly-assign-finish", idx))
                                .flex_1()
                                .h(px(22.))
                                .flex()
                                .items_center()
                                .justify_center()
                                .rounded_sm()
                                .border_1()
                                .border_color(p.border)
                                .bg(p.bg)
                                .text_size(px(10.))
                                .text_color(p.muted)
                                .cursor_pointer()
                                .hover(move |s| s.border_color(p.accent).text_color(p.accent))
                                .child(finish.label())
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    cx.stop_propagation();
                                    hub.model
                                        .sim_config
                                        .set_cad_part_polycarbonate(&p_arg, finish);
                                    if let Some(view) = hub.views.get_mut(&0) {
                                        view.dirty = true;
                                    }
                                    cx.notify();
                                })),
                        );
                    }
                    quick
                });
        }

        Some(body)
    }
}
