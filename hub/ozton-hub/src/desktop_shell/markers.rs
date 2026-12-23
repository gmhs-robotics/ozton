//! Interactive 3D-projected viewport overlays for motors, sensors, polycarbonate sheets, mate connectors, rubber bands, and AprilTags.
mod part_popover;
mod port_popover;

use gpui_component::tooltip::Tooltip;

use super::*;
use crate::desktop_robot::{RobotSection, RobotSelection};

impl Hub {
    pub(super) fn overlay_markers(
        &self,
        mut scene: Div,
        matrix: glam::Mat4,
        rect: emath::Rect,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let section = self.model.robot_ui.section;
        let markers = self.model.markers(matrix, rect);
        let cad_pins = self.model.cad_component_pins(matrix, rect);
        let (connectors, bands) = self.model.connector_overlays(matrix, rect);
        let poly_pins = self.model.polycarbonate_pins(matrix, rect);
        let picked_part_anchor = self.model.projected_picked_part(matrix, rect);
        let tags = self.model.projected_tags(matrix, rect);

        let show_connectors =
            section == RobotSection::Mechanics || self.model.robot_ui.connecting_from.is_some();
        let connecting_from = self.model.robot_ui.connecting_from.clone();
        let connecting_body = connecting_from.as_deref().and_then(|from| {
            connectors
                .iter()
                .find(|c| c.id == from)
                .map(|c| (c.body_id.clone(), c.position, c.pos_3d))
        });
        let hovered_conn = self
            .model
            .robot_ui
            .hovered_connector
            .as_deref()
            .and_then(|hid| {
                connectors
                    .iter()
                    .find(|c| c.id == hid)
                    .map(|c| (c.position, c.pos_3d, c.body_id.clone()))
            });
        let pointer = self.model.robot_ui.pointer_in_viewport;

        // Collect 2D vector geometry to paint cleanly in one canvas pass!
        let mut directions: Vec<(emath::Pos2, emath::Vec2, Rgba)> = markers
            .iter()
            .filter_map(|m| Some((m.position, m.direction?, p.accent)))
            .collect();
        for pin in &cad_pins {
            if pin.selected {
                if let Some(dir) = pin.direction {
                    directions.push((pin.position, dir, p.accent));
                }
            }
        }
        let band_lines: Vec<(emath::Pos2, emath::Pos2, bool, bool, u16)> = bands
            .iter()
            .map(|b| (b.a, b.b, b.selected, b.rest_tension_n > 0.01, b.count))
            .collect();
        let preview_line: Option<(emath::Pos2, emath::Pos2, Rgba)> = connecting_body
            .as_ref()
            .and_then(|(from_body, from_pt, _)| {
                if let Some((to_pt, _, to_body)) = &hovered_conn {
                    let col = if to_body == from_body { p.red } else { p.green };
                    Some((*from_pt, *to_pt, col))
                } else {
                    pointer.map(|pt| (*from_pt, pt, p.accent))
                }
            });
        let tag_polys: Vec<(
            [emath::Pos2; 4],
            [emath::Pos2; 4],
            emath::Pos2,
            emath::Pos2,
            bool,
        )> = tags
            .iter()
            .map(|t| (t.outer, t.inner, t.center, t.top_tip, t.selected))
            .collect();

        scene = scene.child(
            canvas(
                |_, _, _| {},
                move |b, _, w, _| {
                    let pos = |pt: emath::Pos2| b.origin + point(px(pt.x), px(pt.y));

                    // Draw AprilTag fiducials (black outer border, white inner ring, dark code center, bright TOP arrow)
                    for (outer, inner, center, top_tip, selected) in &tag_polys {
                        let fill_quad = |pts: &[emath::Pos2; 4], col: Rgba, w: &mut Window| {
                            let mut pb = PathBuilder::fill();
                            pb.move_to(pos(pts[0]));
                            for pt in &pts[1..] {
                                pb.line_to(pos(*pt));
                            }
                            pb.close();
                            if let Ok(path) = pb.build() {
                                w.paint_path(path, col);
                            }
                        };
                        fill_quad(outer, rgb(0x111216), w);
                        fill_quad(inner, rgb(0xECECEE), w);
                        let mid = [
                            inner[0].lerp(*center, 0.38),
                            inner[1].lerp(*center, 0.38),
                            inner[2].lerp(*center, 0.38),
                            inner[3].lerp(*center, 0.38),
                        ];
                        fill_quad(&mid, rgb(0x14151A), w);

                        let mut border = PathBuilder::stroke(px(if *selected { 2.2 } else { 1.4 }));
                        border.move_to(pos(outer[0]));
                        for pt in &outer[1..] {
                            border.line_to(pos(*pt));
                        }
                        border.close();
                        if let Ok(path) = border.build() {
                            w.paint_path(path, if *selected { p.accent } else { p.yellow });
                        }
                        // TOP / FWD arrow
                        let mut arrow = PathBuilder::stroke(px(2.4));
                        arrow.move_to(pos(*center));
                        arrow.line_to(pos(*top_tip));
                        if let Ok(path) = arrow.build() {
                            w.paint_path(path, p.accent);
                        }
                    }

                    // Draw rubber bands between mate connectors (thickness reflects band count & tension)
                    for (a, b, selected, taut, count) in &band_lines {
                        let base_w = if *taut {
                            2.0 + (*count as f32 - 1.0).min(4.0) * 0.55
                        } else {
                            1.5
                        };
                        let stroke_w = if *selected { base_w + 1.2 } else { base_w };
                        let mut halo = PathBuilder::stroke(px(stroke_w + 2.4));
                        halo.move_to(pos(*a));
                        halo.line_to(pos(*b));
                        if let Ok(path) = halo.build() {
                            w.paint_path(path, rgba(0x0C0D10B0));
                        }
                        let col = if *selected {
                            p.accent
                        } else if *taut {
                            p.yellow
                        } else {
                            p.dim
                        };
                        let mut line = PathBuilder::stroke(px(stroke_w));
                        line.move_to(pos(*a));
                        line.line_to(pos(*b));
                        if let Ok(path) = line.build() {
                            w.paint_path(path, col);
                        }
                    }

                    // Live connecting preview line
                    if let Some((a, b, col)) = preview_line {
                        let mut line = PathBuilder::stroke(px(2.2));
                        line.move_to(pos(a));
                        line.line_to(pos(b));
                        if let Ok(path) = line.build() {
                            w.paint_path(path, col);
                        }
                    }

                    // Axis/yaw direction arrows
                    for (start, dir, col) in &directions {
                        let mut line = PathBuilder::stroke(px(2.));
                        line.move_to(pos(*start));
                        line.line_to(pos(*start + *dir * 24.));
                        if let Ok(path) = line.build() {
                            w.paint_path(path, *col);
                        }
                    }
                },
            )
            .absolute()
            .size_full(),
        );

        // Live distance badge while connecting a rubber band
        if let (Some((_, from_pt, from_3d)), Some((to_pt, to_3d, _))) =
            (&connecting_body, &hovered_conn)
        {
            let dist_m = ((from_3d[0] - to_3d[0]).powi(2)
                + (from_3d[1] - to_3d[1]).powi(2)
                + (from_3d[2] - to_3d[2]).powi(2))
            .sqrt();
            let mid = from_pt.lerp(*to_pt, 0.5);
            scene = scene.child(
                div()
                    .absolute()
                    .left(px(mid.x - 42.))
                    .top(px(mid.y - 24.))
                    .px_1p5()
                    .py_0p5()
                    .rounded_sm()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.accent)
                    .font_family(crate::theme::mono_font())
                    .text_size(px(10.))
                    .text_color(p.accent)
                    .child(format!(
                        "{:.1} mm · {:.2}\"",
                        dist_m * 1000.0,
                        dist_m / 0.0254
                    )),
            );
        }

        // Clickable AprilTag ID pills
        for tag in &tags {
            let idx = tag.index;
            let id = tag.id;
            let selected = tag.selected;
            scene = scene.child(
                div()
                    .id(("tag-pin", idx))
                    .absolute()
                    .left(px(tag.top_tip.x - 22.))
                    .top(px(tag.top_tip.y - 18.))
                    .px_1p5()
                    .py_0p5()
                    .rounded_sm()
                    .border_1()
                    .border_color(if selected { p.accent } else { p.yellow })
                    .bg(p.panel)
                    .font_family(crate::theme::mono_font())
                    .text_size(px(10.))
                    .font_weight(FontWeight::BOLD)
                    .text_color(if selected { p.accent } else { p.yellow })
                    .cursor_pointer()
                    .child(format!("#{id}"))
                    .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.robot_ui.set_section(RobotSection::AprilTags);
                        hub.model.robot_ui.active_tag_index = idx;
                        hub.model.robot_ui.selection = Some(RobotSelection::AprilTag(idx));
                        hub.model.field.hide_sidebar = false;
                        hub.model.field.show_inspector_drawer = true;
                        cx.notify();
                    })),
            );
        }

        // Clickable rubber band midpoint pills (shown on Mechanics tab or when selected)
        if show_connectors {
            for (i, band) in bands.iter().enumerate() {
                let mid = band.a.lerp(band.b, 0.5);
                let band_id = band.id.clone();
                let tension_text = if band.rest_tension_n > 0.01 {
                    format!("{:.1} N", band.rest_tension_n)
                } else {
                    "slack".to_owned()
                };
                let label = format!(
                    "{band_id} · {} · {:.1} mm ({tension_text})",
                    band.summary,
                    band.distance_m * 1000.0
                );
                let pill_text = format!("{} · {tension_text}", band.summary);
                let selected = band.selected;
                scene = scene.child(
                    div()
                        .id(("band-pill", i))
                        .absolute()
                        .left(px(mid.x - 42.))
                        .top(px(mid.y - 10.))
                        .px_1p5()
                        .py_0p5()
                        .rounded_sm()
                        .border_1()
                        .border_color(if selected { p.accent } else { p.border })
                        .bg(p.panel)
                        .font_family(crate::theme::mono_font())
                        .text_size(px(9.))
                        .text_color(if selected {
                            p.accent
                        } else if band.rest_tension_n > 0.01 {
                            p.yellow
                        } else {
                            p.dim
                        })
                        .cursor_pointer()
                        .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
                        .child(pill_text)
                        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.robot_ui.set_section(RobotSection::Mechanics);
                            hub.model.robot_ui.selection =
                                Some(RobotSelection::RubberBand(band_id.clone()));
                            hub.model.sim_config.select_rubber_band(&band_id);
                            hub.model.field.hide_sidebar = false;
                            hub.model.field.show_inspector_drawer = true;
                            cx.notify();
                        })),
                );
            }
        }

        // Interactive mate connector pins (click connector A -> click connector B to create rubber band!)
        if show_connectors {
            for (i, conn) in connectors.iter().enumerate() {
                let is_source = connecting_from.as_deref() == Some(conn.id.as_str());
                let same_body = connecting_body
                    .as_ref()
                    .is_some_and(|(from_body, _, _)| from_body == &conn.body_id && !is_source);
                let is_valid_target = connecting_body.is_some() && !is_source && !same_body;
                let is_ozton = conn.ozton_type.is_some();
                let border_col = if is_source {
                    p.accent
                } else if is_valid_target {
                    p.green
                } else if same_body {
                    p.dimmer
                } else if is_ozton {
                    p.yellow
                } else {
                    p.outline
                };
                let label_prefix = conn
                    .ozton_type
                    .as_deref()
                    .map_or_else(String::new, |t| format!("[{t}] "));
                let tip = if is_source {
                    format!(
                        "{label_prefix}{} · {} (click another connector to link)",
                        conn.display_name, conn.owner
                    )
                } else if same_body {
                    format!(
                        "{label_prefix}{} · {} (same rigid body)",
                        conn.display_name, conn.owner
                    )
                } else if is_valid_target {
                    format!(
                        "Connect to {label_prefix}{} · {}",
                        conn.display_name, conn.owner
                    )
                } else {
                    format!(
                        "{label_prefix}{} · {} (click to link)",
                        conn.display_name, conn.owner
                    )
                };
                let cid = conn.id.clone();
                let cid_hover = conn.id.clone();
                let pin_el = if is_ozton {
                    div()
                        .id(("conn-pin", i))
                        .absolute()
                        .left(px(conn.position.x - 10.))
                        .top(px(conn.position.y - 10.))
                        .h(px(20.))
                        .px_1p5()
                        .rounded_sm()
                        .bg(if is_source { p.accent } else { p.panel })
                        .border_2()
                        .border_color(border_col)
                        .flex()
                        .items_center()
                        .gap_1()
                        .font_family(crate::theme::mono_font())
                        .text_size(px(9.))
                        .font_weight(FontWeight::BOLD)
                        .text_color(if is_source { p.on_action } else { p.text })
                        .child(conn.display_name.clone())
                } else {
                    div()
                        .id(("conn-pin", i))
                        .absolute()
                        .left(px(conn.position.x - 7.))
                        .top(px(conn.position.y - 7.))
                        .size(px(14.))
                        .rounded_sm()
                        .bg(if is_source { p.accent } else { p.panel })
                        .border_2()
                        .border_color(border_col)
                };
                scene = scene.child(
                    pin_el
                        .when(same_body, |el| el.opacity(0.45))
                        .cursor_pointer()
                        .tooltip(move |w, cx| Tooltip::new(tip.clone()).build(w, cx))
                        .on_hover(cx.listener(move |hub, hovered: &bool, _, cx| {
                            if *hovered {
                                hub.model.robot_ui.hovered_connector = Some(cid_hover.clone());
                            } else if hub.model.robot_ui.hovered_connector.as_deref()
                                == Some(cid_hover.as_str())
                            {
                                hub.model.robot_ui.hovered_connector = None;
                            }
                            cx.notify();
                        }))
                        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.robot_ui.notice = None;
                            if let Some(from) = hub.model.robot_ui.connecting_from.clone() {
                                if from == cid {
                                    hub.model.robot_ui.connecting_from = None;
                                } else {
                                    match hub.model.sim_config.connect_rubber_band(&from, &cid) {
                                        Ok(band_id) => {
                                            hub.model.robot_ui.connecting_from = None;
                                            hub.model.robot_ui.selection =
                                                Some(RobotSelection::RubberBand(band_id.clone()));
                                            hub.model.robot_ui.notice =
                                                Some((true, format!("Connected {band_id}")));
                                        }
                                        Err(msg) => {
                                            hub.model.robot_ui.notice =
                                                Some((false, msg.to_owned()));
                                        }
                                    }
                                }
                            } else {
                                hub.model.robot_ui.set_section(RobotSection::Mechanics);
                                hub.model.robot_ui.connecting_from = Some(cid.clone());
                                hub.model.field.hide_sidebar = false;
                                hub.model.field.show_inspector_drawer = true;
                            }
                            cx.notify();
                        })),
                );
            }
        }

        // Interactive CAD motor & sensor port pins (click to assign Smart Port!)
        let editable = !self.model.deployment.busy() && !self.model.description.editing_device();
        let show_cad_pins = !self.model.robot_ui.placing_tag
            && self.model.robot_ui.connecting_from.is_none()
            && !matches!(section, RobotSection::Mechanics);
        let mut selected_cad_anchor = None;
        if show_cad_pins {
            for (i, pin) in cad_pins.iter().enumerate() {
                if pin.selected {
                    selected_cad_anchor = Some(pin.position);
                }
                let text = pin
                    .port
                    .map_or_else(|| pin.kind_tag.to_owned(), |port| format!("P{port:02}"));
                let tip = match pin.port {
                    Some(port) => format!("{} · Port {port} (click to reassign)", pin.label),
                    None => format!("{} · Unwired (click to assign port)", pin.label),
                };
                let accent = if pin.selected {
                    p.accent
                } else if pin.port.is_some() {
                    if pin.is_motor {
                        p.blue
                    } else if pin.kind_tag == "IMU" {
                        p.yellow
                    } else {
                        p.green
                    }
                } else {
                    p.outline
                };
                let cid = pin.id.clone();
                scene = scene.child(
                    div()
                        .id(("cad-pin", i))
                        .absolute()
                        .left(px(pin.position.x - 16.))
                        .top(px(pin.position.y - 11.))
                        .h(px(22.))
                        .min_w(px(32.))
                        .px_1p5()
                        .rounded_full()
                        .bg(if pin.selected { p.accent } else { p.panel })
                        .border_2()
                        .border_color(accent)
                        .flex()
                        .items_center()
                        .justify_center()
                        .font_family(crate::theme::mono_font())
                        .text_size(px(10.))
                        .font_weight(FontWeight::BOLD)
                        .text_color(if pin.selected {
                            p.on_action
                        } else if pin.port.is_some() {
                            p.text
                        } else {
                            p.dim
                        })
                        .tooltip(move |w, cx| Tooltip::new(tip.clone()).build(w, cx))
                        .when(editable, |el| {
                            el.cursor_pointer()
                                .hover(move |s| s.border_color(p.accent))
                                .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    hub.model.robot_ui.section = RobotSection::Hardware;
                                    hub.model.robot_ui.selection =
                                        Some(RobotSelection::CadComponent(cid.clone()));
                                    hub.model.robot_ui.port_popover_open = true;
                                    hub.model.field.hide_sidebar = false;
                                    hub.model.field.show_inspector_drawer = true;
                                    cx.notify();
                                }))
                        })
                        .child(text),
                );
            }
        }

        // Surveyed `robot.yaml` device pins
        if show_cad_pins {
            for (index, m) in markers.into_iter().enumerate() {
                let label = format!("{} · Port {}", m.label, m.port);
                scene = scene.child(
                    div()
                        .id(("device", index))
                        .absolute()
                        .left(px(m.position.x - 11.))
                        .top(px(m.position.y - 11.))
                        .size(px(22.))
                        .rounded_full()
                        .bg(p.panel)
                        .flex()
                        .items_center()
                        .justify_center()
                        .border_2()
                        .border_color(if m.editing { p.yellow } else { p.blue })
                        .font_family(crate::theme::mono_font())
                        .text_size(px(10.))
                        .child(m.port.to_string())
                        .tooltip(move |w, cx| Tooltip::new(label.clone()).build(w, cx))
                        .when(editable, |el| {
                            el.cursor_pointer()
                                .hover(move |el| el.border_color(p.accent))
                                .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    hub.model.robot_ui.set_section(RobotSection::Hardware);
                                    hub.model.description.select_device(&m.key);
                                    hub.model.field.hide_sidebar = false;
                                    hub.model.field.show_inspector_drawer = true;
                                    cx.notify();
                                }))
                        }),
                );
            }
        }

        // Mode indicator banner at the top-left of the Robot viewport when placing a tag or linking a band
        let mode_banner = if self.model.robot_ui.placing_tag {
            Some("Place AprilTag: click any surface on the robot · Esc to cancel")
        } else if self.model.robot_ui.connecting_from.is_some() {
            Some("Connect Rubber Band: click a mate connector on another body · Esc to cancel")
        } else {
            None
        };
        if let Some(msg) = mode_banner {
            scene = scene.child(
                div()
                    .absolute()
                    .top_2()
                    .left_2()
                    .px_2p5()
                    .py_1()
                    .rounded_md()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.accent)
                    .text_size(px(11.))
                    .font_weight(FontWeight::MEDIUM)
                    .text_color(p.accent)
                    .child(msg),
            );
        }

        // Clickable polycarbonate sheet badges (shown on Mechanics tab)
        if show_connectors && !poly_pins.is_empty() {
            for (i, poly) in poly_pins.iter().enumerate() {
                let pid = poly.id.clone();
                let tip = format!(
                    "{} · {:.3}\" {} Polycarbonate{}",
                    poly.label,
                    poly.thickness_in,
                    poly.finish_label,
                    if poly.legal {
                        " (VEX legal)"
                    } else {
                        " (> 0.070\" limit)"
                    }
                );
                let accent = if poly.selected {
                    p.accent
                } else if poly.legal {
                    p.blue
                } else {
                    p.yellow
                };
                scene = scene.child(
                    div()
                        .id(("poly-pin", i))
                        .absolute()
                        .left(px(poly.position.x - 32.))
                        .top(px(poly.position.y - 10.))
                        .px_1p5()
                        .py_0p5()
                        .rounded_sm()
                        .border_1()
                        .border_color(accent)
                        .bg(p.panel)
                        .font_family(crate::theme::mono_font())
                        .text_size(px(9.))
                        .text_color(accent)
                        .cursor_pointer()
                        .tooltip(move |w, cx| Tooltip::new(tip.clone()).build(w, cx))
                        .child(format!("PC {:.3}\"", poly.thickness_in))
                        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.robot_ui.set_section(RobotSection::Mechanics);
                            hub.model.robot_ui.selection =
                                Some(RobotSelection::Polycarbonate(pid.clone()));
                            hub.model.sim_config.select_polycarbonate(&pid);
                            hub.model.field.hide_sidebar = false;
                            hub.model.field.show_inspector_drawer = true;
                            if let Some(view) = hub.views.get_mut(&0) {
                                view.dirty = true;
                            }
                            cx.notify();
                        })),
                );
            }
        }

        // Floating Quick Port Assign Popover when a CAD motor/sensor was clicked in 3D!
        if let Some(anchor) = selected_cad_anchor {
            if let Some(popover) = self.cad_port_popover(anchor, rect, p, cx) {
                scene = scene.child(popover);
            }
        }

        // Floating Polycarbonate / CAD Part Popover when a custom plastic part was clicked in 3D!
        if let Some(anchor) = picked_part_anchor {
            if let Some(popover) = self.cad_part_popover(anchor, rect, p, cx) {
                scene = scene.child(popover);
            }
        }

        scene
    }
}
