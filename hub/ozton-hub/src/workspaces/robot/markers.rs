//! Interactive markers for robot devices, mate connectors, rubber bands, and AprilTags.

use gpui::{prelude::*, *};
use gpui_component::tooltip::Tooltip;

use crate::{
    shell::Hub,
    theme::Palette,
    workspaces::robot::{RobotSection, RobotSelection},
};

impl Hub {
    pub(crate) fn overlay_markers(
        &self,
        mut scene: Div,
        matrix: glam::Mat4,
        rect: emath::Rect,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let tags = self.model.projected_tags(matrix, rect);

        let show_connectors = self.model.robot_ui.show_band_connectors
            || self.model.robot_ui.connecting_from.is_some();
        let connectors = if show_connectors {
            self.model.connector_overlays(matrix, rect)
        } else {
            Vec::new()
        };
        let show_tag_direction = self.model.robot_ui.section == RobotSection::AprilTags;
        let connecting_from = self.model.robot_ui.connecting_from.clone();
        let connecting_body = connecting_from.as_deref().and_then(|from| {
            connectors
                .iter()
                .find(|c| c.id == from)
                .map(|c| (c.body_id.clone(), c.position))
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
                    .map(|c| (c.position, c.body_id.clone()))
            });
        let pointer = self.model.robot_ui.pointer_in_viewport;

        let preview_line: Option<(emath::Pos2, emath::Pos2, Rgba)> =
            connecting_body.as_ref().and_then(|(from_body, from_pt)| {
                if let Some((to_pt, to_body)) = &hovered_conn {
                    let col = if to_body == from_body { p.red } else { p.green };
                    Some((*from_pt, *to_pt, col))
                } else {
                    pointer.map(|pt| (*from_pt, pt, p.accent))
                }
            });
        let tag_polys: Vec<_> = tags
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
                        if show_tag_direction && *selected {
                            let mut arrow = PathBuilder::stroke(px(2.4));
                            arrow.move_to(pos(*center));
                            arrow.line_to(pos(*top_tip));
                            if let Ok(path) = arrow.build() {
                                w.paint_path(path, p.accent);
                            }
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
                },
            )
            .absolute()
            .size_full(),
        );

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
                        hub.model.field.inspector_open = Some(true);
                        cx.notify();
                    })),
            );
        }

        // Interactive mate connector pins (click connector A -> click connector B to create rubber band!)
        if show_connectors {
            for (i, conn) in connectors.iter().enumerate() {
                let is_source = connecting_from.as_deref() == Some(conn.id.as_str());
                let same_body = connecting_body
                    .as_ref()
                    .is_some_and(|(from_body, _)| from_body == &conn.body_id && !is_source);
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
                                            hub.inspect_robot_modification(
                                                RobotSelection::RubberBand(band_id.clone()),
                                            );
                                            hub.model.robot_ui.notice =
                                                Some((true, format!("Connected {band_id}")));
                                        }
                                        Err(msg) => {
                                            hub.model.robot_ui.notice =
                                                Some((false, msg.to_string()));
                                        }
                                    }
                                }
                            } else {
                                hub.model.robot_ui.set_section(RobotSection::Modifications);
                                hub.model.robot_ui.connecting_from = Some(cid.clone());
                                hub.model.field.inspector_open = Some(true);
                            }
                            cx.notify();
                        })),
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

        scene
    }
}
