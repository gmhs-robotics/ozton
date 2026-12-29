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
        let tags = if self.model.robot_ui.section == RobotSection::AprilTags {
            self.model.projected_tags(matrix, rect)
        } else {
            vec![]
        };
        let drawing = self.model.robot_ui.drawing.as_ref();
        let mut overlay = self.model.robot_overlay(matrix, rect);
        let outlines = drawing
            .map(|d| d.outlines(matrix, rect))
            .unwrap_or_default();
        let pane = &self.views[&0];
        let strings = pane.strings.clone();
        let hover = pane.hovered_string.clone();
        let trace = drawing.map(|d| d.preview(matrix, rect)).unwrap_or_default();
        let line_color = if self.model.robot_ui.section == RobotSection::Model
            && self.model.robot_ui.collider_body.is_none()
        {
            p.accent.opacity(0.28)
        } else {
            p.accent
        };
        let labels = overlay.labels;
        for (at, text) in labels {
            scene = scene.child(
                div()
                    .absolute()
                    .left(px(at.x - 8.))
                    .top(px(at.y - 9.))
                    .rounded_sm()
                    .bg(p.panel)
                    .text_color(p.accent)
                    .font_family(crate::theme::mono_font())
                    .text_size(px(11.))
                    .px_1()
                    .child(text),
            );
        }

        let show_connectors = self.model.robot_ui.show_band_connectors
            || self.model.robot_ui.connecting_from().is_some();
        let mut connectors = if show_connectors {
            self.model.connector_overlays(matrix, rect)
        } else {
            Vec::new()
        };
        let selecting_points = matches!(
            self.model.robot_ui.adding,
            Some(super::Addition::String | super::Addition::Guide)
        );
        if selecting_points {
            super::preview::separate_pins(&mut connectors, rect, &mut overlay.lines);
        }
        let show_tag_direction = self.model.robot_ui.section == RobotSection::AprilTags;
        let connecting_from = self.model.robot_ui.connecting_from();
        let connecting_body = connecting_from.and_then(|from| {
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

                    let mut lines = PathBuilder::stroke(px(1.));
                    for &(a, b) in &overlay.lines {
                        lines.move_to(pos(a));
                        lines.line_to(pos(b));
                    }
                    if !overlay.lines.is_empty() {
                        if let Ok(path) = lines.build() {
                            w.paint_path(path, line_color);
                        }
                    }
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

                        let mut border = PathBuilder::stroke(px(if *selected { 2. } else { 1. }));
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

                    for ring in &outlines {
                        let Some((first, rest)) = ring.split_first() else {
                            continue;
                        };
                        for (width, color) in [(3., p.panel), (1.5, p.text)] {
                            let mut outline = PathBuilder::stroke(px(width));
                            outline.move_to(pos(*first));
                            for &point in rest {
                                outline.line_to(pos(point));
                            }
                            outline.close();
                            if let Ok(path) = outline.build() {
                                w.paint_path(path, color);
                            }
                        }
                    }
                    strings.paint(&trace, hover.as_deref(), pos, p, w);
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

        if let Some([start, end]) = pane.strings.endpoints() {
            for (pt, color) in [(start, p.green), (end, p.accent)] {
                if rect.contains(pt) {
                    scene = scene.child(
                        div()
                            .absolute()
                            .left(px(pt.x - 4.))
                            .top(px(pt.y - 4.))
                            .size(px(8.))
                            .rounded_full()
                            .bg(color)
                            .border_1()
                            .border_color(p.panel),
                    );
                }
            }
        }

        // Keep hit areas inside each projected tile so packed neighbors stay selectable.
        for tag in &tags {
            let idx = tag.index;
            let id = tag.id;
            let side = tag
                .outer
                .windows(2)
                .map(|edge| edge[0].distance(edge[1]))
                .fold(f32::INFINITY, f32::min)
                .max(4.);
            scene = scene.child(
                div()
                    .id(("tag-pin", idx))
                    .absolute()
                    .left(px(tag.center.x - side * 0.5))
                    .top(px(tag.center.y - side * 0.5))
                    .size(px(side))
                    .cursor_pointer()
                    .tooltip(move |w, cx| Tooltip::new(format!("AprilTag #{id}")).build(w, cx))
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
                let is_source = self.model.robot_ui.connectors.contains(&conn.id);
                let same_body = matches!(self.model.robot_ui.adding, Some(super::Addition::Band))
                    && connecting_body
                        .as_ref()
                        .is_some_and(|(from_body, _)| from_body == &conn.body_id && !is_source);
                let is_valid_target = connecting_body.is_some() && !is_source && !same_body;
                let is_ozton = conn.ozton_type.is_some() && !selecting_points;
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
                let tip = if let Some(drawing) = drawing {
                    let action = if drawing.start.is_none() {
                        "Start here"
                    } else if drawing.start.as_ref() == Some(&conn.id) {
                        "Start"
                    } else {
                        "Finish here"
                    };
                    format!("{action} · {} · {}", conn.display_name, conn.owner)
                } else if selecting_points {
                    let action = if is_source {
                        "Remove point"
                    } else {
                        "Select point"
                    };
                    format!("{action} · {} · {}", conn.display_name, conn.owner)
                } else if is_source {
                    format!(
                        "{label_prefix}{} · {} (selected)",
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
                let start = drawing.is_some_and(|d| d.start.as_ref() == Some(&conn.id));
                let pin_el = if drawing.is_some() {
                    // Leave the contact arc visible around small spacers.
                    div()
                        .id(("conn-pin", i))
                        .absolute()
                        .left(px(conn.position.x - 8.))
                        .top(px(conn.position.y - 8.))
                        .size(px(16.))
                        .flex()
                        .items_center()
                        .justify_center()
                        .child(
                            div()
                                .size(px(if start { 11. } else { 8. }))
                                .rounded_full()
                                .bg(if start { p.green } else { p.accent })
                                .border_1()
                                .border_color(p.panel),
                        )
                } else if is_ozton {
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
                        .on_click(cx.listener(move |hub, event: &ClickEvent, window, cx| {
                            hub.views
                                .get(&0)
                                .and_then(|v| v.focus.as_ref())
                                .unwrap_or(&hub.focus)
                                .focus(window, cx);
                            hub.pick_connector(&cid, event.modifiers().shift);
                            cx.notify();
                        })),
                );
            }
        }

        // Keep short actions visible even when the inspector is collapsed.
        let mode_banner = if let Some(kind) = self.model.robot_ui.adding {
            Some(format!(
                "{} · Esc to cancel",
                drawing.map_or(kind.hint(), |d| d.hint())
            ))
        } else if let Some(id) = &pane.hovered_string {
            Some(
                if self.model.robot_ui.section == super::RobotSection::Pose {
                    id.clone()
                } else {
                    format!("{id} · Click to edit")
                },
            )
        } else if self.model.robot_ui.connecting_from().is_some() {
            Some("Click to connect · Shift-click to select · Esc to cancel".to_owned())
        } else if self.model.robot_ui.connectors.len() > 1
            || matches!(
                self.model.robot_ui.selection,
                Some(RobotSelection::Multiple(_))
            )
        {
            let count = self
                .model
                .robot_ui
                .connectors
                .len()
                .max(self.model.robot_ui.selected().len());
            let shortcut = self
                .model
                .prefs
                .keybindings
                .display_for(crate::app::keybindings::ShortcutAction::AddNode);
            Some(format!("{count} selected · {shortcut} Add · Esc to clear"))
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
