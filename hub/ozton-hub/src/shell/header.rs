use gpui_component::scroll::ScrollableElement as _;

use super::{commands::Command, navigator::button, *};
use crate::{
    theme::ui_px,
    ui::{rail, Button},
    workspaces::robot::RobotSection,
};

#[derive(IntoElement)]
struct RobotInspector {
    tree: Div,
    splitter: Div,
    options: Div,
}

impl RenderOnce for RobotInspector {
    fn render(self, _: &mut Window, _: &mut gpui::App) -> impl IntoElement {
        div()
            .flex()
            .flex_col()
            .flex_1()
            .min_h_0()
            .min_w_0()
            .child(self.tree)
            .child(self.splitter)
            .child(self.options)
    }
}

const FIELD_RAIL_ITEMS: [rail::RailItem; 6] = [
    rail::RailItem::new("sim", "Control & Pose"),
    rail::RailItem::new("layers", "Display"),
    rail::RailItem::new("pulse", "Telemetry & Motion"),
    rail::RailItem::new("list", "Events, Logs & Diagnostics"),
    rail::RailItem::new("gear", "Simulation Settings"),
    rail::RailItem::new("nodes", "Behavior Profiles"),
];

pub(super) const FIELD_RAIL_TITLES: [&str; 6] = [
    "Control & Pose",
    "Display",
    "Telemetry & Motion",
    "Events & Diagnostics",
    "Simulation Settings",
    "Behavior Profiles",
];

impl Hub {
    pub(crate) fn workspace(&mut self, p: Palette, w: &mut Window, cx: &mut Context<Self>) -> Div {
        if let Some(id) = self.driver_id() {
            self.model.sync_terminal();
            self.terminal_view.sync_project(self.model.root(), cx);
            self.model.prepare_field_geometry();
            let root = div()
                .size_full()
                .relative()
                .flex()
                .flex_col()
                .children(self.agent_approval(p, cx))
                .child(self.pane(id, p, w, cx))
                .child(self.driver_bar(id, p, w, cx))
                .children(self.job_bar(p, cx));
            return self.with_overlays(root, p, w, cx);
        }
        let m = &mut self.model;
        let vw = f32::from(w.viewport_size().width);
        let layout = crate::theme::responsive_layout(vw / m.prefs.ui_scale());
        let launch = m.project.is_none()
            && matches!(
                m.page,
                Page::Robot | Page::Deploy | Page::Behaviors | Page::Calibration | Page::Recordings
            );
        let scene = !launch && matches!(m.page, Page::Field | Page::Robot);
        self.panels = resize::Panels::resolve(
            vw / m.prefs.ui_scale(),
            &m.prefs,
            m.page == Page::Robot,
            scene,
            m.field.inspector_open,
        );
        let sidebar = self.panels.inspector_visible;
        let inspector_overlay = m.page != Page::Robot && layout.inspector_overlay;
        let page = m.page;
        let rule_open = self.rules.visible(m);
        let mut root = div()
            .size_full()
            .relative()
            .flex()
            .flex_col()
            .children(self.agent_approval(p, cx));
        if launch {
            root = root.child(self.launch(p, w, cx));
        } else {
            root = root.child(self.bar(p, !layout.workspace_tabs, w, cx));
            let mut center = div().relative().flex().flex_1().min_h_0().min_w_0();
            if layout.workspace_tabs {
                center = center.child(self.navigator(p, cx)).child(self.v_splitter(
                    "nav-resize",
                    resize::PanelTarget::Navigator,
                    p,
                    cx,
                ));
            }
            if scene {
                let mut stage = div().flex_1().flex().flex_col().min_h_0().min_w_0();
                if page == Page::Field
                    && self.model.field.active.is_some()
                    && self.model.field.split_mode() == crate::workspaces::field::SplitMode::Single
                {
                    let width = vw / self.model.prefs.ui_scale()
                        - self.panels.nav
                        - if sidebar && !layout.inspector_overlay {
                            self.panels.inspector
                        } else {
                            0.
                        };
                    stage = stage.child(self.sessions(self.model.field.active, width, p, cx));
                }
                center = center.child(stage.child(self.viewports(p, w, cx)));
            }
            if page == Page::Behaviors {
                center = center.child(self.behavior_workspace(p, w, cx));
            } else if !scene || sidebar {
                let page_body = match page {
                    _ if rule_open => self.rules.panel(p, cx).into_any_element(),
                    Page::Calibration => self.calibration_view(p, cx).into_any_element(),
                    Page::Recordings => self.runs_view(p, w, cx).into_any_element(),
                    Page::Deploy => self.deploy_view(p, w, cx).into_any_element(),
                    Page::Devices => self.devices_view(p, w, cx).into_any_element(),
                    _ => {
                        let mut fields = Form::new(page.label(), p, &mut self.fields, w, cx);
                        self.model.page_form(&mut fields);
                        fields.finish().into_any_element()
                    }
                };
                let robot = page == Page::Robot;
                let inspector = div()
                    .flex()
                    .flex_row()
                    .min_h_0()
                    .min_w_0()
                    .when_else(
                        scene,
                        |el| {
                            el.w(ui_px(self.panels.inspector))
                                .flex_none()
                                .bg(p.panel)
                                .border_l_1()
                                .border_color(p.border)
                        },
                        |el| el.flex_1(),
                    )
                    .when(scene && inspector_overlay, |el| {
                        el.absolute().right_0().top_0().bottom_0().occlude()
                    });

                let devices =
                    robot && !rule_open && self.model.robot_ui.section == RobotSection::Devices;
                let configuring = devices && self.model.sim_config.editing_device();
                let mut options = div().flex().flex_row().flex_1().min_h_0().min_w_0();
                if scene {
                    let side_rail = if robot {
                        let has_unwired = self.model.sim_config.unwired_component_count() > 0;
                        let has_tags = self
                            .model
                            .project
                            .as_ref()
                            .is_some_and(|proj| !proj.all_robot_tags().is_empty());
                        let mut items = RobotSection::rail_items(has_unwired, has_tags, p).to_vec();
                        if let Some((glyph, title)) = self.model.robot_property_tab() {
                            items.push(rail::RailItem::new("layers", "Object Properties"));
                            items.push(rail::RailItem::new(glyph, title));
                        }
                        rail::vertical_rail(
                            "robot-rail",
                            &items,
                            self.model.robot_ui.section.index(),
                            p,
                            cx,
                            |hub, idx, w, cx| {
                                hub.dispatch(
                                    Command::OpenRobotSection(RobotSection::from_index(idx)),
                                    w,
                                    cx,
                                );
                            },
                        )
                    } else {
                        let items = if self.model.field.active_is_simulation() {
                            &FIELD_RAIL_ITEMS[..]
                        } else {
                            &FIELD_RAIL_ITEMS[..crate::workspaces::field::SIM_SETTINGS_TAB]
                        };
                        rail::vertical_rail(
                            "field-rail",
                            items,
                            self.model.field.visible_inspector_tab(),
                            p,
                            cx,
                            |hub, idx, w, cx| {
                                hub.dispatch(Command::OpenFieldInspector(idx), w, cx);
                            },
                        )
                    };
                    options = options.child(
                        div()
                            .id("inspector-tabs")
                            .flex_none()
                            .min_h_0()
                            .w(ui_px(38.))
                            .bg(p.bg)
                            .overflow_y_scroll()
                            .child(side_rail),
                    );
                }

                let mut body_col = div().flex().flex_col().flex_1().min_h_0().min_w_0();
                if scene {
                    let section_title = if rule_open {
                        "Game manual"
                    } else if robot {
                        match self.model.robot_ui.section {
                            RobotSection::Parts
                                if self.model.robot_ui.adding.is_some()
                                    || self.model.sim_config.editing_route() =>
                            {
                                "Component"
                            }
                            RobotSection::Parts if self.model.robot_ui.tree.detail.is_some() => {
                                "Feature properties"
                            }
                            RobotSection::Part => self
                                .model
                                .robot_property_tab()
                                .map_or("Part Properties", |(_, title)| title),
                            section => section.title(),
                        }
                    } else if self.model.field.comparing_poses() {
                        "Compare poses"
                    } else if self.model.field.visible_inspector_tab() == 0
                        && self.model.field.active_is_simulation()
                    {
                        "Field control"
                    } else {
                        FIELD_RAIL_TITLES
                            .get(self.model.field.visible_inspector_tab())
                            .copied()
                            .unwrap_or("Inspector")
                    };
                    body_col = body_col.child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .pl_3()
                            .pr_2()
                            .flex_none()
                            .h(ui_px(38.))
                            .when(rule_open, |el| {
                                el.child(
                                    button(
                                        "back-to-inspector",
                                        "back",
                                        "",
                                        p,
                                        cx,
                                        Command::CloseRulebook,
                                    )
                                    .accessibility_label("Back to controls"),
                                )
                            })
                            .border_b_1()
                            .border_color(p.border)
                            .child(
                                div()
                                    .text_size(ui_px(12.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .text_color(p.text)
                                    .truncate()
                                    .child(section_title),
                            )
                            .child(div().flex_1())
                            .when(!robot, |el| {
                                el.child(
                                    button("hide", "close", "", p, cx, Command::ToggleInspector)
                                        .accessibility_label("Hide inspector")
                                        .tooltip("Hide inspector"),
                                )
                            }),
                    );
                }

                body_col = body_col
                    .child(
                        div()
                            .overflow_y_scrollbar()
                            .id(if rule_open {
                                ElementId::Name(self.rules.scroll_key())
                            } else if devices {
                                ("device-page", self.model.sim_config.device_page()).into()
                            } else {
                                ("page", page as usize).into()
                            })
                            .flex_1()
                            .min_h_0()
                            .p_3()
                            .child(page_body),
                    )
                    .when(scene && robot && !rule_open && !configuring, |el| {
                        el.child(self.robot_inspector_footer(p, cx))
                    });

                let options = options.child(body_col);
                let inspector = if robot {
                    inspector.child(RobotInspector {
                        tree: self.robot_tree(p, w, cx),
                        splitter: self.h_splitter(
                            "tree-resize",
                            resize::PanelTarget::RobotTree,
                            p,
                            cx,
                        ),
                        options,
                    })
                } else {
                    inspector.child(options)
                };

                if scene && !inspector_overlay {
                    center = center.child(self.v_splitter(
                        "inspector-resize",
                        resize::PanelTarget::Inspector { robot },
                        p,
                        cx,
                    ));
                }
                center = center.child(inspector);
            }
            root = root.child(center);
        }
        self.model.sync_terminal();
        self.terminal_view.sync_project(self.model.root(), cx);
        if self.model.terminal.open {
            root = root.child(self.terminal_panel(p, w, cx));
        } else {
            self.terminal_view.mark_closed(w, &self.focus, cx);
        }
        root = root.children(self.job_bar(p, cx));
        self.with_overlays(root, p, w, cx)
    }

    fn robot_inspector_footer(&self, p: Palette, cx: &Context<Self>) -> Div {
        let blocked = self.model.deployment.busy()
            || self.model.sim_config.importing()
            || self.model.description.editing_device();
        div()
            .flex()
            .items_center()
            .gap_2()
            .px_3()
            .py_2()
            .border_t_1()
            .border_color(p.border)
            .bg(p.panel)
            .child(
                Button::Secondary
                    .component("robot-reload-btn", !blocked, p)
                    .when(!blocked, |el| {
                        el.on_click(cx.listener(|hub, _, w, cx| {
                            hub.focus.focus(w, cx);
                            hub.dispatch(Command::ReloadRobot, w, cx);
                        }))
                    })
                    .child("Reload"),
            )
    }
}
