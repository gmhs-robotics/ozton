//! Draggable panel splitters for resizing workspace panels and split viewports.
use super::*;
mod panels;
mod terminal;
pub(crate) use panels::Panels;
pub(crate) use terminal::TerminalSize;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum PanelTarget {
    Navigator,
    RobotTree,
    Inspector { robot: bool },
    Terminal,
    SplitViewport { horizontal: bool },
}

pub(crate) struct PanelDrag {
    pub target: PanelTarget,
    start_pos: Point<Pixels>,
    start_value: f32,
    extent: f32,
    dirty: bool,
}

impl PanelTarget {
    pub(crate) fn is_horizontal_resize(self) -> bool {
        matches!(
            self,
            Self::Navigator | Self::Inspector { .. } | Self::SplitViewport { horizontal: true }
        )
    }
}

impl Hub {
    pub(crate) fn tree_height(&self, viewport: f32) -> f32 {
        let terminal = if self.model.terminal.open {
            TerminalSize::resolve(&self.model, viewport).height
        } else {
            0.
        };
        let available = viewport / self.model.prefs.ui_scale() - terminal;
        self.model
            .prefs
            .robot_tree_height
            .unwrap_or(available * 0.36)
            .clamp(96., (available * 0.6).max(96.))
    }

    pub(crate) fn begin_panel_drag(
        &mut self,
        target: PanelTarget,
        pos: Point<Pixels>,
        viewport: Size<Pixels>,
    ) {
        let (start_value, extent) = match target {
            PanelTarget::Navigator => (self.panels.nav, 0.0),
            PanelTarget::RobotTree => (self.tree_height(f32::from(viewport.height)), 0.),
            PanelTarget::Inspector { .. } => (self.panels.inspector, 0.0),
            PanelTarget::Terminal => {
                let start = if self.model.terminal.open {
                    TerminalSize::resolve(&self.model, f32::from(viewport.height)).height
                } else {
                    0.0
                };
                (start, 0.0)
            }
            PanelTarget::SplitViewport { horizontal } => {
                let bounds = self.split_bounds.get();
                let extent = if horizontal {
                    f32::from(bounds.size.width)
                } else {
                    f32::from(bounds.size.height)
                };
                (self.model.prefs.split_ratio(), extent.max(1.0))
            }
        };
        self.panel_drag = Some(PanelDrag {
            target,
            start_pos: pos,
            start_value,
            extent,
            dirty: false,
        });
    }

    pub(crate) fn reset_panel_size(&mut self, target: PanelTarget) {
        match target {
            PanelTarget::Navigator => self.model.prefs.nav_width = None,
            PanelTarget::RobotTree => self.model.prefs.robot_tree_height = None,
            PanelTarget::Inspector { robot: true } => self.model.prefs.robot_inspector_width = None,
            PanelTarget::Inspector { robot: false } => self.model.prefs.inspector_width = None,
            PanelTarget::Terminal => {
                self.model.prefs.terminal_height = None;
                self.model.terminal.maximized = false;
            }
            PanelTarget::SplitViewport { .. } => self.model.prefs.split_ratio = None,
        }
        self.model.persist_preferences();
        for view in self.views.values_mut() {
            view.dirty = true;
        }
    }

    pub(crate) fn handle_panel_drag_move(
        &mut self,
        pos: Point<Pixels>,
        viewport: Size<Pixels>,
    ) -> bool {
        let Some(drag) = self.panel_drag.as_mut() else {
            return false;
        };
        let dx = f32::from(pos.x - drag.start_pos.x);
        let dy = f32::from(pos.y - drag.start_pos.y);
        let scale = self.model.prefs.ui_scale();
        let vh = f32::from(viewport.height);
        match drag.target {
            PanelTarget::RobotTree => {
                self.model.prefs.robot_tree_height =
                    Some((drag.start_value + dy / scale).clamp(96., (vh / scale * 0.6).max(96.)))
            }
            PanelTarget::Navigator => {
                let max = self.panels.nav_limit;
                self.model.prefs.nav_width =
                    Some((drag.start_value + dx / scale).clamp(160.0, max));
            }
            PanelTarget::Inspector { robot } => {
                let min = if robot { 240. } else { 220. };
                let next = (drag.start_value - dx / scale)
                    .clamp(min, self.panels.inspector_limit.max(min));
                if robot {
                    self.model.prefs.robot_inspector_width = Some(next);
                } else {
                    self.model.prefs.inspector_width = Some(next);
                }
            }
            PanelTarget::Terminal => {
                let max = TerminalSize::resolve(&self.model, vh).limit;
                let next = drag.start_value - dy / scale;
                if next >= 64.0 {
                    self.model.terminal.open = true;
                    self.model.terminal.maximized = false;
                    self.model.prefs.terminal_height = Some(next.clamp(120.0, max));
                } else if drag.start_value == 0.0 {
                    self.model.terminal.open = false;
                }
            }
            PanelTarget::SplitViewport { horizontal } => {
                let delta = if horizontal { dx } else { dy };
                let next = (drag.start_value + delta / drag.extent).clamp(0.2, 0.8);
                self.model.prefs.split_ratio = Some(next);
            }
        }
        drag.dirty = true;
        for view in self.views.values_mut() {
            view.dirty = true;
        }
        true
    }

    pub(crate) fn finish_panel_drag(&mut self) -> bool {
        let Some(drag) = self.panel_drag.take() else {
            return false;
        };
        if drag.dirty {
            self.model.persist_preferences();
        }
        true
    }

    pub(crate) fn v_splitter(
        &self,
        id: &'static str,
        target: PanelTarget,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let active = self.panel_drag.as_ref().is_some_and(|d| d.target == target);
        div().relative().flex_none().w_0().h_full().child(
            div()
                .id(id)
                .absolute()
                .top_0()
                .bottom_0()
                .left(px(-3.))
                .w(px(6.))
                .flex()
                .justify_center()
                .cursor(CursorStyle::ResizeLeftRight)
                .child(
                    div()
                        .w(px(if active { 2. } else { 1. }))
                        .h_full()
                        .bg(if active { p.accent } else { rgba(0x00000000) }),
                )
                .hover(move |s| s.bg(p.accent).opacity(0.45))
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        if e.click_count >= 2 {
                            hub.reset_panel_size(target);
                        } else {
                            hub.begin_panel_drag(target, e.position, w.viewport_size());
                        }
                        cx.notify();
                    }),
                ),
        )
    }

    pub(crate) fn h_splitter(
        &self,
        id: &'static str,
        target: PanelTarget,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let active = self.panel_drag.as_ref().is_some_and(|d| d.target == target);
        div().relative().flex_none().h_0().w_full().child(
            div()
                .id(id)
                .absolute()
                .left_0()
                .right_0()
                .top(px(-3.))
                .h(px(6.))
                .flex()
                .items_center()
                .cursor(CursorStyle::ResizeUpDown)
                .child(
                    div()
                        .h(px(if active { 2. } else { 1. }))
                        .w_full()
                        .bg(if active { p.accent } else { rgba(0x00000000) }),
                )
                .hover(move |s| s.bg(p.accent).opacity(0.45))
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                        cx.stop_propagation();
                        if e.click_count >= 2 {
                            hub.reset_panel_size(target);
                        } else {
                            hub.begin_panel_drag(target, e.position, w.viewport_size());
                        }
                        cx.notify();
                    }),
                ),
        )
    }
}
