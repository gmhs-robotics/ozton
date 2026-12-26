//! Adjustable viewport overlay and pop-out OS window for the simulator V5 Brain screen.
//!
//! Appears automatically only for simulator runs that emit Brain display frames.
//! Always renders at an exact integer multiple of the Brain's pixel dimensions with
//! direct pixel replication (no blending, no resampling). Drag the title bar to move
//! freely from its starting corner, drag the resize grip to step between integer scales,
//! and double-click the header to reset.
use std::{cell::Cell, collections::HashSet, rc::Rc};

use gpui::{prelude::*, *};
use ozton_sim_core::protocol::DISPLAY_WIDTH;

use crate::{
    brain_screen::{BrainScreen, MAX_PIXEL_SCALE},
    shell::{is_system_light, Hub},
    theme::{self, ui_px, Palette},
    ui::icons::icon,
    workspaces::field::{Data, Source},
};

const EDGE_MARGIN: f32 = 12.0;
const HEADER_HEIGHT: f32 = 26.0;
const BORDER_PX: f32 = 1.0;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum BrainDock {
    #[default]
    Corner,
    PopOut,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum BrainCorner {
    TopLeft,
    TopRight,
    #[default]
    BottomLeft,
    BottomRight,
}

impl BrainCorner {
    pub(crate) const ALL: [Self; 4] = [
        Self::TopLeft,
        Self::TopRight,
        Self::BottomLeft,
        Self::BottomRight,
    ];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::TopLeft => "Top left",
            Self::TopRight => "Top right",
            Self::BottomLeft => "Bottom left",
            Self::BottomRight => "Bottom right",
        }
    }
}

pub(crate) struct BrainState {
    pub dock: BrainDock,
    explicit_dock: bool,
    pub corner: BrainCorner,
    /// Free-dragged top-left position inside the viewport (logical px). `None` anchors to `corner`.
    pub position: Option<(f32, f32)>,
    /// Exact integer pixel scale factor (`1×`, `2×`, ...); `None` picks the default for the display.
    pub pixel_scale: Option<u32>,
    pub window_open: bool,
    pub hidden_tabs: HashSet<u64>,
    pub dragging: Option<(Point<Pixels>, (f32, f32))>,
    pub resizing: Option<(Point<Pixels>, f32, (f32, f32))>,
    pub last_origin: (f32, f32),
    pub last_size: (f32, f32),
    pub viewport_size: (f32, f32),
    pub last_display_scale: f32,
}

impl Default for BrainState {
    fn default() -> Self {
        Self {
            dock: BrainDock::Corner,
            explicit_dock: false,
            corner: BrainCorner::BottomLeft,
            position: None,
            pixel_scale: None,
            window_open: false,
            hidden_tabs: HashSet::new(),
            dragging: None,
            resizing: None,
            last_origin: (EDGE_MARGIN, EDGE_MARGIN),
            last_size: (480.0, 298.0),
            viewport_size: (800.0, 520.0),
            last_display_scale: 1.0,
        }
    }
}

fn default_scale_for_display(display_scale: f32) -> u32 {
    // Targets ~480 logical px width while keeping an exact integer physical multiplier.
    display_scale.round().clamp(1.0, MAX_PIXEL_SCALE as f32) as u32
}

fn fit_integer_scale(
    max_logical_w: f32,
    max_logical_h: f32,
    display_scale: f32,
    height: u16,
) -> u32 {
    let sw = f32::from(DISPLAY_WIDTH);
    let sh = f32::from(height);
    let max_k_w = ((max_logical_w * display_scale) / sw).floor() as u32;
    let max_k_h = ((max_logical_h * display_scale) / sh).floor() as u32;
    max_k_w.min(max_k_h).min(MAX_PIXEL_SCALE)
}

fn snap_to_physical_px(logical: f32, display_scale: f32) -> f32 {
    (logical * display_scale).round() / display_scale
}

impl BrainState {
    pub(crate) fn effective_scale(&self, display_scale: f32) -> u32 {
        self.pixel_scale
            .unwrap_or_else(|| default_scale_for_display(display_scale))
            .clamp(1, MAX_PIXEL_SCALE)
    }

    pub(crate) fn set_scale(&mut self, scale: u32) {
        self.pixel_scale = Some(scale.clamp(1, MAX_PIXEL_SCALE));
    }

    pub(crate) fn dock_overlay(&mut self) {
        self.dock = BrainDock::Corner;
        self.explicit_dock = true;
    }

    pub(crate) fn dock_corner(&mut self, corner: BrainCorner) {
        self.dock_overlay();
        self.corner = corner;
        self.position = None;
    }

    pub(crate) fn clamp_pos(&self, x: f32, y: f32, width: f32, height: f32) -> (f32, f32) {
        let max_x = (self.viewport_size.0 - width - EDGE_MARGIN).max(EDGE_MARGIN);
        let max_y = (self.viewport_size.1 - height - EDGE_MARGIN).max(EDGE_MARGIN);
        (x.clamp(EDGE_MARGIN, max_x), y.clamp(EDGE_MARGIN, max_y))
    }

    pub(crate) fn is_hidden(&self, id: u64) -> bool {
        self.hidden_tabs.contains(&id)
    }

    pub(crate) fn set_hidden(&mut self, id: u64, hidden: bool) {
        if hidden {
            self.hidden_tabs.insert(id);
        } else {
            self.hidden_tabs.remove(&id);
        }
    }
}

pub(crate) fn tab_has_sim_brain(tab: &crate::workspaces::field::Tab) -> bool {
    matches!(&tab.source, Source::Simulation(_)) && tab.replay.brain_screen.has_frame()
}

struct BrainWindow {
    owner: WeakEntity<Hub>,
    content_bounds: Rc<Cell<Bounds<Pixels>>>,
}

impl Render for BrainWindow {
    fn render(&mut self, w: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let content_bounds = self.content_bounds.clone();
        self.owner
            .update(cx, |hub, cx| {
                w.set_rem_size(crate::theme::ui_rem_size(hub.model.prefs.ui_scale()));
                if hub.brain.dock != BrainDock::PopOut {
                    hub.brain.window_open = false;
                    w.remove_window();
                    return div();
                }
                let p = hub
                    .model
                    .prefs
                    .resolve_palette(&mut hub.model.themes, is_system_light(w));
                let active_id = hub.model.field.active;
                let display_scale = w.scale_factor();
                let b = content_bounds.get();
                let pad = 16.0;
                let avail_w = (f32::from(b.size.width) - pad - BORDER_PX * 2.0).max(1.0);
                let avail_h = (f32::from(b.size.height) - pad - BORDER_PX * 2.0).max(1.0);
                let frame = active_id.and_then(|id| {
                    let tab = hub.model.field.tabs.iter().find(|t| t.id == id)?;
                    if !tab_has_sim_brain(tab) {
                        return None;
                    }
                    let height = tab.replay.brain_screen.frame_height()?;
                    let k = fit_integer_scale(avail_w, avail_h, display_scale, height).max(1);
                    let (image, height, pw, ph) = tab.replay.brain_screen.frame_scaled(k)?;
                    let interactive = matches!(&tab.data, Some(Data::Telemetry(d)) if d.streaming)
                        && tab.replay.follow_live;
                    Some((id, image, height, pw, ph, k, interactive))
                });
                let area = Rc::new(Cell::new(Bounds::<Pixels>::default()));
                let measure_screen = area.clone();
                let measure_content = content_bounds.clone();
                let scale_badge = frame.as_ref().map(|(_, _, _, _, _, k, _)| format!("{k}×"));
                let header = div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .h(ui_px(34.))
                    .px_3()
                    .bg(p.panel)
                    .border_b_1()
                    .border_color(p.border)
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .text_size(ui_px(12.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .child(icon("chip", p.accent))
                            .child("V5 Brain")
                            .when_some(scale_badge, |el, badge| {
                                el.child(
                                    div()
                                        .font_family(theme::mono_font())
                                        .text_size(ui_px(10.))
                                        .text_color(p.dim)
                                        .child(badge),
                                )
                            }),
                    )
                    .child(
                        div()
                            .id("brain-dock-back")
                            .flex()
                            .items_center()
                            .gap_1()
                            .px_2()
                            .py_1()
                            .rounded_md()
                            .cursor_pointer()
                            .text_size(ui_px(11.))
                            .text_color(p.muted)
                            .hover(move |s| s.bg(p.raised).text_color(p.text))
                            .child(icon("dock", p.muted))
                            .child("Dock")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.brain.dock_overlay();
                                cx.notify();
                            })),
                    );
                let content = div()
                    .flex_1()
                    .min_h_0()
                    .relative()
                    .flex()
                    .items_center()
                    .justify_center()
                    .child(
                        canvas(move |b, _, _| measure_content.set(b), |_, _, _, _| {})
                            .absolute()
                            .size_full(),
                    )
                    .child(
                        if let Some((id, image, height, pw, ph, _, interactive)) = frame {
                            let screen_w = pw as f32 / display_scale;
                            let screen_h = ph as f32 / display_scale;
                            let owner = cx.weak_entity();
                            // Put border on an outer wrapper so the inner image keeps exact 1:1 physical pixels.
                            div()
                                .p(px(BORDER_PX))
                                .rounded_sm()
                                .bg(p.border)
                                .child(
                                    div()
                                        .id("brain-popout-screen")
                                        .w(px(screen_w))
                                        .h(px(screen_h))
                                        .relative()
                                        .bg(rgb(0x000000))
                                        .child(
                                            canvas(
                                                move |b, _, _| measure_screen.set(b),
                                                |_, _, _, _| {},
                                            )
                                            .absolute()
                                            .size_full(),
                                        )
                                        .child(img(image).w(px(screen_w)).h(px(screen_h)))
                                        .when(interactive, |el| {
                                            el.cursor_pointer().on_click(
                                                move |e: &ClickEvent, _, cx| {
                                                    let b = area.get();
                                                    let pos = e.position() - b.origin;
                                                    let uv = emath::pos2(
                                                        pos.x / b.size.width,
                                                        pos.y / b.size.height,
                                                    );
                                                    if let Some((x, y)) =
                                                        BrainScreen::map_touch(uv, height)
                                                    {
                                                        owner
                                                            .update(cx, |hub, cx| {
                                                                if let Some(tab) =
                                                                    hub.model.field.tab_mut(id)
                                                                {
                                                                    if let Source::Simulation(sim) =
                                                                        &tab.source
                                                                    {
                                                                        sim.touch(x, y);
                                                                    }
                                                                }
                                                                cx.notify();
                                                            })
                                                            .ok();
                                                    }
                                                },
                                            )
                                        }),
                                )
                                .into_any_element()
                        } else {
                            div()
                                .text_color(p.dim)
                                .text_size(ui_px(12.))
                                .child("Start a simulation with Brain output to view")
                                .into_any_element()
                        },
                    );
                div()
                    .size_full()
                    .flex()
                    .flex_col()
                    .bg(p.bg)
                    .text_color(p.text)
                    .font_family(theme::ui_font())
                    .child(header)
                    .child(content)
            })
            .unwrap_or_else(|_| {
                w.remove_window();
                div()
            })
    }
}

impl Hub {
    pub(crate) fn drain_brain_images(&self, cx: &mut Context<Self>) {
        for tab in &self.model.field.tabs {
            for image in tab.replay.brain_screen.drain_stale() {
                cx.drop_image(image, None);
            }
        }
    }

    pub(crate) fn sync_brain_window(&mut self, cx: &mut Context<Self>) {
        if self.brain.dock != BrainDock::PopOut || self.brain.window_open {
            return;
        }
        self.brain.window_open = true;
        let owner = cx.weak_entity();
        let bounds = Bounds::centered(None, size(px(520.), px(340.)), cx);
        let open = cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(520.), px(340.))),
                ..Default::default()
            },
            move |window, cx| {
                window.set_window_title("V5 Brain");
                let weak = owner.clone();
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, |hub, cx| {
                        hub.brain.window_open = false;
                        if hub.brain.dock == BrainDock::PopOut {
                            hub.brain.dock = BrainDock::Corner;
                        }
                        cx.notify();
                    })
                    .ok();
                    true
                });
                cx.new(|cx| {
                    if let Some(parent) = owner.upgrade() {
                        cx.observe(&parent, |_, _, cx| cx.notify()).detach();
                    }
                    BrainWindow {
                        owner,
                        content_bounds: Rc::new(Cell::new(Bounds::default())),
                    }
                })
            },
        );
        cx.spawn(async move |weak, cx| {
            if let Err(error) = open.await {
                weak.update(cx, |hub, cx| {
                    hub.brain.window_open = false;
                    hub.brain.dock = BrainDock::Corner;
                    hub.model.fail(error);
                    cx.notify();
                })
                .ok();
            }
        })
        .detach();
    }

    pub(crate) fn handle_brain_pointer_move(&mut self, position: Point<Pixels>) -> bool {
        if let Some((start, origin)) = self.brain.dragging {
            let dx = f32::from(position.x - start.x);
            let dy = f32::from(position.y - start.y);
            let clamped = self.brain.clamp_pos(
                origin.0 + dx,
                origin.1 + dy,
                self.brain.last_size.0,
                self.brain.last_size.1,
            );
            self.brain.position = Some(clamped);
            self.brain.last_origin = clamped;
            return true;
        }
        if let Some((start, initial_w, origin)) = self.brain.resizing {
            let corner = self.brain.corner;
            let resize_right = self.brain.position.is_some()
                || matches!(corner, BrainCorner::TopLeft | BrainCorner::BottomLeft);
            let resize_bottom = self.brain.position.is_some()
                || matches!(corner, BrainCorner::TopLeft | BrainCorner::TopRight);
            let dx = if resize_right {
                f32::from(position.x - start.x)
            } else {
                f32::from(start.x - position.x)
            };
            let dy = if resize_bottom {
                f32::from(position.y - start.y)
            } else {
                f32::from(start.y - position.y)
            };
            let delta = if dx.abs() >= dy.abs() {
                dx
            } else {
                dy * (f32::from(DISPLAY_WIDTH) / 272.0)
            };
            let display_scale = self.brain.last_display_scale.max(0.5);
            let desired_logical_w = (initial_w + delta).max(1.0);
            let desired_k = ((desired_logical_w * display_scale) / f32::from(DISPLAY_WIDTH))
                .round()
                .max(1.0) as u32;
            let max_k = fit_integer_scale(
                (self.brain.viewport_size.0 - EDGE_MARGIN * 2.0 - BORDER_PX * 2.0).max(1.0),
                (self.brain.viewport_size.1 - EDGE_MARGIN * 2.0 - HEADER_HEIGHT - BORDER_PX * 2.0)
                    .max(1.0),
                display_scale,
                272,
            );
            let next_k = desired_k.clamp(1, max_k.max(1));
            self.brain.pixel_scale = Some(next_k);
            if self.brain.position.is_some() {
                let next_w =
                    (f32::from(DISPLAY_WIDTH) * next_k as f32) / display_scale + BORDER_PX * 2.0;
                let next_h =
                    (272.0 * next_k as f32) / display_scale + HEADER_HEIGHT + BORDER_PX * 2.0;
                let clamped = self.brain.clamp_pos(origin.0, origin.1, next_w, next_h);
                self.brain.position = Some(clamped);
                self.brain.last_origin = clamped;
            }
            return true;
        }
        false
    }

    pub(crate) fn stop_brain_pointer_drag(&mut self) {
        self.brain.dragging = None;
        self.brain.resizing = None;
    }

    pub(crate) fn brain_corner_overlay(
        &mut self,
        id: u64,
        viewport_size: (f32, f32),
        display_scale: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        if self.brain.dock != BrainDock::Corner || self.brain.is_hidden(id) {
            return None;
        }
        self.brain.viewport_size = viewport_size;
        self.brain.last_display_scale = display_scale;
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
        if !tab_has_sim_brain(tab) {
            return None;
        }
        let height = tab.replay.brain_screen.frame_height()?;
        let max_k = fit_integer_scale(
            (viewport_size.0 - EDGE_MARGIN * 2.0 - BORDER_PX * 2.0).max(1.0),
            (viewport_size.1 - EDGE_MARGIN * 2.0 - HEADER_HEIGHT - BORDER_PX * 2.0).max(1.0),
            display_scale,
            height,
        );
        // Leave the center of the field visible unless the user explicitly docks the Brain.
        let k = self.brain.effective_scale(display_scale).min(max_k);
        let covers_center =
            f32::from(DISPLAY_WIDTH) * k as f32 / display_scale + EDGE_MARGIN + BORDER_PX * 2.
                > viewport_size.0 / 2.
                && f32::from(height) * k as f32 / display_scale
                    + EDGE_MARGIN
                    + HEADER_HEIGHT
                    + BORDER_PX * 2.
                    > viewport_size.1 / 2.;
        if max_k == 0
            || (covers_center && !self.brain.explicit_dock && self.brain.position.is_none())
        {
            return Some(
                div()
                    .id(("brain-pop-compact", id))
                    .absolute()
                    .left_2()
                    .bottom_2()
                    .flex()
                    .items_center()
                    .gap_2()
                    .px_2()
                    .py_1()
                    .rounded_md()
                    .bg(p.panel)
                    .text_size(crate::theme::ui_px(12.))
                    .text_color(p.text)
                    .cursor_pointer()
                    .occlude()
                    .hover(move |el| el.bg(p.raised))
                    .child(icon("popout", p.muted))
                    .child("V5 Brain")
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.field.focus(id);
                        hub.brain.dock = BrainDock::PopOut;
                        cx.notify();
                    })),
            );
        }
        let (image, height, pw, ph) = tab.replay.brain_screen.frame_scaled(k)?;
        let interactive =
            matches!(&tab.data, Some(Data::Telemetry(d)) if d.streaming) && tab.replay.follow_live;

        // Exact integer physical pixel multiple so GPUI never blends or resamples.
        let screen_w = pw as f32 / display_scale;
        let screen_h = ph as f32 / display_scale;
        let card_w = screen_w + BORDER_PX * 2.0;
        let card_h = HEADER_HEIGHT + screen_h + BORDER_PX * 2.0;
        let corner = self.brain.corner;
        let raw_origin = if let Some((x, y)) = self.brain.position {
            self.brain.clamp_pos(x, y, card_w, card_h)
        } else {
            let x = match corner {
                BrainCorner::TopLeft | BrainCorner::BottomLeft => EDGE_MARGIN,
                BrainCorner::TopRight | BrainCorner::BottomRight => {
                    (viewport_size.0 - card_w - EDGE_MARGIN).max(EDGE_MARGIN)
                }
            };
            let y = match corner {
                BrainCorner::TopLeft | BrainCorner::TopRight => EDGE_MARGIN,
                BrainCorner::BottomLeft | BrainCorner::BottomRight => {
                    (viewport_size.1 - card_h - EDGE_MARGIN).max(EDGE_MARGIN)
                }
            };
            (x, y)
        };
        let origin = (
            snap_to_physical_px(raw_origin.0, display_scale),
            snap_to_physical_px(raw_origin.1, display_scale),
        );
        self.brain.last_origin = origin;
        self.brain.last_size = (card_w, card_h);

        let area = Rc::new(Cell::new(Bounds::<Pixels>::default()));
        let measure = area.clone();
        let mini = |el_id: &'static str,
                    glyph: &'static str,
                    tip: &'static str,
                    act: fn(&mut Hub, u64)| {
            div()
                .id((el_id, id))
                .size(px(20.))
                .flex()
                .items_center()
                .justify_center()
                .rounded(px(4.))
                .cursor_pointer()
                .hover(move |s| s.bg(p.raised))
                .child(icon(glyph, p.muted))
                .tooltip(move |w, cx| gpui_component::tooltip::Tooltip::new(tip).build(w, cx))
                .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
                .on_click(cx.listener(move |hub, _, _, cx| {
                    act(hub, id);
                    cx.notify();
                }))
        };
        let is_dragging = self.brain.dragging.is_some();
        let header = div()
            .id(("brain-drag-bar", id))
            .flex()
            .items_center()
            .justify_between()
            .h(px(HEADER_HEIGHT))
            .px_2()
            .bg(p.panel)
            .border_b_1()
            .border_color(p.border)
            .when(is_dragging, |el| el.cursor_grabbing())
            .when(!is_dragging, |el| el.cursor_grab())
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |hub, e: &MouseDownEvent, _, cx| {
                    cx.stop_propagation();
                    if e.click_count >= 2 {
                        hub.brain.dock_corner(BrainCorner::BottomLeft);
                        cx.notify();
                        return;
                    }
                    hub.brain.dragging = Some((e.position, origin));
                }),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_1p5()
                    .text_size(px(11.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.muted)
                    .child(icon("chip", p.accent))
                    .child("V5 Brain")
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(px(10.))
                            .text_color(p.dim)
                            .child(format!("{k}×")),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_0p5()
                    .child(mini("brain-pop", "popout", "Pop out window", |h, _| {
                        h.brain.dock = BrainDock::PopOut;
                    }))
                    .child(mini("brain-hide", "close", "Hide", |h, tab_id| {
                        h.brain.set_hidden(tab_id, true);
                    })),
            );
        let screen = div()
            .id(("brain-overlay-screen", id))
            .w(px(screen_w))
            .h(px(screen_h))
            .relative()
            .bg(rgb(0x000000))
            .child(
                canvas(move |b, _, _| measure.set(b), |_, _, _, _| {})
                    .absolute()
                    .size_full(),
            )
            .child(img(image).w(px(screen_w)).h(px(screen_h)))
            .when(interactive, |el| {
                el.cursor_pointer()
                    .on_click(cx.listener(move |hub, e: &ClickEvent, _, cx| {
                        let b = area.get();
                        let pos = e.position() - b.origin;
                        let uv = emath::pos2(pos.x / b.size.width, pos.y / b.size.height);
                        if let Some((x, y)) = BrainScreen::map_touch(uv, height) {
                            if let Some(tab) = hub.model.field.tab_mut(id) {
                                if let Source::Simulation(sim) = &tab.source {
                                    sim.touch(x, y);
                                }
                            }
                            cx.notify();
                        }
                    }))
            });
        let resize_right = self.brain.position.is_some()
            || matches!(corner, BrainCorner::TopLeft | BrainCorner::BottomLeft);
        let resize_bottom = self.brain.position.is_some()
            || matches!(corner, BrainCorner::TopLeft | BrainCorner::TopRight);
        let grip = div()
            .id(("brain-resize", id))
            .w(px(16.))
            .h(px(16.))
            .when(resize_right == resize_bottom, |el| el.cursor_nwse_resize())
            .when(resize_right != resize_bottom, |el| el.cursor_nesw_resize())
            .absolute()
            .flex()
            .items_center()
            .justify_center()
            .rounded_sm()
            .bg(rgba(0x1B1D2299))
            .when(resize_right, |el| el.right_0())
            .when(!resize_right, |el| el.left_0())
            .when(resize_bottom, |el| el.bottom_0())
            .when(!resize_bottom, |el| el.top_0())
            .child(div().size(px(6.)).rounded_full().bg(p.outline))
            .tooltip(|w, cx| {
                gpui_component::tooltip::Tooltip::new("Drag to step pixel scale (1×, 2×, 3×…)")
                    .build(w, cx)
            })
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |hub, e: &MouseDownEvent, _, cx| {
                    cx.stop_propagation();
                    hub.brain.resizing = Some((e.position, screen_w, origin));
                }),
            );
        let card = div()
            .id(("brain-overlay", id))
            .absolute()
            .left(px(origin.0))
            .top(px(origin.1))
            .w(px(card_w))
            .rounded_lg()
            .border_1()
            .border_color(if is_dragging { p.accent } else { p.border })
            .bg(p.panel)
            .shadow_lg()
            .overflow_hidden()
            .occlude()
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(move |hub, e: &MouseDownEvent, w, cx| {
                    cx.stop_propagation();
                    hub.open_context_menu(e.position, hub.brain_menu_items(id), w, cx);
                }),
            )
            .child(header)
            .child(div().relative().child(screen).child(grip));
        Some(card)
    }
}

#[cfg(test)]
mod sizing_tests {
    use super::fit_integer_scale;
    #[test]
    fn preserves_brain_pixels_or_offers_a_separate_window() {
        assert_eq!(fit_integer_scale(479., 272., 1., 272), 0);
        assert_eq!(fit_integer_scale(480., 271., 1., 272), 0);
        assert_eq!(fit_integer_scale(480., 272., 1., 272), 1);
        assert_eq!(fit_integer_scale(480., 272., 2., 272), 2);
    }
}
