//! Adjustable viewport corner overlay and pop-out OS window for the V5 Brain screen.
use std::{cell::Cell, rc::Rc};

use ozton_sim_core::protocol::DISPLAY_WIDTH;

use super::*;
use crate::{brain_screen::BrainScreen, theme};

const MIN_BRAIN_WIDTH: f32 = 180.0;
const MAX_BRAIN_WIDTH: f32 = 560.0;
const DEFAULT_BRAIN_WIDTH: f32 = 272.0;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum BrainDock {
    #[default]
    Corner,
    PopOut,
    Hidden,
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum BrainCorner {
    TopLeft,
    TopRight,
    #[default]
    BottomLeft,
    BottomRight,
}

impl BrainCorner {
    pub(super) const ALL: [Self; 4] = [
        Self::TopLeft,
        Self::TopRight,
        Self::BottomLeft,
        Self::BottomRight,
    ];

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::TopLeft => "Top left",
            Self::TopRight => "Top right",
            Self::BottomLeft => "Bottom left",
            Self::BottomRight => "Bottom right",
        }
    }

    pub(super) fn next(self) -> Self {
        match self {
            Self::TopLeft => Self::TopRight,
            Self::TopRight => Self::BottomRight,
            Self::BottomRight => Self::BottomLeft,
            Self::BottomLeft => Self::TopLeft,
        }
    }
}

pub(super) struct BrainState {
    pub dock: BrainDock,
    pub corner: BrainCorner,
    pub width: f32,
    pub window_open: bool,
    pub resizing: Option<(Point<Pixels>, f32)>,
}

impl Default for BrainState {
    fn default() -> Self {
        Self {
            dock: BrainDock::Corner,
            corner: BrainCorner::BottomLeft,
            width: DEFAULT_BRAIN_WIDTH,
            window_open: false,
            resizing: None,
        }
    }
}

impl BrainState {
    pub(super) fn set_width(&mut self, width: f32) {
        self.width = width.clamp(MIN_BRAIN_WIDTH, MAX_BRAIN_WIDTH);
    }
}

struct BrainWindow {
    owner: WeakEntity<Hub>,
}

impl Render for BrainWindow {
    fn render(&mut self, w: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.owner
            .update(cx, |hub, cx| {
                if hub.brain.dock != BrainDock::PopOut {
                    hub.brain.window_open = false;
                    w.remove_window();
                    return div();
                }
                let p = Palette::new(hub.model.prefs.light, hub.model.prefs.accent);
                let active_id = hub.model.field.active;
                let frame = active_id.and_then(|id| {
                    let tab = hub.model.field.tabs.iter().find(|t| t.id == id)?;
                    let (image, height) = tab.replay.brain_screen.frame()?;
                    let interactive = matches!(&tab.source, Source::Simulation(_))
                        && matches!(&tab.data, Some(Data::Telemetry(d)) if d.streaming)
                        && tab.replay.follow_live;
                    Some((id, image, height, interactive))
                });
                let area = Rc::new(Cell::new(Bounds::<Pixels>::default()));
                let measure = area.clone();
                let header = div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .h(px(34.))
                    .px_3()
                    .bg(p.panel)
                    .border_b_1()
                    .border_color(p.border)
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .text_size(px(12.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .child(icon("chip", p.accent))
                            .child("V5 Brain"),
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
                            .text_size(px(11.))
                            .text_color(p.muted)
                            .hover(move |s| s.bg(p.raised).text_color(p.text))
                            .child(icon("dock", p.muted))
                            .child("Dock")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.brain.dock = BrainDock::Corner;
                                cx.notify();
                            })),
                    );
                let content = if let Some((id, image, height, interactive)) = frame {
                    let aspect = f32::from(DISPLAY_WIDTH) / f32::from(height);
                    let owner = cx.weak_entity();
                    div()
                        .flex_1()
                        .min_h_0()
                        .flex()
                        .items_center()
                        .justify_center()
                        .p_2()
                        .child(
                            div()
                                .id("brain-popout-screen")
                                .w_full()
                                .max_h_full()
                                .aspect_ratio(aspect)
                                .relative()
                                .rounded_sm()
                                .overflow_hidden()
                                .border_1()
                                .border_color(p.border)
                                .child(
                                    canvas(move |b, _, _| measure.set(b), |_, _, _, _| {})
                                        .absolute()
                                        .size_full(),
                                )
                                .child(img(image).size_full())
                                .when(interactive, |el| {
                                    el.cursor_pointer().on_click(move |e: &ClickEvent, _, cx| {
                                        let b = area.get();
                                        let pos = e.position() - b.origin;
                                        let uv = emath::pos2(
                                            pos.x / b.size.width,
                                            pos.y / b.size.height,
                                        );
                                        if let Some((x, y)) = BrainScreen::map_touch(uv, height) {
                                            owner
                                                .update(cx, |hub, cx| {
                                                    if let Some(tab) = hub.model.field.tab_mut(id) {
                                                        if let Source::Simulation(sim) = &tab.source
                                                        {
                                                            sim.touch(x, y);
                                                        }
                                                    }
                                                    cx.notify();
                                                })
                                                .ok();
                                        }
                                    })
                                }),
                        )
                } else {
                    div()
                        .flex_1()
                        .flex()
                        .items_center()
                        .justify_center()
                        .text_color(p.dim)
                        .text_size(px(12.))
                        .child("No V5 Brain screen data for this session")
                };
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
    pub(super) fn sync_brain_window(&mut self, cx: &mut Context<Self>) {
        if self.brain.dock != BrainDock::PopOut || self.brain.window_open {
            return;
        }
        self.brain.window_open = true;
        let owner = cx.weak_entity();
        let bounds = Bounds::centered(None, size(px(500.), px(320.)), cx);
        let open = cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(280.), px(190.))),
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
                    BrainWindow { owner }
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

    pub(super) fn brain_corner_overlay(
        &self,
        id: u64,
        p: Palette,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        if self.brain.dock != BrainDock::Corner {
            return None;
        }
        let tab = self.model.field.tabs.iter().find(|t| t.id == id)?;
        let (image, height) = tab.replay.brain_screen.frame()?;
        let interactive = matches!(&tab.source, Source::Simulation(_))
            && matches!(&tab.data, Some(Data::Telemetry(d)) if d.streaming)
            && tab.replay.follow_live;
        let width = self.brain.width;
        let aspect = f32::from(DISPLAY_WIDTH) / f32::from(height);
        let corner = self.brain.corner;
        let area = Rc::new(Cell::new(Bounds::<Pixels>::default()));
        let measure = area.clone();
        let mini = |el_id: &'static str, glyph: &'static str, tip: &'static str, act: fn(&mut Hub)| {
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
                .on_click(cx.listener(move |hub, _, _, cx| {
                    act(hub);
                    cx.notify();
                }))
        };
        let header = div()
            .flex()
            .items_center()
            .justify_between()
            .h(px(26.))
            .px_2()
            .bg(p.panel)
            .border_b_1()
            .border_color(p.border)
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_1p5()
                    .text_size(px(11.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.muted)
                    .child("V5 Brain"),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_0p5()
                    .child(mini("brain-dec", "minus", "Smaller", |h| {
                        let w = h.brain.width;
                        h.brain.set_width(w - 48.0);
                    }))
                    .child(mini("brain-inc", "plus", "Larger", |h| {
                        let w = h.brain.width;
                        h.brain.set_width(w + 48.0);
                    }))
                    .child(mini("brain-corner", "corner", "Move corner", |h| {
                        h.brain.corner = h.brain.corner.next();
                    }))
                    .child(mini("brain-pop", "popout", "Pop out window", |h| {
                        h.brain.dock = BrainDock::PopOut;
                    }))
                    .child(mini("brain-hide", "close", "Hide", |h| {
                        h.brain.dock = BrainDock::Hidden;
                    })),
            );
        let screen = div()
            .id(("brain-overlay-screen", id))
            .w_full()
            .aspect_ratio(aspect)
            .relative()
            .bg(rgb(0x000000))
            .child(
                canvas(move |b, _, _| measure.set(b), |_, _, _, _| {})
                    .absolute()
                    .size_full(),
            )
            .child(img(image).size_full())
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
        let resize_sign = if matches!(corner, BrainCorner::TopRight | BrainCorner::BottomRight) {
            -1.0_f32
        } else {
            1.0_f32
        };
        let grip = div()
            .id(("brain-resize", id))
            .w(px(14.))
            .h(px(14.))
            .cursor_ew_resize()
            .absolute()
            .when(matches!(corner, BrainCorner::TopLeft | BrainCorner::BottomLeft), |el| {
                el.right_0()
            })
            .when(matches!(corner, BrainCorner::TopRight | BrainCorner::BottomRight), |el| {
                el.left_0()
            })
            .when(matches!(corner, BrainCorner::TopLeft | BrainCorner::TopRight), |el| {
                el.bottom_0()
            })
            .when(matches!(corner, BrainCorner::BottomLeft | BrainCorner::BottomRight), |el| {
                el.top_0()
            })
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(move |hub, e: &MouseDownEvent, _, cx| {
                    cx.stop_propagation();
                    hub.brain.resizing = Some((e.position, hub.brain.width));
                }),
            );
        let card = div()
            .id(("brain-overlay", id))
            .absolute()
            .w(px(width))
            .rounded_lg()
            .border_1()
            .border_color(p.border)
            .bg(p.panel)
            .shadow_lg()
            .overflow_hidden()
            .occlude()
            .when(matches!(corner, BrainCorner::TopLeft), |el| el.top_3().left_3())
            .when(matches!(corner, BrainCorner::TopRight), |el| el.top_3().right_3())
            .when(matches!(corner, BrainCorner::BottomLeft), |el| el.bottom_3().left_3())
            .when(matches!(corner, BrainCorner::BottomRight), |el| el.bottom_3().right_3())
            .on_mouse_down(
                MouseButton::Right,
                cx.listener(|hub, e: &MouseDownEvent, w, cx| {
                    cx.stop_propagation();
                    hub.open_context_menu(e.position, hub.brain_menu_items(), w, cx);
                }),
            )
            .on_mouse_move(cx.listener(move |hub, e: &MouseMoveEvent, _, cx| {
                if let Some((start, initial)) = hub.brain.resizing {
                    if e.dragging() {
                        let dx = f32::from(e.position.x - start.x) * resize_sign;
                        hub.brain.set_width(initial + dx);
                        cx.notify();
                    } else {
                        hub.brain.resizing = None;
                    }
                }
            }))
            .on_mouse_up(
                MouseButton::Left,
                cx.listener(|hub, _, _, _| {
                    hub.brain.resizing = None;
                }),
            )
            .child(header)
            .child(div().relative().child(screen).child(grip));
        Some(card)
    }
}
