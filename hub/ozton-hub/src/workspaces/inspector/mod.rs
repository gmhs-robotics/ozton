//! Pop-out technical Robot Inspector window with graphs, KPI cards, and a rendered field view.
mod charts;
mod tabs;
const PREVIEW_TARGET: u64 = u64::MAX - 3;

use gpui::{prelude::*, *};

use crate::{
    shell::{is_system_light, Hub},
    theme::{self, ui_px, Palette},
    ui::{icons::icon, rail},
    workspaces::field::{Data, Source},
};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum InspectorTab {
    #[default]
    Overview,
    Hardware,
    Motion,
    Log,
}

impl InspectorTab {
    const ALL: [(Self, &'static str, &'static str); 4] = [
        (Self::Overview, "stats", "Overview"),
        (Self::Hardware, "chip", "Hardware"),
        (Self::Motion, "pulse", "Motion"),
        (Self::Log, "list", "Log"),
    ];

    fn from_index(idx: usize) -> Self {
        Self::ALL.get(idx).map_or(Self::Overview, |t| t.0)
    }

    fn index(self) -> usize {
        self as usize
    }

    fn title(self) -> &'static str {
        Self::ALL[self as usize].2
    }
}

struct TechInspectorWindow {
    owner: WeakEntity<Hub>,
    tab: InspectorTab,
}

pub(crate) fn badge(label: impl Into<String>, color: Rgba) -> Div {
    div()
        .px_1p5()
        .py_0p5()
        .rounded_sm()
        .border_1()
        .border_color(charts::with_alpha(color, 0.45))
        .bg(charts::with_alpha(color, 0.14))
        .font_family(theme::mono_font())
        .text_size(ui_px(9.))
        .font_weight(FontWeight::BOLD)
        .text_color(color)
        .child(label.into())
}

pub(crate) fn kv_row(
    label: impl Into<String>,
    value: impl Into<String>,
    p: Palette,
    color: Rgba,
) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_3()
        .py_1()
        .border_b_1()
        .border_color(charts::with_alpha(p.border, 0.55))
        .child(
            div()
                .text_size(ui_px(11.))
                .text_color(p.dim)
                .child(label.into()),
        )
        .child(
            div()
                .font_family(theme::mono_font())
                .text_size(ui_px(11.))
                .font_weight(FontWeight::MEDIUM)
                .text_color(color)
                .child(value.into()),
        )
}

pub(crate) fn kpi_tile(
    label: &'static str,
    value: String,
    unit: &'static str,
    accent: Rgba,
    subtitle: Option<String>,
    visual: Option<Div>,
    p: Palette,
) -> Div {
    div()
        .flex_1()
        .min_w_0()
        .p_2p5()
        .rounded_lg()
        .border_1()
        .border_color(p.border)
        .bg(p.panel)
        .flex()
        .flex_col()
        .gap_1()
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .child(
                    div()
                        .text_size(ui_px(10.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.dim)
                        .child(label),
                )
                .child(div().size(ui_px(6.)).rounded_full().bg(accent)),
        )
        .child(
            div()
                .flex()
                .items_baseline()
                .gap_1()
                .child(
                    div()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(20.))
                        .font_weight(FontWeight::BOLD)
                        .text_color(p.text)
                        .line_height(ui_px(22.))
                        .child(value),
                )
                .child(div().text_size(ui_px(10.)).text_color(p.dim).child(unit)),
        )
        .when_some(subtitle, |el, sub| {
            el.child(
                div()
                    .font_family(theme::mono_font())
                    .text_size(ui_px(10.))
                    .text_color(p.muted)
                    .truncate()
                    .child(sub),
            )
        })
        .when_some(visual, |el, vis| el.child(vis))
}

pub(crate) fn card(title: &'static str, p: Palette, body: Vec<AnyElement>) -> Div {
    div()
        .flex()
        .flex_col()
        .rounded_lg()
        .border_1()
        .border_color(p.border)
        .bg(p.panel)
        .overflow_hidden()
        .child(
            div()
                .px_3()
                .py_1p5()
                .border_b_1()
                .border_color(p.border)
                .bg(charts::with_alpha(p.raised, 0.55))
                .text_size(ui_px(10.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.accent)
                .child(title),
        )
        .child(div().flex().flex_col().p_3().gap_2().children(body))
}

impl Render for TechInspectorWindow {
    fn render(&mut self, w: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let active_tab = self.tab;
        let this_weak = cx.weak_entity();
        self.owner
            .update(cx, |hub, _cx| {
                w.set_rem_size(crate::theme::ui_rem_size(hub.model.prefs.ui_scale()));
                let p = hub
                    .model
                    .prefs
                    .resolve_palette(&mut hub.model.themes, is_system_light(w));
                let current_id = hub.model.field.active;
                let tab =
                    current_id.and_then(|id| hub.model.field.tabs.iter().find(|t| t.id == id));
                let title = tab.map_or("No active session".to_owned(), |t| t.title());
                let t = tab.map_or(0.0, |t| t.replay.t);
                let (session, score, streaming) =
                    tab.map_or((None, None, false), |t| match &t.data {
                        Some(Data::Telemetry(d)) => {
                            (d.session.clone(), d.score(&t.replay), d.streaming)
                        }
                        _ => (None, None, false),
                    });
                let sim = tab.and_then(|t| match &t.source {
                    Source::Simulation(s) => Some(s.as_ref()),
                    _ => None,
                });

                let rail_items: Vec<rail::RailItem> = InspectorTab::ALL
                    .iter()
                    .map(|(_, glyph, label)| rail::RailItem::new(glyph, label))
                    .collect();
                let side_rail = rail::vertical_rail(
                    "tech-insp-rail",
                    &rail_items,
                    active_tab.index(),
                    p,
                    _cx,
                    {
                        let this_weak = this_weak.clone();
                        move |_, idx, _, cx| {
                            this_weak
                                .update(cx, |this, cx| {
                                    this.tab = InspectorTab::from_index(idx);
                                    cx.notify();
                                })
                                .ok();
                        }
                    },
                );

                let sections = if let Some(s) = &session {
                    match active_tab {
                        InspectorTab::Overview => {
                            let preview = tab.and_then(|tab| {
                                hub.inspector_preview.inspector(
                                    tab,
                                    p,
                                    &mut hub.scenes,
                                    PREVIEW_TARGET,
                                    _cx,
                                )
                            });
                            tabs::overview_tab(s, t, score.as_ref(), sim, preview, p)
                        }
                        InspectorTab::Hardware => tabs::hardware_tab(s, t, sim, p),
                        InspectorTab::Motion => tabs::motion_tab(s, t, p),
                        InspectorTab::Log => tabs::log_tab(s, t, current_id, self.owner.clone(), p),
                    }
                } else {
                    vec![div()
                        .p_6()
                        .rounded_lg()
                        .border_1()
                        .border_color(p.border)
                        .bg(p.panel)
                        .flex()
                        .flex_col()
                        .items_center()
                        .gap_1()
                        .child(
                            div()
                                .text_size(ui_px(13.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.muted)
                                .child("No telemetry active"),
                        )
                        .child(
                            div().text_size(ui_px(12.)).text_color(p.dim).child(
                                "Start a simulation or open a recording to view live graphs.",
                            ),
                        )
                        .into_any_element()]
                };

                div()
                    .size_full()
                    .flex()
                    .flex_col()
                    .bg(p.bg)
                    .text_color(p.text)
                    .font_family(theme::ui_font())
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .px_3()
                            .h(ui_px(40.))
                            .bg(p.panel)
                            .border_b_1()
                            .border_color(p.border)
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .text_size(ui_px(13.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .child(icon("stats", p.accent))
                                    .child(active_tab.title())
                                    .child(badge(
                                        if streaming { "LIVE" } else { "REPLAY" },
                                        if streaming { p.green } else { p.muted },
                                    )),
                            )
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .child(badge(format!("{t:.2}s"), p.accent))
                                    .child(
                                        div()
                                            .text_size(ui_px(11.))
                                            .text_color(p.dim)
                                            .truncate()
                                            .max_w(ui_px(180.))
                                            .child(title),
                                    ),
                            ),
                    )
                    .child(
                        div()
                            .flex()
                            .flex_1()
                            .min_h_0()
                            .min_w_0()
                            .child(side_rail)
                            .child(
                                div()
                                    .id("tech-insp-scroll")
                                    .flex_1()
                                    .min_h_0()
                                    .min_w_0()
                                    .overflow_y_scroll()
                                    .p_3()
                                    .flex()
                                    .flex_col()
                                    .gap_3()
                                    .children(sections),
                            ),
                    )
            })
            .unwrap_or_else(|_| {
                w.remove_window();
                div()
            })
    }
}

impl Hub {
    pub(crate) fn open_tech_inspector(&mut self, cx: &mut Context<Self>) {
        if self.inspector_window_open {
            return;
        }
        self.inspector_window_open = true;
        let owner = cx.weak_entity();
        let bounds = Bounds::centered(None, size(px(560.), px(760.)), cx);
        let open = cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(380.), px(440.))),
                ..Default::default()
            },
            move |window, cx| {
                window.set_window_title("Robot Inspector");
                let weak = owner.clone();
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, |hub, cx| {
                        hub.inspector_window_open = false;
                        hub.inspector_preview.clear(PREVIEW_TARGET, &hub.scenes, cx);
                        cx.notify();
                    })
                    .ok();
                    true
                });
                cx.new(|cx| {
                    if let Some(parent) = owner.upgrade() {
                        cx.observe(&parent, |_, _, cx| cx.notify()).detach();
                    }
                    TechInspectorWindow {
                        owner,
                        tab: InspectorTab::Overview,
                    }
                })
            },
        );
        cx.spawn(async move |weak, cx| {
            if let Err(error) = open.await {
                weak.update(cx, |hub, cx| {
                    hub.inspector_window_open = false;
                    hub.inspector_preview.clear(PREVIEW_TARGET, &hub.scenes, cx);
                    hub.model.fail(error);
                    cx.notify();
                })
                .ok();
            }
        })
        .detach();
    }
}
