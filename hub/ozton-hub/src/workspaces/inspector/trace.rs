//! Tab 1: Chrome DevTools-style Ozton Execution & Call Waterfall.

use gpui::{prelude::*, *};
use gpui_component::{
    button::{Button, ButtonCustomVariant, ButtonVariants},
    input::{Input, InputState},
    Sizable,
};

use super::{
    profiler_model::{AutonFault, FaultSeverity},
    shared::{empty_state, filter_chip, format_duration, format_timestamp, seek_field, with_alpha},
    trace_model::{SpanStatus, TraceAnalysis, TraceLane, TraceSpan},
    LiveTraceSummary, TechInspectorWindow,
};
use crate::{
    shell::Hub,
    theme::{self, ui_px, Palette},
    ui::{icons::icon_sized, interactive},
};

const LABEL_COL_W: f32 = 228.0;

#[derive(Default)]
pub(super) struct TraceUiState {
    pub(super) selected_span: Option<usize>,
    pub(super) lane_filter: Option<TraceLane>,
    pub(super) filter_input: Option<Entity<InputState>>,
}

impl TraceUiState {
    pub(super) fn ensure_filter(
        &mut self,
        window: &mut Window,
        cx: &mut Context<TechInspectorWindow>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.filter_input {
            return input.clone();
        }
        let input =
            cx.new(|cx| InputState::new(window, cx).placeholder("Filter calls, routes, paths…"));
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        self.filter_input = Some(input.clone());
        input
    }

    pub(super) fn query(&self, cx: &App) -> String {
        self.filter_input
            .as_ref()
            .map(|i| i.read(cx).value().to_string())
            .unwrap_or_default()
    }
}

fn lane_color(lane: TraceLane, status: SpanStatus, p: Palette) -> Rgba {
    match status {
        SpanStatus::Failed => p.red,
        SpanStatus::Warning => p.yellow,
        _ => match lane {
            TraceLane::Mode => p.green,
            TraceLane::Route => p.accent,
            TraceLane::Motion => p.blue,
            TraceLane::Localization => rgb(0x26E6D9),
            TraceLane::Fallback => p.muted,
        },
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn render_trace_tab(
    trace: &TraceAnalysis,
    faults: &[AutonFault],
    t: f64,
    tab_id: Option<u64>,
    live_trace: Option<&LiveTraceSummary>,
    state: &mut TraceUiState,
    owner: WeakEntity<Hub>,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    window: &mut Window,
    cx: &mut Context<TechInspectorWindow>,
) -> Div {
    let filter_input = state.ensure_filter(window, cx);
    let query = filter_input.read(cx).value().trim().to_ascii_lowercase();
    let lane_filter = state.lane_filter;
    let selected_id = state.selected_span;

    let visible: Vec<&TraceSpan> = trace
        .spans
        .iter()
        .filter(|span| lane_filter.is_none_or(|f| span.lane == f))
        .filter(|span| {
            query.is_empty()
                || span.label.to_ascii_lowercase().contains(&query)
                || span.call.to_ascii_lowercase().contains(&query)
                || span
                    .outcome
                    .as_deref()
                    .is_some_and(|o| o.to_ascii_lowercase().contains(&query))
        })
        .collect();

    let duration = trace.duration_s.max(0.001);
    let cursor_frac = (t / duration).clamp(0.0, 1.0) as f32;

    // --- Top Filter Bar ---
    let lane_chips: Vec<AnyElement> = [
        (None, "All", p.accent),
        (Some(TraceLane::Mode), "Mode", p.green),
        (Some(TraceLane::Route), "Route", p.accent),
        (Some(TraceLane::Motion), "Motion", p.blue),
        (Some(TraceLane::Localization), "Localization", rgb(0x26E6D9)),
    ]
    .into_iter()
    .map(|(lane, label, color)| {
        let this = this_weak.clone();
        filter_chip(
            format!("trace-lane-{label}"),
            label,
            lane_filter == lane,
            color,
            p,
        )
        .on_click(move |_, _, cx| {
            this.update(cx, |win, cx| {
                win.trace_ui.lane_filter = lane;
                cx.notify();
            })
            .ok();
        })
        .into_any_element()
    })
    .collect();

    let toolbar = div()
        .flex()
        .flex_none()
        .items_center()
        .gap_2()
        .px_2p5()
        .py_1p5()
        .bg(p.panel)
        .border_b_1()
        .border_color(p.border)
        .child(
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .w(ui_px(210.))
                .h(ui_px(24.))
                .px_2()
                .rounded_sm()
                .bg(p.bg)
                .border_1()
                .border_color(p.border)
                .child(icon_sized("search", p.dim, 12.))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_size(ui_px(11.5))
                        .child(Input::new(&filter_input).appearance(false)),
                ),
        )
        .child(div().flex().items_center().gap_1().children(lane_chips))
        .child(div().flex_1())
        .child(
            div()
                .font_family(theme::mono_font())
                .text_size(ui_px(10.5))
                .text_color(p.dim)
                .child(format!("{} spans", visible.len())),
        );

    // --- Live Debug Trace Strip (only when Debug Trace is toggled on during live sim) ---
    let debug_strip = live_trace.map(|lt| {
        let rt_color = if lt.realtime_ratio < 0.85 {
            p.yellow
        } else {
            p.green
        };
        let over_color = if lt.overrun_ticks > 0 { p.red } else { p.dim };
        div()
            .flex()
            .flex_none()
            .items_center()
            .justify_between()
            .px_2p5()
            .py_1()
            .bg(with_alpha(p.accent, 0.08))
            .border_b_1()
            .border_color(with_alpha(p.accent, 0.35))
            .font_family(theme::mono_font())
            .text_size(ui_px(10.5))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_3()
                    .child(div().text_color(p.accent).child("DEBUG TRACE"))
                    .child(
                        div()
                            .text_color(p.text)
                            .child(format!("step {:.2} ms", lt.sim_step_us / 1000.0)),
                    )
                    .child(
                        div()
                            .text_color(rt_color)
                            .child(format!("rt {:.2}×", lt.realtime_ratio)),
                    )
                    .child(
                        div()
                            .text_color(over_color)
                            .child(format!("overruns {}", lt.overrun_ticks)),
                    )
                    .child(
                        div()
                            .text_color(p.muted)
                            .child(format!("ui {:.0} Hz", lt.ui_hz)),
                    ),
            )
            .child(
                div()
                    .text_color(p.dim)
                    .child(format!("+{} spans observed", lt.spans_observed)),
            )
    });

    // --- Fallback Info Notice ---
    let fallback_notice = (!trace.has_ozton_calls).then(|| {
        div()
            .flex()
            .flex_none()
            .items_center()
            .gap_1p5()
            .px_2p5()
            .py_1()
            .bg(p.bg)
            .border_b_1()
            .border_color(p.border)
            .text_size(ui_px(11.))
            .text_color(p.dim)
            .child(icon_sized("info", p.dim, 12.))
            .child("Link Ozton logging for call-level route & path traces")
    });

    // --- Timeline Ruler with Fault Markers & Click-to-Seek ---
    let fault_ticks: Vec<(f32, Rgba)> = faults
        .iter()
        .map(|f| {
            let frac = (f.timestamp_s / duration).clamp(0.0, 1.0) as f32;
            let col = match f.severity {
                FaultSeverity::Error => p.red,
                FaultSeverity::Warning => p.yellow,
            };
            (frac, col)
        })
        .collect();
    let ruler_bounds = std::rc::Rc::new(std::cell::Cell::new(Bounds::<Pixels>::default()));
    let ruler_bounds_click = ruler_bounds.clone();
    let owner_ruler = owner.clone();

    let ruler = div()
        .flex()
        .flex_none()
        .items_stretch()
        .h(ui_px(26.))
        .bg(p.panel)
        .border_b_1()
        .border_color(p.border)
        .child(
            div()
                .w(ui_px(LABEL_COL_W))
                .flex_none()
                .flex()
                .items_center()
                .justify_between()
                .px_2p5()
                .border_r_1()
                .border_color(p.border)
                .text_size(ui_px(10.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.dim)
                .child("CALL / SPAN")
                .child("TIME"),
        )
        .child(
            div()
                .id("trace-ruler")
                .flex_1()
                .min_w_0()
                .relative()
                .cursor_pointer()
                .on_mouse_down(MouseButton::Left, move |ev, _, cx| {
                    let b = ruler_bounds_click.get();
                    let w = f32::from(b.size.width);
                    if w > 1.0 {
                        let frac = ((f32::from(ev.position.x) - f32::from(b.left())) / w)
                            .clamp(0.0, 1.0) as f64;
                        seek_field(&owner_ruler, tab_id, frac * duration, cx);
                    }
                })
                .child(
                    canvas(
                        move |bounds, _, _| {
                            ruler_bounds.set(bounds);
                            bounds
                        },
                        move |bounds, _, window, _| {
                            let w = f32::from(bounds.size.width);
                            let h = f32::from(bounds.size.height);
                            for i in 0..=4 {
                                let frac = i as f32 * 0.25;
                                let x = bounds.left() + px(frac * w);
                                window.paint_quad(fill(
                                    Bounds::new(
                                        point(x, bounds.bottom() - px(6.0)),
                                        size(px(1.0), px(6.0)),
                                    ),
                                    p.border,
                                ));
                            }
                            for &(frac, col) in &fault_ticks {
                                let x = bounds.left() + px(frac * w);
                                window.paint_quad(fill(
                                    Bounds::new(
                                        point(x - px(1.5), bounds.top() + px(2.0)),
                                        size(px(3.0), px(7.0)),
                                    ),
                                    col,
                                ));
                            }
                            let cx = bounds.left() + px(cursor_frac * w);
                            window.paint_quad(fill(
                                Bounds::new(
                                    point(cx - px(0.5), bounds.top()),
                                    size(px(1.5), px(h)),
                                ),
                                p.accent,
                            ));
                        },
                    )
                    .size_full(),
                )
                .child(
                    div()
                        .absolute()
                        .inset_0()
                        .px_1p5()
                        .flex()
                        .items_end()
                        .justify_between()
                        .pb_0p5()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(9.5))
                        .text_color(p.dim)
                        .child("0.0s")
                        .child(format!("{:.1}s", duration * 0.25))
                        .child(format!("{:.1}s", duration * 0.5))
                        .child(format!("{:.1}s", duration * 0.75))
                        .child(format!("{duration:.1}s")),
                ),
        );

    // --- Waterfall Rows ---
    let waterfall_body: AnyElement = if visible.is_empty() {
        empty_state(
            "No matching trace spans",
            "Clear the filter or run a session with Ozton logging enabled.",
            p,
        )
        .into_any_element()
    } else {
        let rows: Vec<AnyElement> = visible
            .iter()
            .map(|span| {
                let is_selected = selected_id == Some(span.id);
                let col = lane_color(span.lane, span.status, p);
                let start_frac = (span.start_s / duration).clamp(0.0, 1.0) as f32;
                let end_frac = (span.end_s / duration).clamp(start_frac as f64, 1.0) as f32;
                let width_frac = (end_frac - start_frac).max(0.004);
                let span_id = span.id;
                let this = this_weak.clone();
                let dur_label = format_duration(span.duration_s());
                let is_warn_or_fail =
                    matches!(span.status, SpanStatus::Warning | SpanStatus::Failed);

                interactive(div().id(("trace-span", span_id)), p)
                    .flex()
                    .items_stretch()
                    .h(ui_px(26.))
                    .border_b_1()
                    .border_color(with_alpha(p.border, 0.55))
                    .bg(if is_selected {
                        with_alpha(p.accent, 0.14)
                    } else {
                        rgba(0)
                    })
                    .hover(move |s| {
                        s.bg(if is_selected {
                            with_alpha(p.accent, 0.18)
                        } else {
                            p.raised
                        })
                    })
                    .on_click(move |_, _, cx| {
                        this.update(cx, |win, cx| {
                            win.trace_ui.selected_span = Some(span_id);
                            cx.notify();
                        })
                        .ok();
                    })
                    .child(
                        div()
                            .w(ui_px(LABEL_COL_W))
                            .flex_none()
                            .flex()
                            .items_center()
                            .justify_between()
                            .gap_1p5()
                            .px_2()
                            .border_r_1()
                            .border_color(p.border)
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_1p5()
                                    .min_w_0()
                                    .flex_1()
                                    .child(
                                        div()
                                            .w(ui_px(3.))
                                            .h(ui_px(13.))
                                            .rounded_xs()
                                            .bg(col)
                                            .flex_none(),
                                    )
                                    .child(
                                        div()
                                            .text_size(ui_px(11.5))
                                            .text_color(if is_warn_or_fail { col } else { p.text })
                                            .truncate()
                                            .child(span.label.clone()),
                                    ),
                            )
                            .child(
                                div()
                                    .flex_none()
                                    .font_family(theme::mono_font())
                                    .text_size(ui_px(10.))
                                    .text_color(p.dim)
                                    .child(dur_label),
                            ),
                    )
                    .child(
                        div().flex_1().min_w_0().relative().child(
                            canvas(
                                |_, _, _| (),
                                move |bounds, _, window, _| {
                                    let w = f32::from(bounds.size.width);
                                    let h = f32::from(bounds.size.height);
                                    for frac in [0.25_f32, 0.5, 0.75] {
                                        let gx = bounds.left() + px(frac * w);
                                        window.paint_quad(fill(
                                            Bounds::new(
                                                point(gx, bounds.top()),
                                                size(px(1.0), px(h)),
                                            ),
                                            with_alpha(p.border, 0.35),
                                        ));
                                    }
                                    let bx = bounds.left() + px(start_frac * w);
                                    let bw = (width_frac * w).max(4.0);
                                    let bar_h = 12.0;
                                    let by = bounds.top() + px((h - bar_h) * 0.5);
                                    window.paint_quad(fill(
                                        Bounds::new(point(bx, by), size(px(bw), px(bar_h))),
                                        with_alpha(col, if is_selected { 0.95 } else { 0.72 }),
                                    ));
                                    let cx = bounds.left() + px(cursor_frac * w);
                                    window.paint_quad(fill(
                                        Bounds::new(
                                            point(cx - px(0.5), bounds.top()),
                                            size(px(1.0), px(h)),
                                        ),
                                        with_alpha(p.accent, 0.75),
                                    ));
                                },
                            )
                            .size_full(),
                        ),
                    )
                    .into_any_element()
            })
            .collect();

        div()
            .id("trace-waterfall-scroll")
            .flex_1()
            .min_h_0()
            .overflow_y_scroll()
            .flex()
            .flex_col()
            .children(rows)
            .into_any_element()
    };

    // --- Bottom Call Detail Drawer ---
    let selected_span = selected_id.and_then(|id| trace.spans.get(id));
    let drawer =
        selected_span.map(|span| render_detail_drawer(span, tab_id, owner, this_weak, p, cx));

    div()
        .flex_1()
        .min_h_0()
        .min_w_0()
        .flex()
        .flex_col()
        .child(toolbar)
        .children(debug_strip)
        .children(fallback_notice)
        .child(ruler)
        .child(waterfall_body)
        .children(drawer)
}

fn render_detail_drawer(
    span: &TraceSpan,
    tab_id: Option<u64>,
    owner: WeakEntity<Hub>,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    cx: &App,
) -> Div {
    let col = lane_color(span.lane, span.status, p);
    let jump_t = span.start_s;
    let m = &span.metrics;

    let mut kv: Vec<(String, String, Rgba)> = vec![
        ("Call".into(), span.call.clone(), p.text),
        ("Lane".into(), span.lane.label().into(), col),
        (
            "Range".into(),
            format!(
                "{} → {} ({})",
                format_timestamp(span.start_s),
                format_timestamp(span.end_s),
                format_duration(span.duration_s())
            ),
            p.text,
        ),
        (
            "Status".into(),
            span.outcome
                .clone()
                .unwrap_or_else(|| span.status.label().into()),
            col,
        ),
    ];

    if let Some(id) = m.path_id {
        kv.push(("Path ID".into(), format!("#{id}"), p.accent));
    }
    if let Some(duration) = m.planned_duration_s {
        kv.push((
            "Planned Duration".into(),
            format!("{duration:.2} s"),
            p.text,
        ));
    }
    if let (Some(len), Some(prog)) = (m.planned_length_m, m.final_progress_m) {
        let pct = if len > 1e-4 {
            (prog / len * 100.0).clamp(0.0, 100.0)
        } else {
            0.0
        };
        kv.push((
            "Progress / Length".into(),
            format!("{prog:.3} / {len:.3} m ({pct:.0}%)"),
            p.text,
        ));
    } else if let Some(len) = m.planned_length_m {
        kv.push(("Planned Length".into(), format!("{len:.3} m"), p.text));
    }
    if m.planned_peak_speed_mps.is_some() || m.actual_peak_speed_mps.is_some() {
        let plan_s = m
            .planned_peak_speed_mps
            .map_or("—".into(), |v| format!("{v:.2}"));
        let act_s = m
            .actual_peak_speed_mps
            .map_or("—".into(), |v| format!("{v:.2}"));
        kv.push((
            "Peak Speed (plan / act)".into(),
            format!("{plan_s} / {act_s} m/s"),
            p.text,
        ));
    }
    if let Some(ct) = m.peak_cross_track_mm {
        let c = if ct > 100.0 {
            p.red
        } else if ct > 50.0 {
            p.yellow
        } else {
            p.text
        };
        kv.push(("Peak Cross-Track Err".into(), format!("{ct:.1} mm"), c));
    }
    if let Some(hd) = m.peak_heading_err_deg {
        let c = if hd > 20.0 {
            p.red
        } else if hd > 10.0 {
            p.yellow
        } else {
            p.text
        };
        kv.push(("Peak Heading Err".into(), format!("{hd:.1}°"), c));
    }
    if let Some(fe) = m.final_error_mm {
        kv.push(("Final Pos Err".into(), format!("{fe:.1} mm"), p.text));
    }
    if m.path_id.is_some() {
        let sat_col = if m.motor_sat_count > 0 {
            p.yellow
        } else {
            p.dim
        };
        kv.push((
            "Motor Saturations".into(),
            m.motor_sat_count.to_string(),
            sat_col,
        ));
    }
    if let Some(delta) = m.loc_error_delta_mm {
        let c = if delta.abs() > 40.0 { p.yellow } else { p.text };
        kv.push(("Loc Error Delta".into(), format!("{delta:+.1} mm"), c));
    }
    for (k, v) in &m.details {
        kv.push((k.clone(), v.clone(), p.muted));
    }

    let cells: Vec<AnyElement> = kv
        .into_iter()
        .map(|(k, v, c)| {
            div()
                .w(relative(0.49))
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .py_0p5()
                .px_2()
                .border_b_1()
                .border_color(with_alpha(p.border, 0.45))
                .child(
                    div()
                        .text_size(ui_px(11.))
                        .text_color(p.dim)
                        .truncate()
                        .child(k),
                )
                .child(
                    div()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(11.))
                        .text_color(c)
                        .truncate()
                        .child(v),
                )
                .into_any_element()
        })
        .collect();

    div()
        .flex_none()
        .h(ui_px(184.))
        .bg(p.panel)
        .border_t_1()
        .border_color(p.border)
        .flex()
        .flex_col()
        .child(
            div()
                .flex()
                .flex_none()
                .items_center()
                .justify_between()
                .px_2p5()
                .h(ui_px(30.))
                .border_b_1()
                .border_color(p.border)
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .min_w_0()
                        .child(div().size(ui_px(7.)).rounded_full().bg(col).flex_none())
                        .child(
                            div()
                                .text_size(ui_px(11.5))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .truncate()
                                .child(span.label.clone()),
                        )
                        .child(
                            div()
                                .font_family(theme::mono_font())
                                .text_size(ui_px(10.5))
                                .text_color(p.dim)
                                .child(format_timestamp(span.start_s)),
                        ),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .child(
                            Button::new("trace-jump-ts")
                                .small()
                                .compact()
                                .custom(
                                    ButtonCustomVariant::new(cx)
                                        .color(p.raised.into())
                                        .foreground(p.text.into())
                                        .hover_foreground(p.text.into())
                                        .hover(p.raised.blend(p.text.opacity(0.08)).into())
                                        .active(p.raised.blend(p.text.opacity(0.14)).into()),
                                )
                                .border_1()
                                .border_color(p.border)
                                .accessibility_label("Jump to timestamp")
                                .tooltip("Jump Field playhead to the start of this span")
                                .child(icon_sized("arrow_right", p.muted, 13.))
                                .child("Jump to timestamp")
                                .on_click(move |_, _, cx| {
                                    seek_field(&owner, tab_id, jump_t, cx);
                                }),
                        )
                        .child(
                            Button::new("trace-close-drawer")
                                .small()
                                .compact()
                                .w(ui_px(26.))
                                .h(ui_px(26.))
                                .px_0()
                                .custom(
                                    ButtonCustomVariant::new(cx)
                                        .color(rgba(0).into())
                                        .foreground(p.muted.into())
                                        .hover_foreground(p.text.into())
                                        .hover(p.raised.into())
                                        .active(p.raised.blend(p.text.opacity(0.08)).into()),
                                )
                                .accessibility_label("Close detail drawer")
                                .tooltip("Close detail drawer")
                                .child(icon_sized("close", p.muted, 13.))
                                .on_click(move |_, _, cx| {
                                    this_weak
                                        .update(cx, |win, cx| {
                                            win.trace_ui.selected_span = None;
                                            cx.notify();
                                        })
                                        .ok();
                                }),
                        ),
                ),
        )
        .child(
            div()
                .id("trace-drawer-scroll")
                .flex_1()
                .min_h_0()
                .overflow_y_scroll()
                .p_2()
                .flex()
                .flex_wrap()
                .content_start()
                .gap_x_2()
                .children(cells),
        )
}
