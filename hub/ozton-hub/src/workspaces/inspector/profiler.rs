//! Tab 4: Timing Profiler (10ms tick budget) & Automated Auton Fault Diagnostics.

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::{
    profiler_model::{AutonFault, FaultSeverity, ProfileStageRow},
    shared::{empty_state, filter_chip, format_timestamp, section_header, seek_field, with_alpha},
    trace_model::TraceAnalysis,
    InspectorTab, LiveTraceSummary, TechInspectorWindow,
};
use crate::{
    shell::Hub,
    sim::{SimStatus, SimView},
    theme::{self, ui_px, Palette},
    ui::{icons::icon_sized, interactive},
};

#[derive(Default)]
pub(super) struct ProfilerUiState {
    pub(super) filter_input: Option<Entity<InputState>>,
    pub(super) severity_filter: Option<FaultSeverity>,
    pub(super) highlight_faults: bool,
}

impl ProfilerUiState {
    pub(super) fn ensure_filter(
        &mut self,
        window: &mut Window,
        cx: &mut Context<TechInspectorWindow>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.filter_input {
            return input.clone();
        }
        let input =
            cx.new(|cx| InputState::new(window, cx).placeholder("Filter stages or faults…"));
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

#[allow(clippy::too_many_arguments)]
pub(super) fn render_profiler_tab(
    stages: &[ProfileStageRow],
    faults: &[AutonFault],
    trace: &TraceAnalysis,
    sim: Option<&SimStatus>,
    sim_view: Option<&SimView>,
    live_trace: Option<&LiveTraceSummary>,
    tab_id: Option<u64>,
    state: &mut ProfilerUiState,
    owner: WeakEntity<Hub>,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    window: &mut Window,
    cx: &mut Context<TechInspectorWindow>,
) -> Div {
    let filter_input = state.ensure_filter(window, cx);
    let query = filter_input.read(cx).value().trim().to_ascii_lowercase();
    let sev_filter = state.severity_filter;
    let highlight_faults = state.highlight_faults;

    let visible_stages: Vec<&ProfileStageRow> = stages
        .iter()
        .filter(|r| query.is_empty() || r.stage.to_ascii_lowercase().contains(&query))
        .collect();

    let visible_faults: Vec<&AutonFault> = faults
        .iter()
        .filter(|f| sev_filter.is_none_or(|s| f.severity == s))
        .filter(|f| {
            query.is_empty()
                || f.title.to_ascii_lowercase().contains(&query)
                || f.detail.to_ascii_lowercase().contains(&query)
                || f.kind.label().to_ascii_lowercase().contains(&query)
                || f.source_stream.to_ascii_lowercase().contains(&query)
        })
        .collect();

    let err_count = faults
        .iter()
        .filter(|f| f.severity == FaultSeverity::Error)
        .count();
    let warn_count = faults
        .iter()
        .filter(|f| f.severity == FaultSeverity::Warning)
        .count();

    // --- Top Filter Bar ---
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
        .child({
            let this = this_weak.clone();
            filter_chip(
                "prof-sev-all",
                format!("All Faults ({})", faults.len()),
                sev_filter.is_none(),
                p.accent,
                p,
            )
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.profiler_ui.severity_filter = None;
                    cx.notify();
                })
                .ok();
            })
        })
        .child({
            let this = this_weak.clone();
            filter_chip(
                "prof-sev-err",
                format!("Errors ({err_count})"),
                sev_filter == Some(FaultSeverity::Error),
                p.red,
                p,
            )
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.profiler_ui.severity_filter = Some(FaultSeverity::Error);
                    cx.notify();
                })
                .ok();
            })
        })
        .child({
            let this = this_weak.clone();
            filter_chip(
                "prof-sev-warn",
                format!("Warnings ({warn_count})"),
                sev_filter == Some(FaultSeverity::Warning),
                p.yellow,
                p,
            )
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.profiler_ui.severity_filter = Some(FaultSeverity::Warning);
                    cx.notify();
                })
                .ok();
            })
        });

    // --- Live Simulation Performance Strip ---
    let live_sim_strip = sim.and_then(|status| {
        let stats = status.stats.as_ref()?;
        let rt_col = if stats.realtime_ratio < 0.85 {
            p.yellow
        } else {
            p.green
        };
        let step_ms = stats.sim_step_us / 1000.0;
        let step_col = if step_ms > 10.0 {
            p.red
        } else if step_ms > 7.0 {
            p.yellow
        } else {
            p.text
        };
        Some(
            div()
                .flex()
                .flex_none()
                .items_center()
                .flex_wrap()
                .gap_4()
                .px_2p5()
                .py_1p5()
                .bg(p.bg)
                .border_b_1()
                .border_color(p.border)
                .font_family(theme::mono_font())
                .text_size(ui_px(10.5))
                .child(metric_inline(
                    "Realtime",
                    format!("{:.2}×", stats.realtime_ratio),
                    rt_col,
                    p,
                ))
                .child(metric_inline(
                    "Sim Step",
                    format!("{step_ms:.2} ms"),
                    step_col,
                    p,
                ))
                .when(stats.memory_rss_kib > 0, |el| {
                    el.child(metric_inline(
                        "Host CPU",
                        format!("{:.0}%", stats.cpu_usage_pct),
                        p.text,
                        p,
                    ))
                    .child(metric_inline(
                        "Host RAM",
                        format!("{:.1} MiB", stats.memory_rss_kib as f64 / 1024.0),
                        p.muted,
                        p,
                    ))
                })
                .when_some(sim_view, |el, v| {
                    el.child(metric_inline(
                        "Telemetry",
                        format!("{} rows ({:.0} KiB)", v.rows, v.bytes as f64 / 1024.0),
                        p.dim,
                        p,
                    ))
                })
                .when_some(live_trace, |el, lt| {
                    el.child(metric_inline(
                        "Slow sim updates",
                        lt.overrun_ticks.to_string(),
                        if lt.overrun_ticks > 0 { p.red } else { p.green },
                        p,
                    ))
                }),
        )
    });

    // --- Section A: Timing Profiler Table ---
    let timing_table: AnyElement = if visible_stages.is_empty() {
        div()
            .px_3()
            .py_3()
            .border_b_1()
            .border_color(p.border)
            .text_size(ui_px(11.))
            .text_color(p.dim)
            .child("No complete PROFILE summaries or path intervals available.")
            .into_any_element()
    } else {
        let rows: Vec<AnyElement> = visible_stages
            .iter()
            .map(|r| {
                let bar_col = if r.budget_pct > 100.0 {
                    p.red
                } else if r.budget_pct > 70.0 {
                    p.yellow
                } else {
                    p.accent
                };
                let max_col = if r.max_ms > 10.0 {
                    p.red
                } else if r.max_ms > 7.0 {
                    p.yellow
                } else {
                    p.text
                };
                let bar_frac = (r.budget_pct / 100.0).clamp(0.0, 1.0) as f32;
                div()
                    .flex()
                    .items_center()
                    .h(ui_px(25.))
                    .px_2p5()
                    .border_b_1()
                    .border_color(with_alpha(p.border, 0.45))
                    .font_family(theme::mono_font())
                    .text_size(ui_px(11.))
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .pr_2()
                            .text_color(p.text)
                            .truncate()
                            .child(match r.windows {
                                Some(n) => format!("{} · {n} windows", r.stage),
                                None => "Path intervals".to_owned(),
                            }),
                    )
                    .child(
                        div()
                            .w(ui_px(64.))
                            .text_color(p.muted)
                            .child(r.samples.to_string()),
                    )
                    .child(
                        div()
                            .w(ui_px(68.))
                            .text_color(p.text)
                            .child(format!("{:.2}", r.avg_ms)),
                    )
                    .child(
                        div()
                            .w(ui_px(68.))
                            .text_color(if r.budget_pct > 70.0 { bar_col } else { p.text })
                            .child(format!(
                                "{:.2}{}",
                                r.p95_ms,
                                if r.windows.is_some() { "*" } else { "" }
                            )),
                    )
                    .child(
                        div()
                            .w(ui_px(68.))
                            .text_color(max_col)
                            .child(format!("{:.2}", r.max_ms)),
                    )
                    .child(div().w(ui_px(118.)).text_color(p.muted).child(
                        match (r.windows, r.deadline) {
                            (None, _) => format!("{} > 10 ms", r.over_budget),
                            (_, Some((lo, hi))) if lo == hi => {
                                format!("{} > {:.2} ms", r.over_budget, lo as f64 / 1000.)
                            }
                            (_, Some(_)) => format!("{} · varies", r.over_budget),
                            _ => format!("{} · unknown", r.over_budget),
                        },
                    ))
                    .child(
                        div()
                            .w(ui_px(142.))
                            .flex()
                            .items_center()
                            .gap_2()
                            .child(
                                div()
                                    .flex_1()
                                    .h(ui_px(6.))
                                    .rounded_xs()
                                    .bg(p.raised)
                                    .overflow_hidden()
                                    .child(div().h_full().w(relative(bar_frac)).bg(bar_col)),
                            )
                            .child(
                                div()
                                    .w(ui_px(44.))
                                    .text_right()
                                    .text_color(if r.budget_pct > 70.0 {
                                        bar_col
                                    } else {
                                        p.muted
                                    })
                                    .child(format!("{:.0}%", r.budget_pct)),
                            ),
                    )
                    .into_any_element()
            })
            .collect();

        div()
            .flex()
            .flex_col()
            .border_b_1()
            .border_color(p.border)
            .child(
                div()
                    .flex()
                    .items_center()
                    .h(ui_px(21.))
                    .px_2p5()
                    .bg(with_alpha(p.raised, 0.55))
                    .border_b_1()
                    .border_color(p.border)
                    .font_family(theme::mono_font())
                    .text_size(ui_px(9.5))
                    .text_color(p.dim)
                    .child(div().flex_1().child("STAGE / STREAM"))
                    .child(div().w(ui_px(64.)).child("SAMPLES"))
                    .child(div().w(ui_px(68.)).child("AVG (ms)"))
                    .child(div().w(ui_px(68.)).child("P95 (ms)"))
                    .child(div().w(ui_px(68.)).child("MAX (ms)"))
                    .child(div().w(ui_px(118.)).child("OVER / LIMIT"))
                    .child(div().w(ui_px(142.)).child("% OF NOMINAL 10 ms")),
            )
            .children(rows)
            .child(div().px_2p5().py_1().text_color(p.muted).text_size(ui_px(11.)).child("* P95 of window P95 upper bounds, weighted equally. Stage limits come from firmware. Path intervals use raw samples, a 10 ms reference and a 15 ms warning threshold."))
            .into_any_element()
    };

    // --- Section B: Auton Fault Diagnostics ---
    let fault_rows: AnyElement = if visible_faults.is_empty() {
        empty_state(
            if faults.is_empty() {
                "No autonomous or hardware faults detected"
            } else {
                "No faults match the active filter"
            },
            "Monitors motor current/temp, path failures, cross-track/heading error, localization jumps/divergence, slip, collisions, port errors, and loop overruns.",
            p,
        )
        .into_any_element()
    } else {
        let rows: Vec<AnyElement> = visible_faults
            .iter()
            .enumerate()
            .map(|(i, fault)| {
                let col = match fault.severity {
                    FaultSeverity::Error => p.red,
                    FaultSeverity::Warning => p.yellow,
                };
                let ts = fault.timestamp_s;
                let span_id = trace.span_for_timestamp(ts);
                let owner_jump = owner.clone();
                let this_jump = this_weak.clone();

                interactive(div().id(("prof-fault", i)), p)
                    .flex()
                    .items_center()
                    .gap_2()
                    .px_2p5()
                    .py_1p5()
                    .border_b_1()
                    .border_color(with_alpha(p.border, 0.45))
                    .bg(with_alpha(col, 0.05))
                    .hover(move |s| s.bg(with_alpha(col, 0.12)))
                    .on_click(move |_, window, cx| {
                        seek_field(&owner_jump, tab_id, ts, window, cx);
                        this_jump
                            .update(cx, |win, cx| {
                                win.tab = InspectorTab::Trace;
                                win.trace_ui.selected_span = span_id;
                                win.profiler_ui.highlight_faults = false;
                                cx.notify();
                            })
                            .ok();
                    })
                    .child(
                        div()
                            .w(ui_px(36.))
                            .flex_none()
                            .font_family(theme::mono_font())
                            .text_size(ui_px(10.))
                            .font_weight(FontWeight::BOLD)
                            .text_color(col)
                            .child(fault.severity.label()),
                    )
                    .child(
                        div()
                            .w(ui_px(64.))
                            .flex_none()
                            .font_family(theme::mono_font())
                            .text_size(ui_px(10.5))
                            .text_color(p.accent)
                            .child(format_timestamp(ts)),
                    )
                    .child(
                        div()
                            .w(ui_px(124.))
                            .flex_none()
                            .text_size(ui_px(10.5))
                            .text_color(p.muted)
                            .truncate()
                            .child(fault.kind.label()),
                    )
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .flex()
                            .flex_col()
                            .child(
                                div()
                                    .text_size(ui_px(11.5))
                                    .font_weight(FontWeight::MEDIUM)
                                    .text_color(p.text)
                                    .truncate()
                                    .child(fault.title.clone()),
                            )
                            .child(
                                div()
                                    .font_family(theme::mono_font())
                                    .text_size(ui_px(10.))
                                    .text_color(p.dim)
                                    .truncate()
                                    .child(fault.detail.clone()),
                            ),
                    )
                    .child(icon_sized("arrow_right", p.dim, 12.))
                    .into_any_element()
            })
            .collect();
        div().flex().flex_col().children(rows).into_any_element()
    };

    let faults_header = section_header(
        "AUTON FAULT DIAGNOSTICS (CLICK TO JUMP & SELECT TRACE SPAN)",
        Some(format!("{} findings", visible_faults.len())),
        p,
    )
    .when(highlight_faults, |el| {
        el.bg(with_alpha(p.red, 0.12))
            .border_color(with_alpha(p.red, 0.45))
    });
    let sections = [
        div()
            .child(section_header(
                "Timing profiler",
                Some(format!("{} stages", visible_stages.len())),
                p,
            ))
            .child(timing_table),
        div().child(faults_header).child(fault_rows),
    ];
    let [timing, faults] = sections;
    let sections = if highlight_faults {
        [faults, timing]
    } else {
        [timing, faults]
    };

    div()
        .flex_1()
        .min_h_0()
        .min_w_0()
        .flex()
        .flex_col()
        .child(toolbar)
        .children(live_sim_strip)
        .child(
            div()
                .id("profiler-scroll")
                .flex_1()
                .min_h_0()
                .overflow_y_scroll()
                .flex()
                .flex_col()
                .children(sections),
        )
}

fn metric_inline(label: &str, value: String, color: Rgba, p: Palette) -> Div {
    div()
        .flex()
        .items_center()
        .gap_1p5()
        .child(div().text_color(p.dim).child(label.to_owned()))
        .child(
            div()
                .font_weight(FontWeight::MEDIUM)
                .text_color(color)
                .child(value),
        )
}
