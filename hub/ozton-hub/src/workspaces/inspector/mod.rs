//! Chrome DevTools-style Robot Debugger & Profiler window (separate OS window).

mod console;
mod console_model;
mod profiler;
mod profiler_model;
mod shared;
mod state;
#[cfg(test)]
mod tests;
mod trace;
mod trace_model;

use std::{sync::Arc, time::Instant};

use gpui::{prelude::*, *};
use gpui_component::Root;

use self::{
    console_model::{build_console_entries, ConsoleEntry},
    profiler_model::{
        detect_auton_faults, extract_profile_rows, AutonFault, FaultSeverity, ProfileStageRow,
    },
    shared::{empty_state, format_timestamp, with_alpha},
    trace_model::{extract_trace, TraceAnalysis},
};
use crate::{
    log::Session,
    shell::{is_system_light, Hub},
    sim::Sim,
    theme::{self, ui_px, Palette},
    ui::{icons::icon_sized, interactive, Button, ButtonSize, TabBar, TabItem},
    workspaces::field::{Data, Source},
};

const PREVIEW_TARGET: u64 = u64::MAX - 3;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum InspectorTab {
    #[default]
    Trace,
    State,
    Console,
    Profiler,
}

impl InspectorTab {
    const ALL: [(Self, &'static str, &'static str, &'static str); 4] = [
        (Self::Trace, "pulse", "Trace", "Ctrl+1"),
        (Self::State, "layers", "State", "Ctrl+2"),
        (Self::Console, "terminal", "Console", "Ctrl+3"),
        (Self::Profiler, "stats", "Profiler", "Ctrl+4"),
    ];

    fn from_digit(key: &str) -> Option<Self> {
        match key {
            "1" => Some(Self::Trace),
            "2" => Some(Self::State),
            "3" => Some(Self::Console),
            "4" => Some(Self::Profiler),
            _ => None,
        }
    }
}

struct SessionAnalysis {
    trace: TraceAnalysis,
    profile: Vec<ProfileStageRow>,
    faults: Vec<AutonFault>,
    console: Arc<Vec<ConsoleEntry>>,
}

impl SessionAnalysis {
    fn compute(s: &Session) -> Self {
        Self {
            trace: extract_trace(s),
            profile: extract_profile_rows(s),
            faults: detect_auton_faults(s),
            console: Arc::new(build_console_entries(s)),
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct LiveTraceSummary {
    pub(super) sim_step_us: f32,
    pub(super) realtime_ratio: f32,
    pub(super) overrun_ticks: u64,
    pub(super) ui_hz: f32,
    pub(super) spans_observed: usize,
}

#[derive(Default)]
struct LiveTraceMonitor {
    last_frame: Option<Instant>,
    last_sim_time_us: u64,
    base_spans: Option<usize>,
    summary: LiveTraceSummary,
}

impl LiveTraceMonitor {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn update(&mut self, sim: &Sim, span_count: usize) -> LiveTraceSummary {
        let now = Instant::now();
        if let Some(prev) = self.last_frame {
            let dt = prev.elapsed().as_secs_f32();
            if dt > 0.001 && dt < 2.0 {
                let inst_hz = 1.0 / dt;
                self.summary.ui_hz = if self.summary.ui_hz <= 0.1 {
                    inst_hz
                } else {
                    self.summary.ui_hz * 0.85 + inst_hz * 0.15
                };
            }
        }
        self.last_frame = Some(now);

        let base = *self.base_spans.get_or_insert(span_count);
        self.summary.spans_observed = span_count.saturating_sub(base);

        if let Some(stats) = sim.status().and_then(|st| st.stats) {
            self.summary.sim_step_us = stats.sim_step_us;
            self.summary.realtime_ratio = stats.realtime_ratio;
            if stats.time_us != self.last_sim_time_us {
                self.last_sim_time_us = stats.time_us;
                if stats.sim_step_us > 10_000.0 || stats.realtime_ratio < 0.85 {
                    self.summary.overrun_ticks = self.summary.overrun_ticks.saturating_add(1);
                }
            }
        }
        self.summary
    }
}

pub(super) struct TechInspectorWindow {
    owner: WeakEntity<Hub>,
    focus: FocusHandle,
    pub(super) tab: InspectorTab,
    debug_trace: bool,
    live_trace: LiveTraceMonitor,
    cached_key: Option<(Option<u64>, usize, u64)>,
    cached: Option<Arc<SessionAnalysis>>,
    pub(super) trace_ui: trace::TraceUiState,
    pub(super) state_ui: state::StateUiState,
    pub(super) console_ui: console::ConsoleUiState,
    pub(super) profiler_ui: profiler::ProfilerUiState,
}

impl TechInspectorWindow {
    fn analysis_for(&mut self, tab_id: Option<u64>, session: &Session) -> Arc<SessionAnalysis> {
        let key = (tab_id, session.rows.len(), session.duration.to_bits());
        if self.cached_key != Some(key) || self.cached.is_none() {
            self.cached = Some(Arc::new(SessionAnalysis::compute(session)));
            self.cached_key = Some(key);
        }
        Arc::clone(self.cached.as_ref().expect("analysis populated"))
    }

    fn focus_active_filter(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let input = match self.tab {
            InspectorTab::Trace => self.trace_ui.ensure_filter(window, cx),
            InspectorTab::State => self.state_ui.ensure_filter(window, cx),
            InspectorTab::Console => self.console_ui.ensure_filter(window, cx),
            InspectorTab::Profiler => self.profiler_ui.ensure_filter(window, cx),
        };
        input.focus_handle(cx).focus(window, cx);
    }

    fn handle_escape(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        let cleared_filter = match self.tab {
            InspectorTab::Trace => {
                if !self.trace_ui.query(cx).is_empty() {
                    if let Some(input) = self.trace_ui.filter_input.clone() {
                        input.update(cx, |s, cx| s.set_value(String::new(), window, cx));
                    }
                    true
                } else {
                    self.trace_ui.selected_span = None;
                    self.trace_ui.lane_filter = None;
                    false
                }
            }
            InspectorTab::State => {
                if !self.state_ui.query(cx).is_empty() {
                    if let Some(input) = self.state_ui.filter_input.clone() {
                        input.update(cx, |s, cx| s.set_value(String::new(), window, cx));
                    }
                    true
                } else {
                    false
                }
            }
            InspectorTab::Console => {
                if !self.console_ui.query(cx).is_empty() {
                    if let Some(input) = self.console_ui.filter_input.clone() {
                        input.update(cx, |s, cx| s.set_value(String::new(), window, cx));
                    }
                    true
                } else {
                    self.console_ui.selected_row = None;
                    self.console_ui.expanded.clear();
                    self.console_ui.category = console_model::ConsoleCategory::All;
                    false
                }
            }
            InspectorTab::Profiler => {
                if !self.profiler_ui.query(cx).is_empty() {
                    if let Some(input) = self.profiler_ui.filter_input.clone() {
                        input.update(cx, |s, cx| s.set_value(String::new(), window, cx));
                    }
                    true
                } else {
                    self.profiler_ui.severity_filter = None;
                    self.profiler_ui.highlight_faults = false;
                    false
                }
            }
        };
        let _ = cleared_filter;
        self.focus.focus(window, cx);
        cx.notify();
    }
}

struct Snapshot {
    p: Palette,
    tab_id: Option<u64>,
    title: String,
    t: f64,
    session: Option<Arc<Session>>,
    score: Option<ozton_sim_core::ScoreRecord>,
    is_live_sim: bool,
    preview: Option<Div>,
}

impl Render for TechInspectorWindow {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let active_tab = self.tab;
        let this_weak = cx.weak_entity();
        let owner = self.owner.clone();

        // Snapshot session & palette from Hub without holding an outer borrow across sub-tab renders.
        let snapshot = self.owner.update(cx, |hub, hub_cx| {
            window.set_rem_size(crate::theme::ui_rem_size(hub.model.prefs.ui_scale()));
            let p = hub
                .model
                .prefs
                .resolve_palette(&mut hub.model.themes, is_system_light(window));
            let tab_id = hub.model.field.active;
            let tab = tab_id.and_then(|id| hub.model.field.tabs.iter().find(|t| t.id == id));
            let title = tab.map_or("No active session".to_owned(), |t| t.title());
            let t = tab.map_or(0.0, |t| t.replay.t);
            let (session, score) = tab.map_or((None, None), |t| match &t.data {
                Some(Data::Telemetry(d)) => (d.session.clone(), d.score(&t.replay)),
                _ => (None, None),
            });
            let is_live_sim = tab.is_some_and(|t| {
                matches!(&t.source, Source::Simulation(sim) if sim.running())
            });
            let preview = if active_tab == InspectorTab::State {
                tab.and_then(|tab| {
                    hub.inspector_preview
                        .inspector(tab, p, &mut hub.scenes, PREVIEW_TARGET, hub_cx)
                })
            } else {
                None
            };
            Snapshot {
                p,
                tab_id,
                title,
                t,
                session,
                score,
                is_live_sim,
                preview,
            }
        });

        let Ok(snap) = snapshot else {
            window.remove_window();
            return div();
        };

        let p = snap.p;
        if !snap.is_live_sim && self.debug_trace {
            self.debug_trace = false;
            self.live_trace.reset();
        }

        let analysis = snap
            .session
            .as_deref()
            .map(|s| self.analysis_for(snap.tab_id, s));

        let live_trace_summary = if self.debug_trace && snap.is_live_sim {
            let span_count = analysis.as_ref().map_or(0, |a| a.trace.spans.len());
            self.owner
                .read_with(cx, |hub, _| {
                    let sim = snap
                        .tab_id
                        .and_then(|id| hub.model.field.tabs.iter().find(|t| t.id == id))
                        .and_then(|t| match &t.source {
                            Source::Simulation(s) => Some(s.as_ref()),
                            _ => None,
                        })?;
                    Some(self.live_trace.update(sim, span_count))
                })
                .ok()
                .flatten()
        } else {
            None
        };

        // --- Chrome DevTools Top Tab Bar ---
        let mut tab_bar = TabBar::new("devtools-tabs", p).height(34.).bg(p.bg);
        for (tab_kind, glyph, label, shortcut) in InspectorTab::ALL {
            let this = this_weak.clone();
            let item = TabItem::new(
                ("devtools-tab", label),
                label,
                active_tab == tab_kind,
                p,
            )
            .height(34.)
            .icon(glyph)
            .tooltip(format!("{label} ({shortcut})"))
            .into_div()
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.tab = tab_kind;
                    if tab_kind != InspectorTab::Profiler {
                        win.profiler_ui.highlight_faults = false;
                    }
                    cx.notify();
                })
                .ok();
            });
            tab_bar = tab_bar.tab(item);
        }

        // Subtle clickable fault counter (only when faults exist; jumps straight to Profiler -> Faults)
        if let Some(a) = &analysis {
            if !a.faults.is_empty() {
                let err_count = a
                    .faults
                    .iter()
                    .filter(|f| f.severity == FaultSeverity::Error)
                    .count();
                let fault_col = if err_count > 0 { p.red } else { p.yellow };
                let this = this_weak.clone();
                let count_text = a.faults.len().to_string();
                let fault_btn = interactive(div().id("devtools-fault-counter"), p)
                    .flex()
                    .items_center()
                    .gap_1()
                    .h(ui_px(22.))
                    .px_1p5()
                    .rounded_sm()
                    .bg(with_alpha(fault_col, 0.14))
                    .border_1()
                    .border_color(with_alpha(fault_col, 0.45))
                    .tooltip(crate::ui::tooltip(format!(
                        "{} fault(s) detected — jump to Profiler Diagnostics",
                        a.faults.len()
                    )))
                    .child(icon_sized("alert", fault_col, 12.))
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(ui_px(10.5))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(fault_col)
                            .child(count_text),
                    )
                    .on_click(move |_, _, cx| {
                        this.update(cx, |win, cx| {
                            win.tab = InspectorTab::Profiler;
                            win.profiler_ui.highlight_faults = true;
                            cx.notify();
                        })
                        .ok();
                    });
                tab_bar = tab_bar.trailing(fault_btn);
            }
        }

        // Debug Trace toggle when attached to a live Simulation
        if snap.is_live_sim {
            let active = self.debug_trace;
            let this = this_weak.clone();
            let toggle = if active {
                Button::Selected
            } else {
                Button::Quiet
            }
            .builder("devtools-debug-trace", p)
            .size(ButtonSize::Xs)
            .left_icon_colored("pulse", if active { p.accent } else { p.muted })
            .label("Debug Trace")
            .tooltip("Monitor live simulation tick timing, overruns, and Ozton call traces")
            .into_div()
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.debug_trace = !win.debug_trace;
                    win.live_trace.reset();
                    cx.notify();
                })
                .ok();
            });
            tab_bar = tab_bar.trailing(toggle);
        }

        // Playhead timestamp (plain monospace, NO LIVE/REPLAY pills) + Session title
        tab_bar = tab_bar
            .trailing(
                div()
                    .px_1p5()
                    .font_family(theme::mono_font())
                    .text_size(ui_px(11.))
                    .text_color(p.accent)
                    .child(format!("t = {}", format_timestamp(snap.t))),
            )
            .trailing(
                div()
                    .max_w(ui_px(180.))
                    .truncate()
                    .text_size(ui_px(11.))
                    .text_color(p.dim)
                    .child(snap.title),
            );

        // --- Active Tab Body ---
        let body: Div = match (&snap.session, &analysis) {
            (Some(session), Some(analysis)) => match active_tab {
                InspectorTab::Trace => trace::render_trace_tab(
                    &analysis.trace,
                    &analysis.faults,
                    snap.t,
                    snap.tab_id,
                    live_trace_summary.as_ref(),
                    &mut self.trace_ui,
                    owner,
                    this_weak,
                    p,
                    window,
                    cx,
                ),
                InspectorTab::State => {
                    let hub_read = self.owner.upgrade();
                    let sim_ref = hub_read.as_ref().map(|e| e.read(cx));
                    let sim = sim_ref.as_ref().and_then(|hub| {
                        snap.tab_id
                            .and_then(|id| hub.model.field.tabs.iter().find(|t| t.id == id))
                            .and_then(|t| match &t.source {
                                Source::Simulation(s) => Some(s.as_ref()),
                                _ => None,
                            })
                    });
                    state::render_state_tab(
                        session,
                        snap.t,
                        snap.score.as_ref(),
                        sim,
                        snap.preview,
                        &mut self.state_ui,
                        this_weak,
                        p,
                        window,
                        cx,
                    )
                }
                InspectorTab::Console => console::render_console_tab(
                    session,
                    &analysis.console,
                    snap.tab_id,
                    &mut self.console_ui,
                    owner,
                    this_weak,
                    p,
                    window,
                    cx,
                ),
                InspectorTab::Profiler => {
                    let hub_read = self.owner.upgrade();
                    let sim_ref = hub_read.as_ref().map(|e| e.read(cx));
                    let sim = sim_ref.as_ref().and_then(|hub| {
                        snap.tab_id
                            .and_then(|id| hub.model.field.tabs.iter().find(|t| t.id == id))
                            .and_then(|t| match &t.source {
                                Source::Simulation(s) => Some(s.as_ref()),
                                _ => None,
                            })
                    });
                    profiler::render_profiler_tab(
                        &analysis.profile,
                        &analysis.faults,
                        &analysis.trace,
                        sim,
                        live_trace_summary.as_ref(),
                        snap.tab_id,
                        &mut self.profiler_ui,
                        owner,
                        this_weak,
                        p,
                        window,
                        cx,
                    )
                }
            },
            _ => empty_state(
                "No telemetry session active",
                "Start a simulation, connect a V5 Brain, or open a recording in Field to inspect execution traces and robot state.",
                p,
            ),
        };

        div()
            .id("devtools-inspector-root")
            .track_focus(&self.focus)
            .size_full()
            .flex()
            .flex_col()
            .bg(p.bg)
            .text_color(p.text)
            .font_family(theme::ui_font())
            .on_key_down(cx.listener(|this, e: &KeyDownEvent, window, cx| {
                let accel = e.keystroke.modifiers.control || e.keystroke.modifiers.platform;
                let key = e.keystroke.key.as_str();
                if accel {
                    if let Some(tab) = InspectorTab::from_digit(key) {
                        this.tab = tab;
                        if tab != InspectorTab::Profiler {
                            this.profiler_ui.highlight_faults = false;
                        }
                        cx.stop_propagation();
                        cx.notify();
                        return;
                    }
                    if key.eq_ignore_ascii_case("f") {
                        this.focus_active_filter(window, cx);
                        cx.stop_propagation();
                        return;
                    }
                }
                if key == "escape" {
                    this.handle_escape(window, cx);
                    cx.stop_propagation();
                }
            }))
            .child(tab_bar)
            .child(body)
    }
}

impl Hub {
    pub(crate) fn open_tech_inspector(&mut self, cx: &mut Context<Self>) {
        if self.inspector_window_open {
            return;
        }
        self.inspector_window_open = true;
        let owner = cx.weak_entity();
        let bounds = Bounds::centered(None, size(px(880.), px(640.)), cx);
        let open = cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(520.), px(380.))),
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
                let view = cx.new(|cx| {
                    if let Some(parent) = owner.upgrade() {
                        cx.observe(&parent, |_, _, cx| cx.notify()).detach();
                    }
                    let focus = cx.focus_handle();
                    focus.focus(window, cx);
                    TechInspectorWindow {
                        owner,
                        focus,
                        tab: InspectorTab::Trace,
                        debug_trace: false,
                        live_trace: LiveTraceMonitor::default(),
                        cached_key: None,
                        cached: None,
                        trace_ui: Default::default(),
                        state_ui: Default::default(),
                        console_ui: Default::default(),
                        profiler_ui: Default::default(),
                    }
                });
                cx.new(|cx| Root::new(view, window, cx))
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
