//! Structured Ozton execution trace extraction from recorded or live `Session` rows.

use std::collections::BTreeMap;

use ozton_analysis::route::RouteEvent;

use crate::{
    log::{FieldValue, Row, Session},
    scene, sim_events,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum TraceLane {
    Mode,
    Route,
    Motion,
    Localization,
    Fallback,
}

impl TraceLane {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Mode => "Mode",
            Self::Route => "Route",
            Self::Motion => "Motion",
            Self::Localization => "Localization",
            Self::Fallback => "Activity",
        }
    }

    pub(crate) const fn priority(self) -> u8 {
        match self {
            Self::Motion => 4,
            Self::Route => 3,
            Self::Localization => 2,
            Self::Fallback => 1,
            Self::Mode => 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SpanStatus {
    Ok,
    Running,
    Warning,
    Failed,
}

impl SpanStatus {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::Running => "running",
            Self::Warning => "warning",
            Self::Failed => "failed",
        }
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct TraceMetrics {
    pub(crate) path_id: Option<u64>,
    pub(crate) planned_length_m: Option<f64>,
    pub(crate) final_progress_m: Option<f64>,
    pub(crate) planned_duration_s: Option<f64>,
    pub(crate) planned_peak_speed_mps: Option<f64>,
    pub(crate) actual_peak_speed_mps: Option<f64>,
    pub(crate) peak_cross_track_mm: Option<f64>,
    pub(crate) peak_heading_err_deg: Option<f64>,
    pub(crate) final_error_mm: Option<f64>,
    pub(crate) motor_sat_count: usize,
    pub(crate) loc_error_delta_mm: Option<f64>,
    pub(crate) details: Vec<(String, String)>,
}

#[derive(Clone, Debug)]
pub(crate) struct TraceSpan {
    pub(crate) id: usize,
    pub(crate) lane: TraceLane,
    pub(crate) call: String,
    pub(crate) label: String,
    pub(crate) start_s: f64,
    pub(crate) end_s: f64,
    pub(crate) status: SpanStatus,
    pub(crate) outcome: Option<String>,
    pub(crate) metrics: TraceMetrics,
}

impl TraceSpan {
    pub(crate) fn duration_s(&self) -> f64 {
        (self.end_s - self.start_s).max(0.0)
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct TraceAnalysis {
    pub(crate) spans: Vec<TraceSpan>,
    pub(crate) duration_s: f64,
    pub(crate) has_ozton_calls: bool,
}

impl TraceAnalysis {
    pub(crate) fn span_for_timestamp(&self, t: f64) -> Option<usize> {
        self.spans
            .iter()
            .filter(|span| t >= span.start_s - 0.02 && t <= span.end_s + 0.02)
            .max_by(|a, b| {
                a.lane
                    .priority()
                    .cmp(&b.lane.priority())
                    .then_with(|| b.duration_s().total_cmp(&a.duration_s()))
            })
            .map(|s| s.id)
            .or_else(|| {
                self.spans
                    .iter()
                    .min_by(|a, b| {
                        let da = (t - a.start_s).abs().min((t - a.end_s).abs());
                        let db = (t - b.start_s).abs().min((t - b.end_s).abs());
                        da.total_cmp(&db)
                    })
                    .filter(|s| (t - s.start_s).abs().min((t - s.end_s).abs()) <= 0.5)
                    .map(|s| s.id)
            })
    }
}

pub(crate) fn extract_trace(s: &Session) -> TraceAnalysis {
    let duration = s.duration.max(0.001);
    let mut spans = Vec::new();

    extract_mode_spans(s, duration, &mut spans);
    let route_count = extract_route_spans(s, duration, &mut spans);
    let path_count = extract_path_spans(s, duration, &mut spans);
    extract_localization_spans(s, &mut spans);

    let has_ozton_calls = route_count > 0 || path_count > 0;
    if !has_ozton_calls {
        extract_fallback_spans(s, &mut spans);
    }

    spans.sort_by(|a, b| {
        a.start_s
            .total_cmp(&b.start_s)
            .then_with(|| a.lane.cmp(&b.lane))
            .then_with(|| b.duration_s().total_cmp(&a.duration_s()))
    });
    for (idx, span) in spans.iter_mut().enumerate() {
        span.id = idx;
    }

    TraceAnalysis {
        spans,
        duration_s: duration,
        has_ozton_calls,
    }
}

fn normalize_mode(raw: &str) -> Option<(&'static str, SpanStatus)> {
    let lower = raw.trim().to_ascii_lowercase();
    if lower.is_empty() {
        return None;
    }
    if lower.contains("auton") {
        Some(("AUTON", SpanStatus::Ok))
    } else if lower.contains("driver") || lower.contains("opcontrol") {
        Some(("DRIVER", SpanStatus::Ok))
    } else if lower.contains("disable") {
        Some(("DISABLED", SpanStatus::Warning))
    } else {
        None
    }
}

fn extract_mode_spans(s: &Session, duration: f64, out: &mut Vec<TraceSpan>) {
    let mut transitions: Vec<(&'static str, SpanStatus, f64, String, String)> = Vec::new();
    let comp_stream = s.competition_stream();
    let indices = s
        .streams
        .get(comp_stream)
        .or_else(|| s.streams.get("MODE"))
        .map(Vec::as_slice)
        .unwrap_or_default();

    for &idx in indices {
        let row = &s.rows[idx];
        let Some(t) = row.time else { continue };
        let raw_mode = if !row.text("mode").is_empty() {
            row.text("mode")
        } else {
            row.text("state")
        };
        let Some((mode, status)) = normalize_mode(raw_mode) else {
            continue;
        };
        if transitions.last().is_none_or(|last| last.0 != mode) {
            transitions.push((
                mode,
                status,
                t,
                row.kind.clone(),
                row.text("source").to_owned(),
            ));
        }
    }

    for (i, (mode, status, start, call, source)) in transitions.iter().enumerate() {
        let end = transitions.get(i + 1).map_or(duration, |next| next.2);
        let mut details = vec![("mode".into(), (*mode).into())];
        if !source.is_empty() {
            details.push(("source".into(), source.clone()));
        }
        out.push(TraceSpan {
            id: 0,
            lane: TraceLane::Mode,
            call: call.clone(),
            label: (*mode).to_owned(),
            start_s: *start,
            end_s: end.max(*start),
            status: *status,
            outcome: None,
            metrics: TraceMetrics {
                details,
                ..Default::default()
            },
        });
    }
}

fn parse_quoted_route_name(message: &str) -> String {
    if let Some(start) = message.find('"') {
        let rest = &message[start + 1..];
        if let Some(end) = rest.find('"') {
            return rest[..end].to_owned();
        }
    }
    message
        .trim_start_matches("Starting route")
        .trim_start_matches("Completed route")
        .trim_start_matches("Failed route")
        .trim_start_matches("Aborted route")
        .trim()
        .split(',')
        .next()
        .unwrap_or("route")
        .trim()
        .to_owned()
}

type RouteStart = (String, f64, String, Vec<(String, String)>);

fn extract_route_spans(s: &Session, duration: f64, out: &mut Vec<TraceSpan>) -> usize {
    let mut count = 0usize;
    let mut active: Option<RouteStart> = None;

    for row in &s.rows {
        let Some(t) = row.time else { continue };
        match row.kind.as_str() {
            "ROUTE_START" => {
                if let Some((name, start, call, details)) = active.take() {
                    count += 1;
                    out.push(TraceSpan {
                        id: 0,
                        lane: TraceLane::Route,
                        call,
                        label: format!("Route: {name}"),
                        start_s: start,
                        end_s: t.max(start),
                        status: SpanStatus::Warning,
                        outcome: Some("interrupted by next route".into()),
                        metrics: TraceMetrics {
                            details,
                            ..Default::default()
                        },
                    });
                }
                let name = ["route", "name", "label"]
                    .into_iter()
                    .find_map(|k| row.label(k).filter(|v| !v.is_empty()))
                    .unwrap_or("unnamed")
                    .to_owned();
                let mut details = vec![("route".into(), name.clone())];
                for key in ["alliance", "side"] {
                    if let Some(v) = row.label(key).filter(|v| !v.is_empty()) {
                        details.push((key.into(), v.to_owned()));
                    }
                }
                active = Some((name, t, "ROUTE_START".into(), details));
            }
            "ROUTE_END" => {
                let outcome = ["outcome", "status", "state", "reason"]
                    .into_iter()
                    .find_map(|k| row.label(k).filter(|v| !v.is_empty()))
                    .unwrap_or("complete")
                    .to_owned();
                let status = classify_outcome(&outcome);
                let (name, start, call, mut details) = active.take().unwrap_or_else(|| {
                    let fallback_name = ["route", "name", "label"]
                        .into_iter()
                        .find_map(|k| row.label(k).filter(|v| !v.is_empty()))
                        .unwrap_or("route")
                        .to_owned();
                    (fallback_name, t, "ROUTE_END".into(), Vec::new())
                });
                details.push(("outcome".into(), outcome.clone()));
                count += 1;
                out.push(TraceSpan {
                    id: 0,
                    lane: TraceLane::Route,
                    call,
                    label: format!("Route: {name}"),
                    start_s: start,
                    end_s: t.max(start),
                    status,
                    outcome: Some(outcome),
                    metrics: TraceMetrics {
                        details,
                        ..Default::default()
                    },
                });
            }
            "EVENT" => {
                let Some((event, msg)) = RouteEvent::read(row) else {
                    continue;
                };
                if event == RouteEvent::Started {
                    if let Some((name, start, call, details)) = active.take() {
                        count += 1;
                        out.push(TraceSpan {
                            id: 0,
                            lane: TraceLane::Route,
                            call,
                            label: format!("Route: {name}"),
                            start_s: start,
                            end_s: t.max(start),
                            status: SpanStatus::Warning,
                            outcome: Some("interrupted".into()),
                            metrics: TraceMetrics {
                                details,
                                ..Default::default()
                            },
                        });
                    }
                    let name = parse_quoted_route_name(msg);
                    active = Some((
                        name,
                        t,
                        "EVENT [autonomous]".into(),
                        vec![("event".into(), msg.to_owned())],
                    ));
                } else if event != RouteEvent::Required {
                    let status = if event == RouteEvent::Completed {
                        SpanStatus::Ok
                    } else {
                        SpanStatus::Failed
                    };
                    let (name, start, call, mut details) = active.take().unwrap_or_else(|| {
                        (
                            parse_quoted_route_name(msg),
                            t,
                            "EVENT [autonomous]".into(),
                            Vec::new(),
                        )
                    });
                    details.push(("outcome".into(), msg.to_owned()));
                    count += 1;
                    out.push(TraceSpan {
                        id: 0,
                        lane: TraceLane::Route,
                        call,
                        label: format!("Route: {name}"),
                        start_s: start,
                        end_s: t.max(start),
                        status,
                        outcome: Some(msg.to_owned()),
                        metrics: TraceMetrics {
                            details,
                            ..Default::default()
                        },
                    });
                }
            }
            _ => {}
        }
    }

    if let Some((name, start, call, details)) = active {
        count += 1;
        out.push(TraceSpan {
            id: 0,
            lane: TraceLane::Route,
            call,
            label: format!("Route: {name}"),
            start_s: start,
            end_s: duration.max(start),
            status: SpanStatus::Running,
            outcome: Some("no ROUTE_END recorded".into()),
            metrics: TraceMetrics {
                details,
                ..Default::default()
            },
        });
    }
    count
}

fn classify_outcome(text: &str) -> SpanStatus {
    let lower = text.to_ascii_lowercase();
    if lower.contains("fail")
        || lower.contains("abort")
        || lower.contains("error")
        || lower.contains("timeout")
        || lower.contains("timed out")
        || lower.contains("cancel")
    {
        SpanStatus::Failed
    } else if lower.contains("warn") || lower.contains("partial") || lower.contains("interrupt") {
        SpanStatus::Warning
    } else {
        SpanStatus::Ok
    }
}

struct PathAccumulator {
    start_s: f64,
    end_s: Option<f64>,
    last_tick_s: f64,
    guidance: Option<String>,
    reverse: bool,
    planned_length_m: Option<f64>,
    planned_duration_s: Option<f64>,
    final_progress_m: Option<f64>,
    actual_peak_speed_mps: f64,
    peak_cross_track_mm: f64,
    peak_heading_err_deg: f64,
    final_error_mm: Option<f64>,
    tick_count: usize,
    end_state: Option<String>,
    end_reason: Option<String>,
}

fn extract_path_spans(s: &Session, duration: f64, out: &mut Vec<TraceSpan>) -> usize {
    let mut paths: BTreeMap<u64, PathAccumulator> = BTreeMap::new();

    for row in &s.rows {
        let Some(t) = row.time else { continue };
        match row.kind.as_str() {
            "PATH_PLAN" => {
                let Some(id) = row.unsigned("path_id") else {
                    continue;
                };
                let entry = paths.entry(id).or_insert_with(|| PathAccumulator {
                    start_s: t,
                    end_s: None,
                    last_tick_s: t,
                    guidance: None,
                    reverse: false,
                    planned_length_m: None,
                    planned_duration_s: None,
                    final_progress_m: None,
                    actual_peak_speed_mps: 0.0,
                    peak_cross_track_mm: 0.0,
                    peak_heading_err_deg: 0.0,
                    final_error_mm: None,
                    tick_count: 0,
                    end_state: None,
                    end_reason: None,
                });
                entry.start_s = entry.start_s.min(t);
                entry.planned_length_m = row.num("length_m");
                entry.planned_duration_s = row.num("duration_s");
                entry.reverse = row.value("reverse") == Some(FieldValue::Bool(true))
                    || row.text("reverse") == "true";
                let g = row.text("guidance");
                if !g.is_empty() {
                    entry.guidance = Some(g.to_owned());
                }
            }
            "PATH_TICK" => {
                let Some(id) = row.unsigned("path_id") else {
                    continue;
                };
                let entry = paths.entry(id).or_insert_with(|| PathAccumulator {
                    start_s: t,
                    end_s: None,
                    last_tick_s: t,
                    guidance: None,
                    reverse: false,
                    planned_length_m: None,
                    planned_duration_s: None,
                    final_progress_m: None,
                    actual_peak_speed_mps: 0.0,
                    peak_cross_track_mm: 0.0,
                    peak_heading_err_deg: 0.0,
                    final_error_mm: None,
                    tick_count: 0,
                    end_state: None,
                    end_reason: None,
                });
                entry.last_tick_s = entry.last_tick_s.max(t);
                entry.tick_count += 1;
                if let Some(p) = row.num("progress_m") {
                    entry.final_progress_m = Some(p);
                }
                if let Some(v) = row.num("forward_mps") {
                    entry.actual_peak_speed_mps = entry.actual_peak_speed_mps.max(v.abs());
                }
                if let Some(c) = row.num("cross_m") {
                    entry.peak_cross_track_mm = entry.peak_cross_track_mm.max(c.abs() * 1000.0);
                }
                if let Some(h) = row.num("heading_error_rad") {
                    entry.peak_heading_err_deg =
                        entry.peak_heading_err_deg.max(h.abs().to_degrees());
                }
                if let Some(e) = row.num("error_m") {
                    entry.final_error_mm = Some(e.abs() * 1000.0);
                }
            }
            "PATH_END" => {
                let Some(id) = row.unsigned("path_id") else {
                    continue;
                };
                let entry = paths.entry(id).or_insert_with(|| PathAccumulator {
                    start_s: t,
                    end_s: Some(t),
                    last_tick_s: t,
                    guidance: None,
                    reverse: false,
                    planned_length_m: None,
                    planned_duration_s: None,
                    final_progress_m: None,
                    actual_peak_speed_mps: 0.0,
                    peak_cross_track_mm: 0.0,
                    peak_heading_err_deg: 0.0,
                    final_error_mm: None,
                    tick_count: 0,
                    end_state: None,
                    end_reason: None,
                });
                entry.end_s = Some(t);
                let st = row.text("state");
                if !st.is_empty() {
                    entry.end_state = Some(st.to_owned());
                }
                let reason = row.text("reason");
                if !reason.is_empty() {
                    entry.end_reason = Some(reason.to_owned());
                }
            }
            "PATH_RESULT" => {
                let Some(id) = row.unsigned("path_id") else {
                    continue;
                };
                if let Some(entry) = paths.get_mut(&id) {
                    if let Some(e) = row.num("error_m") {
                        entry.final_error_mm = Some(e.abs() * 1000.0);
                    }
                    if let Some(h) = row.num("heading_error_rad") {
                        entry.peak_heading_err_deg =
                            entry.peak_heading_err_deg.max(h.abs().to_degrees());
                    }
                }
            }
            _ => {}
        }
    }

    let count = paths.len();
    for (id, acc) in paths {
        let end_s = acc
            .end_s
            .unwrap_or_else(|| acc.last_tick_s.max(acc.start_s))
            .min(duration)
            .max(acc.start_s);
        let planned_peak = s
            .path_samples(id)
            .iter()
            .filter_map(|r| r.num("speed_mps").map(f64::abs))
            .reduce(f64::max);
        let motor_sat = count_motor_saturations(s, acc.start_s, end_s);
        let loc_delta = loc_error_delta_mm(s, acc.start_s, end_s);

        let (status, outcome) = match acc.end_state.as_deref() {
            Some("complete") => {
                let status = if acc.peak_cross_track_mm > 50.0 || acc.peak_heading_err_deg > 10.0 {
                    SpanStatus::Warning
                } else {
                    SpanStatus::Ok
                };
                (status, Some("complete".into()))
            }
            Some(state) => {
                let msg = match &acc.end_reason {
                    Some(reason) => format!("{state} ({reason})"),
                    None => state.to_owned(),
                };
                (SpanStatus::Failed, Some(msg))
            }
            None => (SpanStatus::Running, Some("incomplete / in progress".into())),
        };

        let mut label = format!("Path #{id}");
        if let Some(g) = &acc.guidance {
            label.push_str(&format!(" · {g}"));
        }
        if acc.reverse {
            label.push_str(" [rev]");
        }

        let mut details = vec![("ticks".into(), acc.tick_count.to_string())];
        if acc.reverse {
            details.push(("direction".into(), "reverse".into()));
        }

        out.push(TraceSpan {
            id: 0,
            lane: TraceLane::Motion,
            call: "PATH_PLAN → PATH_END".into(),
            label,
            start_s: acc.start_s,
            end_s,
            status,
            outcome,
            metrics: TraceMetrics {
                path_id: Some(id),
                planned_length_m: acc.planned_length_m,
                final_progress_m: acc.final_progress_m,
                planned_duration_s: acc.planned_duration_s,
                planned_peak_speed_mps: planned_peak,
                actual_peak_speed_mps: (acc.tick_count > 0).then_some(acc.actual_peak_speed_mps),
                peak_cross_track_mm: (acc.tick_count > 0).then_some(acc.peak_cross_track_mm),
                peak_heading_err_deg: (acc.tick_count > 0).then_some(acc.peak_heading_err_deg),
                final_error_mm: acc.final_error_mm,
                motor_sat_count: motor_sat,
                loc_error_delta_mm: loc_delta,
                details,
            },
        });
    }
    count
}

fn count_motor_saturations(s: &Session, start_s: f64, end_s: f64) -> usize {
    let mut count = 0usize;
    for (stream, indices) in &s.streams {
        if !stream.starts_with("MOTOR") {
            continue;
        }
        let first = indices.partition_point(|&i| s.rows[i].time.is_some_and(|t| t < start_s));
        for &idx in &indices[first..] {
            let row = &s.rows[idx];
            let Some(t) = row.time else { continue };
            if t > end_s {
                break;
            }
            let limited = row.num("current_limited") == Some(1.0)
                || row.value("current_limited") == Some(FieldValue::Bool(true));
            let hot = row.num("over_temp") == Some(1.0)
                || row.value("over_temp") == Some(FieldValue::Bool(true));
            let rail_v = row.num("request_v").is_some_and(|v| v.abs() >= 11.8);
            if limited || hot || rail_v {
                count += 1;
            }
        }
    }
    count
}

fn loc_error_at_mm(s: &Session, t: f64) -> Option<f64> {
    let tr = sim_events::sim_truth_at(s, t)?;
    let est = scene::estimate_at(s, t)?;
    Some(((est.x - tr.pose.x).hypot(est.y - tr.pose.y) * 1000.0) as f64)
}

fn loc_error_delta_mm(s: &Session, start_s: f64, end_s: f64) -> Option<f64> {
    let start_err = loc_error_at_mm(s, start_s)?;
    let end_err = loc_error_at_mm(s, end_s)?;
    Some(end_err - start_err)
}

fn extract_localization_spans(s: &Session, out: &mut Vec<TraceSpan>) {
    let mut last_loc_reset = "";
    let mut reject_burst: Option<(f64, f64, usize)> = None;

    for row in &s.rows {
        let Some(t) = row.time else { continue };
        match row.kind.as_str() {
            "LOCALIZATION_REGISTER" => {
                let x = row.num("start_x_m").unwrap_or(0.0);
                let y = row.num("start_y_m").unwrap_or(0.0);
                let h = row.num("start_heading_rad").unwrap_or(0.0).to_degrees();
                out.push(TraceSpan {
                    id: 0,
                    lane: TraceLane::Localization,
                    call: "LOCALIZATION_REGISTER".into(),
                    label: format!("Register ({x:+.2}, {y:+.2}, {h:+.0}°)"),
                    start_s: t,
                    end_s: t + 0.02,
                    status: SpanStatus::Ok,
                    outcome: Some("pose registered".into()),
                    metrics: TraceMetrics {
                        details: vec![
                            ("start_x_m".into(), format!("{x:+.4}")),
                            ("start_y_m".into(), format!("{y:+.4}")),
                            ("start_heading_deg".into(), format!("{h:+.2}°")),
                        ],
                        ..Default::default()
                    },
                });
            }
            "LOCALIZATION_RESET" => {
                let reason = row.text("reason");
                out.push(TraceSpan {
                    id: 0,
                    lane: TraceLane::Localization,
                    call: "LOCALIZATION_RESET".into(),
                    label: if reason.is_empty() {
                        "Localization Reset".into()
                    } else {
                        format!("Reset: {reason}")
                    },
                    start_s: t,
                    end_s: t + 0.02,
                    status: SpanStatus::Ok,
                    outcome: (!reason.is_empty()).then(|| reason.to_owned()),
                    metrics: TraceMetrics {
                        details: row_preview_details(row),
                        ..Default::default()
                    },
                });
            }
            "DSR" => {
                let st = row.text("status");
                let status = if st.contains("reject") || st.contains("no_fresh") {
                    SpanStatus::Warning
                } else {
                    SpanStatus::Ok
                };
                out.push(TraceSpan {
                    id: 0,
                    lane: TraceLane::Localization,
                    call: "DSR".into(),
                    label: format!("DSR: {}", if st.is_empty() { "event" } else { st }),
                    start_s: t,
                    end_s: t + 0.02,
                    status,
                    outcome: (!st.is_empty()).then(|| st.to_owned()),
                    metrics: TraceMetrics {
                        details: row_preview_details(row),
                        ..Default::default()
                    },
                });
            }
            "LOCALIZATION" => {
                let reset = row.text("reset");
                if (reset == "applied" || reset == "rejected") && reset != last_loc_reset {
                    out.push(TraceSpan {
                        id: 0,
                        lane: TraceLane::Localization,
                        call: "LOCALIZATION [reset]".into(),
                        label: format!("DSR {reset}"),
                        start_s: t,
                        end_s: t + 0.02,
                        status: if reset == "rejected" {
                            SpanStatus::Warning
                        } else {
                            SpanStatus::Ok
                        },
                        outcome: Some(reset.to_owned()),
                        metrics: TraceMetrics {
                            details: vec![
                                ("estimator".into(), row.text("estimator").to_owned()),
                                ("trust".into(), row.text("trust").to_owned()),
                                ("reset_axes".into(), row.display("reset_axes").to_string()),
                            ],
                            ..Default::default()
                        },
                    });
                }
                last_loc_reset = reset;
            }
            "LOCALIZATION_RANGE" if row.text("status") == "rejected" => match &mut reject_burst {
                Some((_, end, count)) if t - *end <= 0.35 => {
                    *end = t;
                    *count += 1;
                }
                Some((start, end, count)) => {
                    if *count >= 4 {
                        push_reject_burst(*start, *end, *count, out);
                    }
                    reject_burst = Some((t, t, 1));
                }
                None => reject_burst = Some((t, t, 1)),
            },
            _ => {}
        }
    }
    if let Some((start, end, count)) = reject_burst {
        if count >= 4 {
            push_reject_burst(start, end, count, out);
        }
    }
}

fn push_reject_burst(start: f64, end: f64, count: usize, out: &mut Vec<TraceSpan>) {
    out.push(TraceSpan {
        id: 0,
        lane: TraceLane::Localization,
        call: "LOCALIZATION_RANGE".into(),
        label: format!("Rejected range burst (×{count})"),
        start_s: start,
        end_s: end.max(start + 0.02),
        status: SpanStatus::Warning,
        outcome: Some(format!("{count} rejected readings")),
        metrics: TraceMetrics {
            details: vec![
                ("rejected_samples".into(), count.to_string()),
                ("burst_duration_s".into(), format!("{:.3}", end - start)),
            ],
            ..Default::default()
        },
    });
}

fn extract_fallback_spans(s: &Session, out: &mut Vec<TraceSpan>) {
    // 1. Velocity motion segments from truth pose stream or estimated pose deltas
    let mut motion_seg: Option<(f64, f64, f64)> = None;
    if let Some(indices) = s.streams.get(sim_events::TRUTH_POSE_STREAM) {
        for &idx in indices {
            let row = &s.rows[idx];
            let Some(t) = row.time else { continue };
            let speed = row
                .num("vx_mps")
                .unwrap_or(0.0)
                .hypot(row.num("vy_mps").unwrap_or(0.0));
            if speed > 0.08 {
                match &mut motion_seg {
                    Some((_, end, peak)) if t - *end <= 0.3 => {
                        *end = t;
                        *peak = peak.max(speed);
                    }
                    Some((start, end, peak)) => {
                        if *end - *start >= 0.05 {
                            push_motion_fallback(*start, *end, *peak, out);
                        }
                        motion_seg = Some((t, t, speed));
                    }
                    None => motion_seg = Some((t, t, speed)),
                }
            }
        }
        if let Some((start, end, peak)) = motion_seg {
            if end - start >= 0.05 {
                push_motion_fallback(start, end, peak, out);
            }
        }
    }

    // 2. Motor command bursts from MOTOR streams
    let mut motor_burst: Option<(f64, f64, f64)> = None;
    let mut motor_samples: Vec<(f64, f64)> = Vec::new();
    for (stream, indices) in &s.streams {
        if !stream.starts_with("MOTOR") {
            continue;
        }
        for &idx in indices {
            let row = &s.rows[idx];
            let Some(t) = row.time else { continue };
            let activity = row
                .num("request_v")
                .or_else(|| row.num("measured_v"))
                .unwrap_or(0.0)
                .abs();
            if activity > 0.8 {
                motor_samples.push((t, activity));
            }
        }
    }
    motor_samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (t, volts) in motor_samples {
        match &mut motor_burst {
            Some((_, end, peak)) if t - *end <= 0.25 => {
                *end = t;
                *peak = peak.max(volts);
            }
            Some((start, end, peak)) => {
                if *end - *start >= 0.05 {
                    push_motor_fallback(*start, *end, *peak, out);
                }
                motor_burst = Some((t, t, volts));
            }
            None => motor_burst = Some((t, t, volts)),
        }
    }
    if let Some((start, end, peak)) = motor_burst {
        if end - start >= 0.05 {
            push_motor_fallback(start, end, peak, out);
        }
    }
}

fn push_motion_fallback(start: f64, end: f64, peak_mps: f64, out: &mut Vec<TraceSpan>) {
    out.push(TraceSpan {
        id: 0,
        lane: TraceLane::Fallback,
        call: "ROBOT_POSE [motion]".into(),
        label: format!("Motion segment (peak {peak_mps:.2} m/s)"),
        start_s: start,
        end_s: end,
        status: SpanStatus::Ok,
        outcome: None,
        metrics: TraceMetrics {
            actual_peak_speed_mps: Some(peak_mps),
            details: vec![("peak_speed_mps".into(), format!("{peak_mps:.2}"))],
            ..Default::default()
        },
    });
}

fn push_motor_fallback(start: f64, end: f64, peak_v: f64, out: &mut Vec<TraceSpan>) {
    out.push(TraceSpan {
        id: 0,
        lane: TraceLane::Fallback,
        call: "MOTOR [burst]".into(),
        label: format!("Motor command burst ({peak_v:.1} V)"),
        start_s: start,
        end_s: end,
        status: SpanStatus::Ok,
        outcome: None,
        metrics: TraceMetrics {
            details: vec![("peak_voltage_v".into(), format!("{peak_v:.2} V"))],
            ..Default::default()
        },
    });
}

fn row_preview_details(row: &Row) -> Vec<(String, String)> {
    row.fields()
        .filter(|(k, _)| *k != "t_ms")
        .take(8)
        .map(|(k, v)| (k.to_owned(), v.to_string()))
        .collect()
}
