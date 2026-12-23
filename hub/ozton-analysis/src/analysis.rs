//! Run reconstruction. All facts refer to recorded observations, never ground truth.
use std::collections::BTreeMap;

use serde_json::{json, Value};

use crate::log::{Row, Session};
pub fn event(r: &Row) -> bool {
    matches!(
        r.kind.as_str(),
        "EVENT"
            | "TEXT"
            | "TELEMETRY_GAP"
            | "PATH_END"
            | "LOCALIZATION_REGISTER"
            | "BUILD"
            | "SESSION"
    ) || matches!(r.text("level"), "WARN" | "ERROR")
}
pub fn event_title(r: &Row) -> String {
    if !r.text("message").is_empty() {
        format!("{}: {}", r.text("source"), r.text("message"))
    } else if r.kind == "LOCALIZATION_REGISTER" {
        format!(
            "Field registration ({}, {}, {} rad)",
            r.display("start_x_m"),
            r.display("start_y_m"),
            r.display("start_heading_rad")
        )
    } else {
        format!("{} {}", r.kind, r.display("status"))
    }
}
pub fn row(r: &Row) -> Value {
    json!({"time_s":r.time,"timestamp_us":r.timestamp_us,"line":r.line,"kind":r.kind,"stream":r.identity(),"stream_id":r.stream_id,"fields":r.json_fields()})
}
pub fn stats(samples: &[[f64; 2]]) -> Value {
    if samples.is_empty() {
        return json!({"count":0});
    }
    let n = samples.len();
    let mean = samples.iter().map(|p| p[1]).sum::<f64>() / n as f64;
    let rms = (samples.iter().map(|p| p[1].powi(2)).sum::<f64>() / n as f64).sqrt();
    let mut values: Vec<_> = samples.iter().map(|p| p[1]).collect();
    values.sort_by(f64::total_cmp);
    json!({"count":n,"first_s":samples[0][0],"last_s":samples[n-1][0],"min":values[0],"max":values[n-1],"mean":mean,"rms":rms,"p95":values[((n-1) as f64*0.95).ceil() as usize]})
}
pub fn summary(s: &Session) -> Value {
    let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
    let mut warnings = 0;
    let mut errors = 0;
    let mut routes = Vec::new();
    let mut active_route: Option<&Row> = None;
    let mut paths: BTreeMap<u64, Value> = BTreeMap::new();
    let mut loss: BTreeMap<String, u64> = BTreeMap::new();
    let mut ranges: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    let mut ports: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    let mut corrections: BTreeMap<String, usize> = BTreeMap::new();
    let mut profile: BTreeMap<String, Value> = BTreeMap::new();
    for r in &s.rows {
        *kinds.entry(&r.kind).or_default() += 1;
        if r.kind == "TELEMETRY_GAP" {
            for key in ["dropped_rows", "corrupt_frames"] {
                if let Some(count) = r.unsigned(key) {
                    let total = loss.entry(format!("{}.{key}", r.kind)).or_default();
                    *total = total.saturating_add(count);
                }
            }
        }
        if let Some(id) = r.unsigned("path_id") {
            let path=paths.entry(id).or_insert_with(||json!({"path_id":id,"plan":null,"samples":[],"result":null,"timing":null,"end":null}));
            match r.kind.as_str() {
                "PATH_PLAN" => path["plan"] = row(r),
                "PATH_SAMPLE" => {
                    if let Some(samples) = path["samples"].as_array_mut() {
                        samples.push(row(r));
                    }
                }
                "PATH_RESULT" => path["result"] = row(r),
                "PATH_TIMING" => path["timing"] = row(r),
                "PATH_END" => path["end"] = row(r),
                _ => {}
            }
        }
        match r.text("level") {
            "WARN" => warnings += 1,
            "ERROR" => errors += 1,
            _ => {}
        }
        if r.kind == "EVENT" && r.text("source") == "autonomous" {
            let message = r.text("message");
            if message.starts_with("Starting route") {
                if let Some(old) = active_route.replace(r) {
                    routes
                        .push(json!({"start":row(old),"outcome":"unknown: another route started"}));
                }
            } else if message.starts_with("Completed route")
                || message.starts_with("Failed route")
                || message.starts_with("Aborted route")
                || message.contains("timed out")
            {
                let start = active_route.take();
                routes.push(json!({"start":start.map(row),"end":row(r),"duration_s":start.and_then(|a|Some(r.time?-a.time?)),"outcome":message}));
            }
        }
        if r.kind == "LOCALIZATION_RANGE" {
            let key = format!("{} {}", r.display("status"), r.text("reason"));
            *ranges
                .entry(r.display("index").to_string())
                .or_default()
                .entry(key)
                .or_default() += 1;
        }
        if r.kind == "DISTANCE_PACKET" {
            let key = format!("read_ok={}", r.display("read_ok"));
            *ports
                .entry(r.display("port").to_string())
                .or_default()
                .entry(key)
                .or_default() += 1;
        }
        if r.kind == "LOCALIZATION" {
            *corrections
                .entry(format!("{} / {}", r.text("trust"), r.text("correction")))
                .or_default() += 1;
        }
        if r.kind == "PROFILE" {
            if let Some(max) = r.num("max_us") {
                let stage = r.text("stage");
                if profile
                    .get(stage)
                    .and_then(|v| v["max_us"].as_f64())
                    .is_none_or(|v| max > v)
                {
                    profile.insert(stage.into(),json!({"max_us":max,"line":r.line,"time_s":r.time,"budget_fraction":max/10000.0}));
                }
            }
        }
    }
    if let Some(start) = active_route {
        routes.push(json!({"start":row(start),"outcome":"unknown: no terminal event recorded"}));
    }
    let mut modes = Vec::new();
    for &index in s.streams.get(s.competition_stream()).into_iter().flatten() {
        let r = &s.rows[index];
        let mode = r.text("mode");
        let Some(time) = r.time else { continue };
        if !mode.is_empty()
            && modes
                .last()
                .is_none_or(|&(previous, _, _, _)| previous != mode)
        {
            modes.push((mode, time, r.line, r.text("source")));
        }
    }
    let mode_intervals:Vec<_>=modes.iter().enumerate().map(|(i,(mode,start,line,source))|{
        let end=modes.get(i+1).map(|v|v.1).unwrap_or(s.duration);
        json!({"mode":mode,"source":source,"start_s":start,"end_s":end,"duration_s":end-start,"line":line,"end_observed":i+1<modes.len()})
    }).collect();
    let registration: Vec<_> = s
        .rows
        .iter()
        .filter(|r| r.kind == "LOCALIZATION_REGISTER")
        .map(row)
        .collect();
    let first_pose = s
        .rows
        .iter()
        .find(|r| r.pose_role() == Some("robot"))
        .map(row);
    let build = s.rows.iter().find(|r| r.kind == "BUILD").map(row);
    let metrics: BTreeMap<_, _> = s
        .series
        .iter()
        .filter(|(k, _)| {
            k.starts_with("BATTERY.")
                || k.starts_with("LOCALIZATION.")
                || k.ends_with(".residual_m")
                || k.ends_with(".error_m")
                || k.ends_with(".error_rad")
        })
        .map(|(k, v)| (k, stats(v)))
        .collect();
    let events: Vec<_> = s
        .rows
        .iter()
        .filter(|r| event(r))
        .take(200)
        .map(row)
        .collect();
    let stream_sources: Vec<_> = s.stream_sources.iter().map(|(id, source)| {
        json!({"stream_id": id, "category": source.map(ozton_log::Source::label)})
    }).collect();
    json!({"stream_sources":stream_sources,"duration_s":s.duration,"decoded_rows":s.rows.len(),"invalid_or_truncated":s.skipped,
        "recording_integrity":s.recording_integrity,
        "tracking_clock_offset_ms":s.tracking_offset_ms,"build":build,"record_counts":kinds,
        "first_pose":first_pose,"registration":registration,"mode_intervals":mode_intervals,"routes":routes,
        "warnings":warnings,"errors":errors,"paths":paths.into_values().collect::<Vec<_>>(),"recording_loss":loss,"range_status_counts":ranges,"distance_port_counts":ports,
        "localization_status_counts":corrections,"profile_peak_by_stage":profile,"metrics":metrics,"events_preview":events,
        "limitations":["No independent ground truth; pose and ranges are estimates/measurements.","Record counts are not necessarily distinct physical packets.","A mode interval ending at EOF has no observed transition.","Profile budget fractions use the 10 ms reference, not per-stage deadlines.","Scoring, collision and match outcome are unknown unless explicitly logged."]})
}
