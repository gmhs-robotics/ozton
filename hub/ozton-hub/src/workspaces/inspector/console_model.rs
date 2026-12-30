//! Structured Console log indexing, filtering, inline field flattening, and JSON serialization.

use std::collections::BTreeSet;

use ozton_analysis::analysis;

use crate::log::{FieldValue, Row, Session};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum ConsoleCategory {
    #[default]
    All,
    Errors,
    Warnings,
    Ozton,
    Sensors,
    Competition,
}

impl ConsoleCategory {
    pub(crate) const ALL: [Self; 6] = [
        Self::All,
        Self::Errors,
        Self::Warnings,
        Self::Ozton,
        Self::Sensors,
        Self::Competition,
    ];

    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::All => "All",
            Self::Errors => "Errors",
            Self::Warnings => "Warnings",
            Self::Ozton => "Ozton",
            Self::Sensors => "Sensors",
            Self::Competition => "Robot mode",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ConsoleSeverity {
    Info,
    Warn,
    Error,
}

#[derive(Clone, Debug)]
pub(crate) struct ConsoleEntry {
    pub(crate) row_index: usize,
    pub(crate) timestamp_s: f64,
    pub(crate) kind: String,
    pub(crate) stream: String,
    pub(crate) severity: ConsoleSeverity,
    pub(crate) is_ozton: bool,
    pub(crate) is_sensor: bool,
    pub(crate) is_competition: bool,
    pub(crate) summary: String,
    pub(crate) search_blob: String,
}

impl ConsoleEntry {
    pub(crate) fn matches(&self, category: ConsoleCategory, query_lower: &str) -> bool {
        let cat_ok = match category {
            ConsoleCategory::All => !self.is_sensor || self.severity != ConsoleSeverity::Info,
            ConsoleCategory::Errors => self.severity == ConsoleSeverity::Error,
            ConsoleCategory::Warnings => {
                matches!(
                    self.severity,
                    ConsoleSeverity::Warn | ConsoleSeverity::Error
                )
            }
            ConsoleCategory::Ozton => self.is_ozton,
            ConsoleCategory::Sensors => self.is_sensor,
            ConsoleCategory::Competition => self.is_competition,
        };
        if !cat_ok {
            return false;
        }
        query_lower.is_empty() || self.search_blob.contains(query_lower)
    }
}

#[derive(Clone, Debug)]
pub(crate) enum ConsoleFlatItem {
    Entry(usize),
    Actions {
        row_index: usize,
        timestamp_s: f64,
    },
    Field {
        row_index: usize,
        key: String,
        value: String,
    },
}

const MAX_SENSOR_CONSOLE_ROWS: usize = 600;

pub(crate) fn build_console_entries(s: &Session) -> Vec<ConsoleEntry> {
    let mut entries = Vec::new();
    let mut sensor_rows = 0usize;

    // Sample stride if a recording has many sensor rows so Console stays instant.
    let total_sensor_candidates = s.rows.iter().filter(|r| is_sensor_kind(&r.kind)).count();
    let sensor_stride = (total_sensor_candidates / MAX_SENSOR_CONSOLE_ROWS).max(1);
    let mut sensor_seen = 0usize;

    for (idx, row) in s.rows.iter().enumerate() {
        let is_ozton = is_ozton_kind(&row.kind);
        let is_sensor = is_sensor_kind(&row.kind);
        let is_competition = is_competition_kind(&row.kind);
        let severity = classify_severity(row);
        let is_event = analysis::event(row);

        let include = if is_event || is_ozton || is_competition || severity != ConsoleSeverity::Info
        {
            true
        } else if is_sensor {
            sensor_seen += 1;
            if sensor_seen.is_multiple_of(sensor_stride) && sensor_rows < MAX_SENSOR_CONSOLE_ROWS {
                sensor_rows += 1;
                true
            } else {
                false
            }
        } else {
            false
        };

        if !include {
            continue;
        }

        let stream = row.identity();
        let summary = summarize_row(row);
        let search_blob = format!(
            "{} {} {}",
            row.kind.to_ascii_lowercase(),
            stream.to_ascii_lowercase(),
            summary.to_ascii_lowercase()
        );
        entries.push(ConsoleEntry {
            row_index: idx,
            timestamp_s: row.time.unwrap_or(0.0),
            kind: row.kind.clone(),
            stream,
            severity,
            is_ozton,
            is_sensor,
            is_competition,
            summary,
            search_blob,
        });
    }
    entries
}

pub(crate) fn flatten_console_items(
    s: &Session,
    entries: &[ConsoleEntry],
    category: ConsoleCategory,
    query: &str,
    expanded: &BTreeSet<usize>,
) -> Vec<ConsoleFlatItem> {
    let query_lower = query.trim().to_ascii_lowercase();
    let mut flat = Vec::new();
    for (entry_idx, entry) in entries.iter().enumerate() {
        if !entry.matches(category, &query_lower) {
            continue;
        }
        flat.push(ConsoleFlatItem::Entry(entry_idx));
        if expanded.contains(&entry.row_index) {
            flat.push(ConsoleFlatItem::Actions {
                row_index: entry.row_index,
                timestamp_s: entry.timestamp_s,
            });
            if let Some(row) = s.rows.get(entry.row_index) {
                for (k, v) in row.fields() {
                    flat.push(ConsoleFlatItem::Field {
                        row_index: entry.row_index,
                        key: k.to_owned(),
                        value: v.to_string(),
                    });
                }
            }
        }
    }
    flat
}

pub(crate) fn row_to_json(row: &Row) -> String {
    let value = analysis::row(row);
    serde_json::to_string_pretty(&value).unwrap_or_else(|_| value.to_string())
}

fn is_ozton_kind(kind: &str) -> bool {
    matches!(
        kind,
        "PATH_PLAN"
            | "PATH_END"
            | "PATH_RESULT"
            | "ROUTE_START"
            | "ROUTE_END"
            | "LOCALIZATION_REGISTER"
            | "LOCALIZATION_RESET"
            | "DSR"
            | "MOTION_GUIDANCE"
            | "PROFILE"
            | "EVENT"
            | "TELEMETRY_GAP"
    )
}

fn is_sensor_kind(kind: &str) -> bool {
    matches!(
        kind,
        "LOCALIZATION_RANGE" | "DISTANCE_PACKET" | "IMU" | "MOTOR" | "BATTERY" | "TRACKING_WHEEL"
    )
}

fn is_competition_kind(kind: &str) -> bool {
    matches!(kind, "COMPETITION_STATUS" | "MODE" | "FIELD_SCORE")
}

fn classify_severity(row: &Row) -> ConsoleSeverity {
    let level = row.text("level");
    if level.eq_ignore_ascii_case("ERROR")
        || row.kind == "TELEMETRY_GAP"
        || (row.kind == "PATH_RESULT" && row.flag("passed") == Some(false))
        || (row.kind == "PATH_END" && row.text("state") != "complete")
        || row.value("read_ok") == Some(FieldValue::Bool(false))
        || row.num("over_temp") == Some(1.0)
        || row.value("over_temp") == Some(FieldValue::Bool(true))
    {
        ConsoleSeverity::Error
    } else if level.eq_ignore_ascii_case("WARN")
        || row.num("current_limited") == Some(1.0)
        || row.value("current_limited") == Some(FieldValue::Bool(true))
        || (row.kind == "LOCALIZATION_RANGE" && row.text("status") == "rejected")
        || (row.kind == "DSR" && row.text("status").contains("reject"))
        || (row.kind == "PROFILE" && row.unsigned("over_budget").unwrap_or(0) > 0)
    {
        ConsoleSeverity::Warn
    } else {
        ConsoleSeverity::Info
    }
}

pub(super) fn summarize_row(row: &Row) -> String {
    let measurement = |key: &str, scale: f64, precision: usize, unit: &str| {
        row.num(key).map_or_else(
            || "—".to_owned(),
            |v| format!("{:.*}{unit}", precision, v * scale),
        )
    };
    match row.kind.as_str() {
        "PATH_PLAN" => format!(
            "path_id={} len={} dur={} guidance={}",
            row.display("path_id"),
            measurement("length_m", 1., 2, "m"),
            measurement("duration_s", 1., 2, "s"),
            row.text("guidance")
        ),
        "PATH_END" => {
            let reason = row.text("reason");
            if reason.is_empty() {
                format!(
                    "path_id={} state={}",
                    row.display("path_id"),
                    row.text("state")
                )
            } else {
                format!(
                    "path_id={} state={} reason={reason}",
                    row.display("path_id"),
                    row.text("state")
                )
            }
        }
        "PATH_RESULT" => format!(
            "path_id={} err={} passed={}",
            row.display("path_id"),
            measurement("error_m", 1000., 1, "mm"),
            row.display("passed")
        ),
        "ROUTE_START" | "ROUTE_END" => {
            let name = row
                .label("route")
                .or_else(|| row.label("name"))
                .unwrap_or("");
            let outcome = row
                .label("outcome")
                .or_else(|| row.label("status"))
                .unwrap_or("");
            format!("{name} {outcome}").trim().to_owned()
        }
        "COMPETITION_STATUS" | "MODE" => {
            let mode = row
                .label("mode")
                .or_else(|| row.label("state"))
                .unwrap_or("");
            let src = row.text("source");
            if src.is_empty() {
                format!("mode={mode}")
            } else {
                format!("mode={mode} ({src})")
            }
        }
        "PROFILE" => format!(
            "stage={} n={} avg={} window_p95≤{} max={} over={}",
            row.text("stage"),
            row.display("count"),
            measurement("mean_us", 0.001, 2, "ms"),
            measurement("p95_upper_us", 0.001, 2, "ms"),
            measurement("max_us", 0.001, 2, "ms"),
            row.display("over_budget")
        ),
        "LOCALIZATION_RANGE" => format!(
            "idx={} {} dist={} res={} {}",
            row.display("index"),
            row.text("status"),
            measurement("distance_m", 1., 3, "m"),
            measurement("residual_m", 1000., 1, "mm"),
            row.text("reason")
        )
        .trim()
        .to_owned(),
        "MOTOR" => format!(
            "P{} {} {} {} {}",
            row.display("port"),
            row.text("name"),
            measurement("rpm", 1., 0, "rpm"),
            measurement("current_a", 1., 1, "A"),
            measurement("temp_c", 1., 0, "°C"),
        ),
        "DSR" => format!("status={}", row.text("status")),
        _ => analysis::event_title(row),
    }
}
