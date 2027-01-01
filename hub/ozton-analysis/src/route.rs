//! Interpret current and historical route events at the recording seam.
use crate::log::Row;
mod history;
pub use history::{History, Run};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouteEvent {
    Required,
    Started,
    Completed,
    Aborted,
    Failed,
    Unknown,
}

/// Original event and the route description without the event prefix.
#[derive(Debug, Clone, Copy)]
pub struct RouteMessage<'a> {
    pub event: RouteEvent,
    pub raw: &'a str,
    pub description: &'a str,
    structured: bool,
}

impl<'a> RouteMessage<'a> {
    /// Keep the runtime's quoting for exact comparisons across events.
    pub fn label(self) -> &'a str {
        let value = self.description;
        if self.structured || (value.starts_with('"') && value.ends_with('"')) {
            return value;
        }
        match self.event {
            RouteEvent::Started => value.rsplit_once(", alliance=").map_or(value, |v| v.0),
            RouteEvent::Failed => value.rsplit_once(" stopped (").map_or_else(
                || value.strip_suffix(" timed out").unwrap_or(value),
                |v| v.0,
            ),
            _ => value,
        }
    }

    pub fn display_name(self) -> String {
        let label = self.label();
        if label.is_empty() {
            return "route".into();
        }
        if self.structured {
            return label.to_owned();
        }
        serde_json::from_str::<String>(label).unwrap_or_else(|_| label.trim_matches('"').to_owned())
    }
}

pub(crate) fn collect_name(row: &Row, names: &mut Vec<String>) {
    let Some(message) = RouteEvent::read(row) else {
        return;
    };
    if message.event == RouteEvent::Started && !message.label().trim().is_empty() {
        let name = message.display_name();
        if !names.contains(&name) {
            names.push(name);
        }
    }
}

impl RouteEvent {
    pub fn read(row: &Row) -> Option<RouteMessage<'_>> {
        if matches!(row.kind.as_str(), "ROUTE_START" | "ROUTE_END") {
            let field = |keys: &[&str]| {
                keys.iter()
                    .find_map(|key| row.label(key).filter(|v| !v.is_empty()))
            };
            let description = field(&["route", "name", "label"]).unwrap_or("");
            let (event, raw) = if row.kind == "ROUTE_START" {
                (Self::Started, description)
            } else {
                let raw = field(&["outcome", "status", "state", "reason"]).unwrap_or("unknown");
                let event = match raw.trim().to_ascii_lowercase().as_str() {
                    "completed" | "complete" | "ok" | "success" | "succeeded" | "passed" => {
                        Self::Completed
                    }
                    "cancelled" | "canceled" | "aborted" | "abort" | "interrupted" => Self::Aborted,
                    "failed" | "fail" | "fault" | "error" | "timed out" | "timeout" | "stopped" => {
                        Self::Failed
                    }
                    _ => Self::Unknown,
                };
                (event, raw)
            };
            return Some(RouteMessage {
                event,
                raw,
                description,
                structured: true,
            });
        }
        if row.kind != "EVENT" || row.text("source") != "autonomous" {
            return None;
        }
        let raw = row.label("message").or_else(|| row.label("text"))?;
        let (event, description) = if raw == "Autonomous route required" {
            (Self::Required, "")
        } else if let Some(name) = raw.strip_prefix("Starting route ") {
            (Self::Started, name)
        } else if let Some(name) = raw.strip_prefix("Completed route ") {
            (Self::Completed, name)
        } else if let Some(name) = raw.strip_prefix("Aborted route ") {
            (Self::Aborted, name)
        } else if let Some(name) = raw.strip_prefix("Failed route ") {
            (Self::Failed, name)
        } else if raw.starts_with("Auton stopped")
            || raw.contains("timed out")
            || (raw.starts_with("Route ") && raw.contains(" stopped ("))
        {
            (Self::Failed, raw.strip_prefix("Route ").unwrap_or(""))
        } else {
            return None;
        };
        Some(RouteMessage {
            event,
            raw,
            description: description.trim(),
            structured: false,
        })
    }
}

#[cfg(test)]
mod tests;
