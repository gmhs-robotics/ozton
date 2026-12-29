//! Interpret current and historical route events at the recording seam.
use crate::log::Row;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouteEvent {
    Required,
    Started,
    Completed,
    Aborted,
    Failed,
}

/// Original event and the route description without the event prefix.
#[derive(Debug, Clone, Copy)]
pub struct RouteMessage<'a> {
    pub event: RouteEvent,
    pub raw: &'a str,
    pub description: &'a str,
}

impl<'a> RouteMessage<'a> {
    /// Keep the runtime's quoting for exact comparisons across events.
    pub fn label(self) -> &'a str {
        let value = self.description;
        match self.event {
            RouteEvent::Started => value.rsplit_once(", alliance=").map_or(value, |v| v.0),
            RouteEvent::Failed => value.rsplit_once(" stopped (").map_or(value, |v| v.0),
            _ => value,
        }
    }

    pub fn display_name(self) -> String {
        let label = self.label();
        if label.is_empty() {
            return "route".into();
        }
        serde_json::from_str::<String>(label).unwrap_or_else(|_| label.trim_matches('"').to_owned())
    }
}

impl RouteEvent {
    pub fn read(row: &Row) -> Option<RouteMessage<'_>> {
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
        })
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ozton_log::{encode, Decoder, Value};

    use super::*;
    use crate::{analysis, log::Session};

    fn event(source: &str, message: &str, seconds: u64) -> Row {
        let mut data = Vec::new();
        encode(
            &mut data,
            "EVENT",
            Some(Duration::from_secs(seconds)),
            [
                ("source", Value::Text(source)),
                ("message", Value::Text(message)),
            ],
        )
        .unwrap();
        let mut decoder = Decoder::default();
        decoder.push(&data);
        Row::from_packet(&decoder.next().unwrap(), seconds as usize + 1)
    }

    #[test]
    fn labels_match_even_with_metadata_and_quoted_punctuation() {
        let start = event(
            "autonomous",
            r#"Starting route "Left, \"A\"", alliance=Blue, side=Left"#,
            0,
        );
        let end = event("autonomous", r#"Completed route "Left, \"A\"""#, 1);
        let parsed = RouteEvent::read(&start).unwrap();
        assert_eq!(parsed.label(), RouteEvent::read(&end).unwrap().label());
        assert_eq!(parsed.display_name(), r#"Left, "A""#);
    }

    #[test]
    fn summaries_keep_terminal_events_and_ignore_unrelated_sources() {
        for (end, expected) in [
            (
                r#"Route "Left" stopped (sensor disconnected)"#,
                RouteEvent::Failed,
            ),
            ("Failed route Left", RouteEvent::Failed),
            ("Route Left timed out", RouteEvent::Failed),
            ("Auton stopped", RouteEvent::Failed),
            ("Completed route Left", RouteEvent::Completed),
            ("Aborted route Left", RouteEvent::Aborted),
        ] {
            let terminal = event("autonomous", end, 2);
            let parsed = RouteEvent::read(&terminal).unwrap();
            assert_eq!((parsed.event, parsed.raw), (expected, end));
            let rows = vec![
                event("autonomous", "Starting route Left", 0),
                event("driver", "Completed route Other", 1),
                terminal,
            ];
            let summary = analysis::summary(&Session::from_rows(rows, 0));
            assert_eq!(summary["routes"][0]["outcome"], end);
            assert_eq!(summary["routes"][0]["duration_s"], 2.);
        }
    }
}
