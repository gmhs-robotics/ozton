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

impl RouteEvent {
    pub fn read(row: &Row) -> Option<(Self, &str)> {
        if row.kind != "EVENT" || row.text("source") != "autonomous" {
            return None;
        }
        let message = row.label("message").or_else(|| row.label("text"))?;
        let event = if message == "Autonomous route required" {
            Self::Required
        } else if message.starts_with("Starting route ") {
            Self::Started
        } else if message.starts_with("Completed route ") {
            Self::Completed
        } else if message.starts_with("Aborted route ") {
            Self::Aborted
        } else if message.starts_with("Failed route ")
            || message.starts_with("Auton stopped")
            || (message.starts_with("Route ") && message.contains(" stopped ("))
            || message.contains("timed out")
        {
            Self::Failed
        } else {
            return None;
        };
        Some((event, message))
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
            assert_eq!(RouteEvent::read(&terminal), Some((expected, end)));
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
