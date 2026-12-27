use ozton_log::{ELAPSED_CLOCK, TRACKING_CLOCK};
use serde_json::{json, Value};

use crate::log::{json_value, FieldValue, Row, Session};

const IDENTITY_FIELDS: &[&str] = &["publisher", "tag_id", "field_map_id", "field_map_revision"];
const CLOCK_FIELDS: &[&str] = &["clock", "clock_id"];

pub(super) struct Metadata {
    pub(super) identity: Value,
    pub(super) clock: Value,
}

impl Metadata {
    pub(super) fn read(row: &Row, header: Option<&Row>) -> Self {
        Self {
            identity: fields(row, header, IDENTITY_FIELDS),
            clock: fields(row, header, CLOCK_FIELDS),
        }
    }

    pub(super) fn check(
        &self,
        row: &Row,
        header: Option<&Row>,
    ) -> Result<(), crate::AnalysisError> {
        if !matches(row, header, IDENTITY_FIELDS, &self.identity) {
            return Err(format!(
                "Multiple pose identities or field maps at row {}; select a camera publisher and tag when applicable",
                row.line
            ).into());
        }
        if !matches(row, header, CLOCK_FIELDS, &self.clock) {
            return Err(format!("Pose clock changes at row {}", row.line).into());
        }
        Ok(())
    }

    pub(super) fn shared_clock(
        &self,
        other: &Self,
        origin_us: i128,
    ) -> Result<Value, crate::AnalysisError> {
        // Clock names describe units or epochs. Only the same recorded clock
        // instance identifies timestamps that can be used together directly.
        let clock_id = text(&self.clock, "clock_id");
        let clock = text(&self.clock, "clock");
        if clock_id.is_some() && clock.is_some() && self.clock == other.clock {
            return Ok(json!({
                "basis": "recorded_shared_clock",
                "clock": clock,
                "clock_id": clock_id,
                "common_packet_origin_us": origin_us as u64
            }));
        }
        Err("Provide both elapsed origins for recordings without a declared shared clock".into())
    }

    pub(super) fn use_shared_clock(&mut self, clock_id: &str) {
        if self.clock == json!({"clock": TRACKING_CLOCK}) {
            self.clock = json!({"clock": ELAPSED_CLOCK, "clock_id": clock_id});
        }
    }

    pub(super) fn check_field_frame(&self, other: &Self) -> Result<(), crate::AnalysisError> {
        for field in ["field_map_id", "field_map_revision"] {
            if self
                .identity
                .get(field)
                .zip(other.identity.get(field))
                .is_some_and(|(left, right)| left != right)
            {
                return Err(format!("Recorded field maps disagree on {field}").into());
            }
        }
        Ok(())
    }
}

pub(super) fn header(
    session: &Session,
    stream_id: ozton_log::StreamId,
) -> Result<Option<&Row>, crate::AnalysisError> {
    let mut headers = session
        .rows
        .iter()
        .filter(|row| row.kind == "STREAM_CONTEXT" && row.stream_id == stream_id);
    let first = headers.next();
    if headers.any(|row| {
        first.is_some_and(|first| {
            IDENTITY_FIELDS
                .iter()
                .chain(CLOCK_FIELDS)
                .any(|key| first.value(key).map(json_value) != row.value(key).map(json_value))
        })
    }) {
        return Err(
            format!("Conflicting STREAM_CONTEXT declarations for stream {stream_id}").into(),
        );
    }
    Ok(first)
}

fn field<'a>(row: &'a Row, header: Option<&'a Row>, key: &str) -> Option<FieldValue<'a>> {
    row.value(key).or_else(|| header?.value(key))
}

pub(super) fn label<'a>(row: &'a Row, header: Option<&'a Row>, key: &str) -> Option<&'a str> {
    match field(row, header, key)? {
        FieldValue::Text(label) => Some(label),
        _ => None,
    }
}

fn text<'a>(value: &'a Value, key: &str) -> Option<&'a str> {
    value.get(key)?.as_str().filter(|label| !label.is_empty())
}

fn fields(row: &Row, header: Option<&Row>, keys: &[&str]) -> Value {
    Value::Object(
        keys.iter()
            .filter_map(|&key| Some((key.to_owned(), json_value(field(row, header, key)?))))
            .collect(),
    )
}

fn matches(row: &Row, header: Option<&Row>, keys: &[&str], expected: &Value) -> bool {
    keys.iter().all(|&key| {
        let expected = expected.get(key);
        match field(row, header, key) {
            Some(FieldValue::Text(label)) => expected.and_then(Value::as_str) == Some(label),
            value => value.map(json_value).as_ref() == expected,
        }
    })
}
