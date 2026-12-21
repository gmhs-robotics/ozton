use serde_json::{Value, json};

use crate::log::{Row, Session};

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

    pub(super) fn check(&self, row: &Row, header: Option<&Row>) -> Result<(), String> {
        if !matches(row, header, IDENTITY_FIELDS, &self.identity) {
            return Err(format!(
                "Multiple pose identities or field maps at row {}; select a camera publisher and tag when applicable",
                row.line
            ));
        }
        if !matches(row, header, CLOCK_FIELDS, &self.clock) {
            return Err(format!("Pose clock changes at row {}", row.line));
        }
        Ok(())
    }

    pub(super) fn shared_clock(&self, other: &Self, origin_us: i128) -> Result<Value, String> {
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

    pub(super) fn check_field_frame(&self, other: &Self) -> Result<(), String> {
        for field in ["field_map_id", "field_map_revision"] {
            if self
                .identity
                .get(field)
                .zip(other.identity.get(field))
                .is_some_and(|(left, right)| left != right)
            {
                return Err(format!("Recorded field maps disagree on {field}"));
            }
        }
        Ok(())
    }
}

pub(super) fn header<'a>(session: &'a Session, source: &str) -> Result<Option<&'a Row>, String> {
    let mut headers = session
        .rows
        .iter()
        .filter(|row| row.kind == "RECORDING_SOURCE" && row.text("source") == source);
    let first = headers.next();
    if headers.any(|row| {
        first.is_some_and(|first| {
            IDENTITY_FIELDS
                .iter()
                .chain(CLOCK_FIELDS)
                .any(|key| first.typed_fields().get(*key) != row.typed_fields().get(*key))
        })
    }) {
        return Err(format!(
            "Conflicting RECORDING_SOURCE declarations for {source}"
        ));
    }
    Ok(first)
}

pub(super) fn field<'a>(row: &'a Row, header: Option<&'a Row>, key: &str) -> Option<&'a Value> {
    row.typed_fields()
        .get(key)
        .or_else(|| header?.typed_fields().get(key))
}

fn text<'a>(value: &'a Value, key: &str) -> Option<&'a str> {
    value.get(key)?.as_str().filter(|label| !label.is_empty())
}

fn fields(row: &Row, header: Option<&Row>, keys: &[&str]) -> Value {
    Value::Object(
        keys.iter()
            .filter_map(|&key| Some((key.to_owned(), field(row, header, key)?.clone())))
            .collect(),
    )
}

fn matches(row: &Row, header: Option<&Row>, keys: &[&str], expected: &Value) -> bool {
    keys.iter()
        .all(|&key| field(row, header, key) == expected.get(key))
}
