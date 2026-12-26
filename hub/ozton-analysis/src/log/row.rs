use std::fmt::Write as _;

pub use ozton_log::Value as FieldValue;
use ozton_log::{self as wire, Packet};

use super::json_value;

#[derive(Debug, Clone)]
enum StoredValue {
    Text(Box<str>),
    Bytes(std::sync::Arc<[u8]>),
    Bool(bool),
    Unsigned(u64),
    Signed(i64),
    Number(f64),
}

impl StoredValue {
    fn as_value(&self) -> FieldValue<'_> {
        match self {
            Self::Text(value) => FieldValue::Text(value),
            Self::Bytes(value) => FieldValue::Bytes(value),
            Self::Bool(value) => FieldValue::Bool(*value),
            Self::Unsigned(value) => FieldValue::Unsigned(*value),
            Self::Signed(value) => FieldValue::Signed(*value),
            Self::Number(value) => FieldValue::Number(*value),
        }
    }
}

impl From<wire::Value<'_>> for StoredValue {
    fn from(value: wire::Value<'_>) -> Self {
        match value {
            FieldValue::Text(value) => Self::Text(value.into()),
            FieldValue::Bytes(value) => Self::Bytes(value.into()),
            FieldValue::Bool(value) => Self::Bool(value),
            FieldValue::Unsigned(value) => Self::Unsigned(value),
            FieldValue::Signed(value) => Self::Signed(value),
            FieldValue::Number(value) => Self::Number(value),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Row {
    pub kind: String,
    pub line: usize,
    pub stream_id: wire::StreamId,
    pub timestamp_us: Option<u64>,
    pub time: Option<f64>,
    fields: std::sync::Arc<[(Box<str>, StoredValue)]>,
}

impl Row {
    pub fn from_packet(packet: &Packet, ordinal: usize) -> Self {
        let timestamp_us = packet.micros();
        let time = timestamp_us.map(|t| t as f64 / 1000.0);
        let mut fields: Vec<_> = packet
            .fields()
            .map(|(key, value)| {
                let value = match (packet.kind(), key, value) {
                    (
                        "STREAM_CONTEXT",
                        "clock",
                        FieldValue::Text("simulation_elapsed_microseconds"),
                    ) => FieldValue::Text(wire::ELAPSED_CLOCK),
                    _ => value,
                };
                (Box::<str>::from(key), value.into())
            })
            .chain(time.map(|ms| (Box::<str>::from("t_ms"), StoredValue::Number(ms))))
            .collect();
        // When a field is repeated, keep its last value, as in the JSON export.
        fields.reverse();
        fields.sort_by(|a, b| a.0.cmp(&b.0));
        fields.dedup_by(|a, b| a.0 == b.0);
        Self {
            kind: match packet.kind() {
                "SIM_PIECES" => wire::observation::FIELD_OBJECTS,
                "SIM_BODIES" => wire::observation::BODY_POSES,
                "SIM_SCORE" => wire::observation::FIELD_SCORE,
                "SIM_DISPLAY" => wire::observation::DISPLAY_FRAME,
                kind => kind,
            }
            .into(),
            line: ordinal,
            stream_id: packet.stream_id(),
            time,
            timestamp_us,
            fields: fields.into(),
        }
    }

    pub fn robot_pose(&self) -> Option<wire::RobotPose> {
        if self.kind != "ROBOT_POSE" {
            return None;
        }
        wire::RobotPose::from_fields(|key| self.value(key))
    }

    /// Selector names used by the Hub. The wire payload carries a measurement method.
    pub fn pose_role(&self) -> Option<&'static str> {
        if self.kind != "ROBOT_POSE" {
            return None;
        }
        Some(match wire::PoseMethod::parse(self.text("method"))? {
            wire::PoseMethod::Estimated => "robot",
            wire::PoseMethod::Truth => "simulation",
            wire::PoseMethod::Observed => "camera",
            wire::PoseMethod::Fused => "fusion",
        })
    }

    pub fn value(&self, key: &str) -> Option<FieldValue<'_>> {
        let index = self
            .fields
            .binary_search_by(|(name, _)| name.as_ref().cmp(key))
            .ok()?;
        Some(self.fields[index].1.as_value())
    }

    pub fn bytes(&self, key: &str) -> Option<&[u8]> {
        match self.value(key)? {
            FieldValue::Bytes(value) => Some(value),
            _ => None,
        }
    }

    pub fn text(&self, key: &str) -> &str {
        self.label(key).unwrap_or_default()
    }

    pub fn label(&self, key: &str) -> Option<&str> {
        match self.value(key) {
            Some(FieldValue::Text(value)) => Some(value),
            _ => None,
        }
    }

    pub fn display(&self, key: &str) -> FieldValue<'_> {
        self.value(key).unwrap_or(FieldValue::Text(""))
    }

    pub fn num(&self, key: &str) -> Option<f64> {
        self.value(key)?.as_number()
    }

    pub fn unsigned(&self, key: &str) -> Option<u64> {
        match self.value(key)? {
            FieldValue::Unsigned(value) => Some(value),
            FieldValue::Signed(value) => u64::try_from(value).ok(),
            _ => None,
        }
    }

    pub fn fields(&self) -> impl Iterator<Item = (&str, FieldValue<'_>)> {
        self.fields
            .iter()
            .map(|(key, value)| (key.as_ref(), value.as_value()))
    }

    pub(crate) fn json_fields(&self) -> serde_json::Map<String, serde_json::Value> {
        self.fields()
            .map(|(key, value)| (key.into(), json_value(value)))
            .collect()
    }

    pub fn identity(&self) -> String {
        let mut identity = String::new();
        self.write_identity(&mut identity);
        identity
    }

    pub(super) fn write_identity(&self, identity: &mut String) {
        identity.clear();
        identity.push_str(&self.kind);
        let mut delimiter = " [";
        for key in ["source", "port", "index", "name", "axis", "stage"] {
            if let Some(value) = self
                .value(key)
                .or_else(|| {
                    (key == "source")
                        .then(|| self.pose_role())
                        .flatten()
                        .map(FieldValue::Text)
                })
                .filter(|value| *value != FieldValue::Text(""))
            {
                write!(identity, "{delimiter}{key}={value}").expect("writing to a String");
                delimiter = " ";
            }
        }
        if delimiter == " " {
            identity.push(']');
        }
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    #[test]
    fn shared_fields_preserve_last_value_and_text_and_json_projections() {
        let mut frame = Vec::new();
        wire::encode(
            &mut frame,
            "MOTOR",
            Some(Duration::from_millis(5)),
            [
                ("port", FieldValue::Unsigned(2)),
                ("port", FieldValue::Signed(3)),
                ("name", FieldValue::Text("0012")),
                ("seq", FieldValue::Unsigned(u64::MAX)),
                ("voltage_v", FieldValue::Number(f64::NAN)),
                ("read_ok", FieldValue::Bool(false)),
                ("t_ms", FieldValue::Unsigned(0)),
            ],
        )
        .unwrap();
        let mut decoder = wire::Decoder::default();
        decoder.push(&frame);
        let row = Row::from_packet(&decoder.next().unwrap(), 1);

        assert_eq!(row.identity(), "MOTOR [port=3 name=0012]");
        assert_eq!(row.unsigned("port"), Some(3));
        assert_eq!(row.unsigned("seq"), Some(u64::MAX));
        assert_eq!(row.num("read_ok"), Some(0.0));
        assert_eq!(row.num("voltage_v"), None);
        assert_eq!(row.display("voltage_v").to_string(), "NaN");
        assert_eq!(
            serde_json::Value::Object(row.json_fields()),
            serde_json::json!({
                "port": 3,
                "name": "0012",
                "seq": u64::MAX,
                "voltage_v": null,
                "read_ok": false,
                "t_ms": 5.0
            })
        );
    }
}
