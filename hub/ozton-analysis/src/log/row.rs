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
    pub(crate) original: Option<std::sync::Arc<Packet>>,
    fields: std::sync::Arc<[(Box<str>, StoredValue)]>,
}

/// Weak packet identity shared by successive live snapshots. Does not keep
/// the recording or its payload alive after a tab closes.
pub struct PacketKey(std::sync::Weak<[(Box<str>, StoredValue)]>);

impl PacketKey {
    pub fn retained(&self) -> bool {
        self.0.strong_count() > 0
    }
    pub fn matches(&self, row: &Row) -> bool {
        self.0.ptr_eq(&row.packet_key().0)
    }
}

impl Row {
    pub fn from_packet(packet: &Packet, ordinal: usize) -> Self {
        let timestamp_us = packet.micros();
        let time = timestamp_us.map(|t| t as f64 / 1000.0);
        // Remapping zero adds a scalar and can change FlatBuffers alignment.
        let near_limit = packet.stream_id() == 0
            && packet.bytes().len() > wire::MAX_FRAME_LEN - 2 * size_of::<wire::StreamId>();
        let mut preserve = near_limit
            || matches!(packet.kind(), "CAMERA_POSE" | wire::mixed::ORIGINAL)
            || packet
                .record()
                .payload_as_robot_pose()
                .is_some_and(|pose| pose.observation().is_some() || timestamp_us.is_none());
        let mut fields: Vec<_> = packet
            .fields()
            .map(|(key, value)| {
                let value = match (packet.kind(), key, value) {
                    (
                        "STREAM_CONTEXT",
                        "clock",
                        FieldValue::Text("simulation_elapsed_microseconds"),
                    ) => {
                        preserve = true;
                        FieldValue::Text(wire::ELAPSED_CLOCK)
                    }
                    _ => value,
                };
                (Box::<str>::from(key), value.into())
            })
            .chain(time.map(|ms| (Box::<str>::from("t_ms"), StoredValue::Number(ms))))
            .collect();
        // When a field is repeated, keep its last value, as in the JSON export.
        fields.reverse();
        fields.sort_by(|a, b| a.0.cmp(&b.0));
        let count = fields.len();
        fields.dedup_by(|a, b| a.0 == b.0);
        let kind = match packet.kind() {
            "SIM_PIECES" => wire::observation::FIELD_OBJECTS,
            "SIM_BODIES" => wire::observation::BODY_POSES,
            "SIM_SCORE" => wire::observation::FIELD_SCORE,
            "SIM_DISPLAY" => wire::observation::DISPLAY_FRAME,
            kind => kind,
        };
        // Retain a frame only where the indexed values cannot reproduce it.
        preserve |= fields.len() != count || kind != packet.kind();
        Self {
            kind: kind.into(),
            original: preserve.then(|| std::sync::Arc::new(packet.clone())),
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
            wire::PoseMethod::Truth => "truth",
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

    /// Preserve absent flags when comparing recordings from different firmware versions.
    pub fn flag(&self, key: &str) -> Option<bool> {
        match self.num(key) {
            Some(1.0) => Some(true),
            Some(0.0) => Some(false),
            _ => match self.text(key) {
                "true" => Some(true),
                "false" => Some(false),
                _ => None,
            },
        }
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

    /// Cloned live windows share packet storage. An independently decoded
    /// recording may reuse both the timestamp and the ordinal.
    pub fn packet_key(&self) -> PacketKey {
        PacketKey(std::sync::Arc::downgrade(&self.fields))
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
