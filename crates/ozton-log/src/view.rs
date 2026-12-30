use super::{
    PREFIX, PoseMethod, RobotPose, SYNC, Source, StreamId, Value, crc, decode::frame_len, flat,
};

/// A validated record with its original, transport-independent frame.
#[derive(Clone, Debug)]
pub struct Packet {
    bytes: Vec<u8>,
}

impl Packet {
    pub fn from_frame(frame: &[u8]) -> Option<Self> {
        if !frame.starts_with(&SYNC) || frame_len(frame)? != frame.len() {
            return None;
        }
        Self::from_sized_frame(frame)
    }

    pub(super) fn from_sized_frame(frame: &[u8]) -> Option<Self> {
        let checksum = frame.len() - 2;
        let expected = u16::from_le_bytes(frame[checksum..].try_into().ok()?);
        let payload = &frame[PREFIX..checksum];
        if crc(&frame[SYNC.len()..checksum]) != expected
            || !flat::record_buffer_has_identifier(payload)
        {
            return None;
        }
        let record = flat::root_as_record(payload).ok()?;
        match record.payload_type() {
            flat::Payload::StreamSource => {
                Source::from_flat(record.payload_as_stream_source()?.category())?;
                if record.timestamp_us().is_some() {
                    return None;
                }
            }
            flat::Payload::RobotPose => {
                let pose = record.payload_as_robot_pose()?;
                RobotPose::from_flat(pose)?;
                valid_fields(pose.fields(), |name| {
                    super::pose::check_context_name(name, pose.observation().is_some()).is_ok()
                })?;
            }
            flat::Payload::CameraPose => {
                record.payload_as_camera_pose()?;
            }
            flat::Payload::Event => {
                let event = record.payload_as_event()?;
                super::encode::check_event_kind(event.kind()).ok()?;
                valid_fields(event.fields(), |_| true)?;
            }
            _ => return None,
        }
        Some(Self {
            bytes: frame.to_vec(),
        })
    }

    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    pub fn record(&self) -> flat::Record<'_> {
        // SAFETY: construction verifies the identifier and payload. The bytes are immutable.
        unsafe { flat::root_as_record_unchecked(&self.bytes[PREFIX..self.bytes.len() - 2]) }
    }

    pub fn stream_id(&self) -> StreamId {
        self.record().stream_id()
    }

    pub fn micros(&self) -> Option<u64> {
        self.record().timestamp_us()
    }

    #[allow(
        clippy::expect_used,
        reason = "construction validates the payload union"
    )]
    pub fn kind(&self) -> &str {
        let record = self.record();
        match record.payload_type() {
            flat::Payload::StreamSource => Source::KIND,
            flat::Payload::RobotPose => "ROBOT_POSE",
            flat::Payload::CameraPose => "CAMERA_POSE",
            _ => record.payload_as_event().expect("validated record").kind(),
        }
    }

    pub fn robot_pose(&self) -> Option<RobotPose> {
        RobotPose::from_flat(self.record().payload_as_robot_pose()?)
    }

    #[allow(clippy::expect_used, reason = "construction validates the enum values")]
    pub fn fields(&self) -> impl Iterator<Item = (&str, Value<'_>)> {
        let record = self.record();
        let mut typed = [None; 14];
        let mut extensions = None;
        if let Some(pose) = record.payload_as_robot_pose() {
            typed[0] = Some((
                "method",
                Value::Text(
                    PoseMethod::from_flat(pose.method())
                        .expect("validated method")
                        .label(),
                ),
            ));
            typed[1..4].copy_from_slice(&position_fields(pose.position()));
            typed[4] = pose.x_std_m().map(|v| ("x_std_m", Value::Number(v)));
            typed[5] = pose.y_std_m().map(|v| ("y_std_m", Value::Number(v)));
            typed[6] = pose
                .heading_std_rad()
                .map(|v| ("heading_std_rad", Value::Number(v)));
            if let Some(observation) = pose.observation() {
                typed[7..10].copy_from_slice(&identity_fields(
                    observation.sequence(),
                    observation.field_map(),
                ));
                typed[10] = Some(("lock_id", Value::Text(observation.lock_id())));
                typed[11] = Some(("tag_id", Value::Unsigned(observation.tag_id())));
                typed[12] = Some(("confidence", Value::Number(observation.confidence())));
                typed[13] = Some((
                    "reprojection_rmse_px",
                    Value::Number(observation.reprojection_rmse_px()),
                ));
            }
            extensions = pose.fields();
        } else if let Some(camera) = record.payload_as_camera_pose() {
            typed[1..4].copy_from_slice(&position_fields(camera.position()));
            typed[7..10].copy_from_slice(&identity_fields(camera.sequence(), camera.field_map()));
        } else if let Some(source) = record.payload_as_stream_source() {
            typed[0] = Some((
                "category",
                Value::Text(
                    Source::from_flat(source.category())
                        .expect("validated source")
                        .label(),
                ),
            ));
        } else if let Some(event) = record.payload_as_event() {
            extensions = event.fields();
        }
        typed.into_iter().flatten().chain(
            extensions
                .into_iter()
                .flat_map(|fields| fields.iter())
                .filter_map(decoded_field),
        )
    }
}

type NamedValue<'a> = Option<(&'a str, Value<'a>)>;

fn position_fields(position: &flat::PlanarPose) -> [NamedValue<'_>; 3] {
    [
        Some(("x_m", Value::Number(position.x_m()))),
        Some(("y_m", Value::Number(position.y_m()))),
        Some(("heading_rad", Value::Number(position.heading_rad()))),
    ]
}

fn identity_fields(sequence: u64, map: flat::FieldMap<'_>) -> [NamedValue<'_>; 3] {
    [
        Some(("sequence", Value::Unsigned(sequence))),
        Some(("field_map_id", Value::Text(map.id()))),
        Some(("field_map_revision", Value::Unsigned(map.revision()))),
    ]
}

type FieldVector<'a> = flatbuffers::Vector<'a, flatbuffers::ForwardsUOffset<flat::Field<'a>>>;

fn valid_fields(fields: Option<FieldVector<'_>>, valid_name: impl Fn(&str) -> bool) -> Option<()> {
    for field in fields.into_iter().flat_map(|fields| fields.iter()) {
        super::encode::check_label(field.name()).ok()?;
        if !valid_name(field.name()) {
            return None;
        }
        decoded_field(field)?;
    }
    Some(())
}

fn decoded_field(field: flat::Field<'_>) -> Option<(&str, Value<'_>)> {
    use flat::FieldType;
    let scalar = field.scalar();
    let value = match field.type_() {
        FieldType::Text => Value::Text(field.text()?),
        FieldType::Bytes => Value::Bytes(field.bytes()?.bytes()),
        FieldType::Bool if scalar <= 1 => Value::Bool(scalar != 0),
        FieldType::Unsigned => Value::Unsigned(scalar),
        FieldType::Signed => Value::Signed(scalar as i64),
        FieldType::Number => Value::Number(f64::from_bits(scalar)),
        _ => return None,
    };
    Some((field.name(), value))
}
