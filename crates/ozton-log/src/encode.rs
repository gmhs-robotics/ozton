use std::{cell::RefCell, io, time::Duration};

use flatbuffers::{FlatBufferBuilder, UnionWIPOffset, WIPOffset};

use super::{Field, MAX_PAYLOAD, SYNC, StreamId, Value, crc, flat, invalid};

type Builder = FlatBufferBuilder<'static>;

thread_local! {
    static ENCODER: RefCell<Builder> = RefCell::new(Builder::with_capacity(1024));
    static FIELDS: RefCell<Vec<WIPOffset<flat::Field<'static>>>> = const { RefCell::new(Vec::new()) };
}

/// Build a schema-defined payload, then wrap it in the native OZLOG record envelope.
/// The buffer is reused between records and left empty on error.
pub fn encode_record(
    output: &mut Vec<u8>,
    stream: StreamId,
    time: Option<Duration>,
    build: impl FnOnce(&mut Builder) -> io::Result<(flat::Payload, WIPOffset<UnionWIPOffset>)>,
) -> io::Result<()> {
    output.clear();
    ENCODER.with(|builder| {
        let mut builder = builder
            .try_borrow_mut()
            .map_err(|_| invalid("nested record encoder"))?;
        builder.reset();
        let (payload_type, payload) = build(&mut builder)?;
        let record = flat::Record::create(
            &mut builder,
            &flat::RecordArgs {
                stream_id: stream,
                timestamp_us: time.map(|t| u64::try_from(t.as_micros()).unwrap_or(u64::MAX)),
                payload_type,
                payload: Some(payload),
            },
        );
        flat::finish_record_buffer(&mut builder, record);
        let payload = builder.finished_data();
        if payload.len() > MAX_PAYLOAD {
            return Err(invalid("telemetry frame exceeds maximum size"));
        }
        output.extend_from_slice(&SYNC);
        output.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        output.extend_from_slice(payload);
        output.extend_from_slice(&crc(&output[SYNC.len()..]).to_le_bytes());
        Ok(())
    })
}

/// Copy the payload graph intact. FlatBuffers references in the graph are
/// relative, so only the root needs a new stream ID and frame checksum.
pub fn remap_stream(
    output: &mut Vec<u8>,
    packet: &super::Packet,
    stream: StreamId,
) -> io::Result<()> {
    let record = packet.record();
    let payload = record.payload();
    let bytes = payload.buf();
    let distance = bytes.len() - payload.loc();
    let root = record._tab;
    let end = root.loc() + root.vtable().object_inline_num_bytes();
    // The native builder emits the root last, ahead of the payload. Keep
    // the entire graph for producers that share a vtable with the root.
    let start = if end <= payload.loc()
        && payload.vtable().as_bytes().as_ptr() >= bytes.as_ptr().wrapping_add(end)
    {
        end & !7
    } else {
        0
    };
    encode_record(
        output,
        stream,
        packet.micros().map(Duration::from_micros),
        |builder| {
            builder.create_vector(&bytes[start..]);
            Ok((record.payload_type(), WIPOffset::new(distance as u32)))
        },
    )
}

pub fn encode(
    output: &mut Vec<u8>,
    kind: &str,
    time: Option<Duration>,
    fields: impl IntoIterator<Item = impl Field>,
) -> io::Result<()> {
    encode_in(output, 0, kind, time, fields)
}

pub fn encode_in(
    output: &mut Vec<u8>,
    stream: StreamId,
    kind: &str,
    time: Option<Duration>,
    fields: impl IntoIterator<Item = impl Field>,
) -> io::Result<()> {
    encode_record(output, stream, time, |builder| {
        check_event_kind(kind)?;
        let fields = field_vector(builder, fields, |_| Ok(()))?;
        let name = builder.create_string(kind);
        let event = flat::Event::create(
            builder,
            &flat::EventArgs {
                kind: Some(name),
                fields,
            },
        );
        Ok((flat::Payload::Event, event.as_union_value()))
    })
}

type FieldVector = flatbuffers::Vector<'static, flatbuffers::ForwardsUOffset<flat::Field<'static>>>;

pub(super) fn field_vector(
    builder: &mut Builder,
    fields: impl IntoIterator<Item = impl Field>,
    validate_name: impl Fn(&str) -> io::Result<()>,
) -> io::Result<Option<WIPOffset<FieldVector>>> {
    FIELDS.with(|offsets| {
        let mut offsets = offsets.borrow_mut();
        offsets.clear();
        for field in fields {
            offsets.push(field.with_value(|name, value| {
                validate_name(name)?;
                create_field(builder, name, value)
            })?);
            if builder.unfinished_data().len() > MAX_PAYLOAD {
                return Err(invalid("telemetry frame exceeds maximum size"));
            }
        }
        Ok((!offsets.is_empty()).then(|| builder.create_vector(&offsets)))
    })
}

fn create_field(
    builder: &mut Builder,
    name: &str,
    value: Value<'_>,
) -> io::Result<WIPOffset<flat::Field<'static>>> {
    check_label(name)?;
    let mut args = flat::FieldArgs {
        name: Some(builder.create_shared_string(name)),
        ..Default::default()
    };
    use flat::FieldType;
    args.type_ = match value {
        Value::Text(text) => {
            check_size(text.len())?;
            args.text = Some(builder.create_shared_string(text));
            FieldType::Text
        }
        Value::Bytes(bytes) => {
            check_size(bytes.len())?;
            args.bytes = Some(builder.create_vector(bytes));
            FieldType::Bytes
        }
        Value::Bool(value) => {
            args.scalar = u64::from(value);
            FieldType::Bool
        }
        Value::Unsigned(value) => {
            args.scalar = value;
            FieldType::Unsigned
        }
        Value::Signed(value) => {
            args.scalar = value as u64;
            FieldType::Signed
        }
        Value::Number(value) => {
            args.scalar = value.to_bits();
            FieldType::Number
        }
    };
    Ok(flat::Field::create(builder, &args))
}

pub(super) fn check_event_kind(kind: &str) -> io::Result<()> {
    if matches!(kind, super::Source::KIND | "ROBOT_POSE" | "CAMERA_POSE") {
        return Err(invalid("record kind requires its schema-defined payload"));
    }
    check_label(kind)
}

pub(super) fn check_label(label: &str) -> io::Result<()> {
    if label.is_empty() || label.len() > u8::MAX as usize {
        return Err(invalid("invalid telemetry label length"));
    }
    Ok(())
}

fn check_size(size: usize) -> io::Result<()> {
    if size > MAX_PAYLOAD {
        return Err(invalid("telemetry field exceeds maximum size"));
    }
    Ok(())
}
