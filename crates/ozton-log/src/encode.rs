use std::{io, time::Duration};

use super::{Field, MAX_PAYLOAD, PREFIX, Packet, SYNC, StreamId, Value, crc, invalid};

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
    frame(output, stream, |output| {
        let micros = time.map(|time| u64::try_from(time.as_micros()).unwrap_or(u64::MAX));
        output.push(u8::from(micros.is_some()));
        if let Some(micros) = micros {
            integer(output, micros);
        }
        label(output, kind)?;
        for field in fields {
            field.with_value(|name, value| {
                label(output, name)?;
                match value {
                    Value::Bool(value) => output.push(u8::from(value)),
                    Value::Unsigned(value) => {
                        output.push(2);
                        integer(output, value);
                    }
                    Value::Signed(value) => {
                        output.push(3);
                        integer(output, ((value as u64) << 1) ^ ((value >> 63) as u64));
                    }
                    Value::Number(value) => {
                        let narrow = value as f32;
                        if f64::from(narrow).to_bits() == value.to_bits() {
                            output.push(4);
                            output.extend_from_slice(&narrow.to_le_bytes());
                        } else {
                            output.push(5);
                            output.extend_from_slice(&value.to_le_bytes());
                        }
                    }
                    Value::Text(value) => blob(output, 6, value.as_bytes())?,
                    Value::Bytes(value) => blob(output, 7, value)?,
                }
                check_size(output.len() - PREFIX)
            })?;
        }
        Ok(())
    })
}

pub fn remap_stream(output: &mut Vec<u8>, packet: &Packet, stream: StreamId) -> io::Result<()> {
    frame(output, stream, |output| {
        output.extend_from_slice(packet.after_stream());
        Ok(())
    })
}

fn frame(
    output: &mut Vec<u8>,
    stream: StreamId,
    write: impl FnOnce(&mut Vec<u8>) -> io::Result<()>,
) -> io::Result<()> {
    output.clear();
    output.extend_from_slice(&[SYNC[0], SYNC[1], 0, 0]);
    integer(output, stream);
    if let Err(error) = write(output).and_then(|()| check_size(output.len() - PREFIX)) {
        output.clear();
        return Err(error);
    }
    let length = (output.len() - PREFIX) as u16;
    output[SYNC.len()..PREFIX].copy_from_slice(&length.to_le_bytes());
    output.extend_from_slice(&crc(&output[SYNC.len()..]).to_le_bytes());
    Ok(())
}

fn label(output: &mut Vec<u8>, label: &str) -> io::Result<()> {
    let length = u8::try_from(label.len())
        .ok()
        .filter(|length| *length != 0)
        .ok_or_else(|| invalid("invalid telemetry label length"))?;
    output.push(length);
    output.extend_from_slice(label.as_bytes());
    Ok(())
}

fn blob(output: &mut Vec<u8>, tag: u8, bytes: &[u8]) -> io::Result<()> {
    check_size(bytes.len())?;
    output.push(tag);
    integer(output, bytes.len() as u64);
    output.extend_from_slice(bytes);
    Ok(())
}

fn integer(output: &mut Vec<u8>, mut value: u64) {
    while value >= 128 {
        output.push(value as u8 | 128);
        value >>= 7;
    }
    output.push(value as u8);
}

fn check_size(size: usize) -> io::Result<()> {
    if size > MAX_PAYLOAD {
        return Err(invalid("telemetry frame exceeds maximum size"));
    }
    Ok(())
}
