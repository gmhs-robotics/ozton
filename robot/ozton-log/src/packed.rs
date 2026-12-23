//! Fixed-order hot record layouts. A layout ID replaces every field header.
use std::{io, time::Duration};

use super::{
    MAX_PAYLOAD, PREFIX, SYNC, StreamId, Value, decode::varint, encode_in, finish, put_varint,
    schema,
};

pub(super) const PACKED: u64 = 64;
#[derive(Clone, Copy)]
pub(super) enum Ty {
    F,
    U,
    E,
    B,
}
use Ty::{B, E, F, U};
pub(super) type Layout = &'static [(&'static str, Ty)];

pub(super) fn layout(kind: u64) -> Option<Layout> {
    Some(match kind {
        3 => &[
            ("method", E),
            ("x_m", F),
            ("y_m", F),
            ("heading_rad", F),
            ("seq", U),
            ("registered", B),
            ("trusted", B),
        ], // ROBOT_POSE (robot)
        5 => &[
            ("seq", U),
            ("level", E),
            ("source", E),
            ("x_m", F),
            ("y_m", F),
            ("heading_rad", F),
        ], // LOCALIZATION_POSE
        7 => &[
            ("seq", U),
            ("level", E),
            ("left_m", F),
            ("right_m", F),
            ("imu_rad", F),
            ("occluded_mask", U),
            ("raw_forward_mps", F),
            ("raw_yaw_radps", F),
            ("accel_right_mps2", F),
            ("accel_forward_mps2", F),
        ], // TRACKING_INPUT
        8 => &[("seq", U), ("level", E), ("index", U), ("travel_m", F)], // TRACKING_WHEEL
        17 => &[
            ("level", E),
            ("command", E),
            ("sample_us", U),
            ("elapsed_ms", U),
            ("dt_us", U),
            ("x_m", F),
            ("y_m", F),
            ("heading_rad", F),
            ("forward_mps", F),
            ("lateral_mps", F),
            ("yaw_radps", F),
            ("travel_m", F),
            ("left_target_mps", F),
            ("right_target_mps", F),
            ("complete", B),
        ], // MOTION_STEP
        18 => &[
            ("level", E),
            ("path_id", U),
            ("sample_us", U),
            ("sample_ms", U),
            ("nominal_progress_s", F),
            ("progress_m", F),
            ("cross_m", F),
            ("x_m", F),
            ("y_m", F),
            ("heading_rad", F),
            ("error_m", F),
            ("heading_error_rad", F),
            ("left_mps", F),
            ("right_mps", F),
            ("complete", B),
            ("dt_us", U),
            ("requested_left_mps", F),
            ("requested_right_mps", F),
            ("forward_mps", F),
            ("lateral_mps", F),
            ("yaw_radps", F),
        ], // PATH_TICK
        45 => &[
            ("level", E),
            ("path_id", U),
            ("sample_index", U),
            ("x_m", F),
            ("y_m", F),
            ("heading_rad", F),
            ("progress_m", F),
            ("speed_mps", F),
            ("speed_cap_mps", F),
            ("curvature_inv_m", F),
            ("planned_time_s", F),
        ], // PATH_SAMPLE
        _ => return None,
    })
}

fn write_value(out: &mut Vec<u8>, ty: Ty, value: Value<'_>) -> Option<()> {
    match (ty, value) {
        (F, Value::Number(v)) if f64::from(v as f32).to_bits() == v.to_bits() => {
            out.extend_from_slice(&(v as f32).to_le_bytes());
        }
        (U, Value::Unsigned(v)) => put_varint(out, v),
        (E, Value::Text(v)) if schema::symbol_id(v) != 0 => put_varint(out, schema::symbol_id(v)),
        (B, Value::Bool(v)) => out.push(u8::from(v)),
        _ => return None,
    }
    Some(())
}

pub(super) fn read_value<'a>(input: &mut &'a [u8], ty: Ty) -> Option<Value<'a>> {
    Some(match ty {
        F => Value::Number(f64::from(f32::from_le_bytes(
            input.split_off(..4)?.try_into().ok()?,
        ))),
        U => Value::Unsigned(varint(input)?),
        E => Value::Text(schema::symbol(varint(input)?)?),
        B => Value::Bool(match *input.split_off_first()? {
            0 => false,
            1 => true,
            _ => return None,
        }),
    })
}

/// Select fixed-layout encoding for standard hot records; custom fields use
/// the same schema's tagged encoding. No per-record allocation or string parsing.
pub fn encode_typed<'a, I>(
    output: &mut Vec<u8>,
    kind: &str,
    time: Option<Duration>,
    fields: I,
) -> io::Result<()>
where
    I: IntoIterator<Item = (&'a str, Value<'a>)>,
    I::IntoIter: Clone,
{
    encode_typed_in(output, 0, kind, time, fields)
}

pub fn encode_typed_in<'a, I>(
    output: &mut Vec<u8>,
    stream: StreamId,
    kind: &str,
    time: Option<Duration>,
    fields: I,
) -> io::Result<()>
where
    I: IntoIterator<Item = (&'a str, Value<'a>)>,
    I::IntoIter: Clone,
{
    let fields = fields.into_iter();
    let id = schema::kind_id(kind);
    if let Some(layout) = layout(id) {
        output.clear();
        output.extend_from_slice(&SYNC);
        output.extend_from_slice(&[0; 2]);
        put_varint(output, stream);
        put_varint(
            output,
            time.map_or(0, |t| {
                t.as_micros().min(u128::from(u64::MAX - 1)) as u64 + 1
            }),
        );
        put_varint(output, PACKED + id);
        let mut items = fields.clone();
        let matched = layout.iter().all(|&(key, ty)| {
            items.next().is_some_and(|(actual, value)| {
                actual == key && write_value(output, ty, value).is_some()
            })
        }) && items.next().is_none();
        if matched && output.len() <= MAX_PAYLOAD + PREFIX {
            return finish(output);
        }
    }
    encode_in(output, stream, kind, time, fields)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Decoder;

    #[test]
    fn packed_pose_is_compact() {
        let fields = [
            ("method", Value::Text("estimated")),
            ("x_m", Value::measurement(1.25)),
            ("y_m", Value::measurement(-0.5)),
            ("heading_rad", Value::measurement(0.25)),
            ("seq", Value::Unsigned(1)),
            ("registered", Value::Bool(true)),
            ("trusted", Value::Bool(true)),
        ];
        let mut bytes = Vec::new();
        encode_typed(
            &mut bytes,
            "ROBOT_POSE",
            Some(Duration::from_secs(10)),
            fields,
        )
        .unwrap();
        assert_eq!(bytes.len(), 28);
        let mut decoder = Decoder::default();
        decoder.push(&bytes);
        let packet = decoder.next().unwrap();
        assert_eq!(packet.kind(), "ROBOT_POSE");
        assert_eq!(packet.fields().collect::<Vec<_>>(), fields);
    }

    #[test]
    fn custom_fields_and_exact_f64_are_not_lost() {
        let fields = [
            ("x_m", Value::Number(1.234567890123)),
            ("custom", Value::Unsigned(42)),
        ];
        let mut bytes = Vec::new();
        encode_typed(&mut bytes, "ROBOT_POSE", None, fields).unwrap();
        let mut decoder = Decoder::default();
        decoder.push(&bytes);
        assert_eq!(decoder.next().unwrap().fields().collect::<Vec<_>>(), fields);
    }
}
