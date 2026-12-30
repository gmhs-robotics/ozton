//! Absolute, display-only transforms. Keep the simulator and logs at full precision.
//! Four metres either side of field centre covers a standard field. Out-of-range
//! positions use the original float format, never clamping or wrapping.
use glam::{Mat4, Quat};

const UNITS_PER_METRE: f32 = 8192.;
const RANGE: f32 = 32768. / UNITS_PER_METRE;

pub(super) fn encode(poses: &[Mat4], compact: bool) -> Option<(Vec<u8>, bool)> {
    let compact = compact
        && poses
            .iter()
            .all(|m| m.w_axis.truncate().abs().max_element() <= RANGE - 1. / UNITS_PER_METRE);
    let stride = if compact { 14 } else { 28 };
    let mut bytes = Vec::with_capacity(4 + stride * poses.len());
    bytes.extend((poses.len() as u32).to_le_bytes());
    for pose in poses {
        let q = Quat::from_mat4(pose).normalize();
        if !q.is_finite() || !pose.is_finite() {
            return None;
        }
        let p = pose.w_axis.truncate();
        if compact {
            for v in (p * UNITS_PER_METRE)
                .to_array()
                .into_iter()
                .chain((q * 32767.).to_array())
            {
                bytes.extend((v.round() as i16).to_le_bytes());
            }
        } else {
            for v in p.to_array().into_iter().chain(q.to_array()) {
                bytes.extend(v.to_le_bytes());
            }
        }
    }
    Some((bytes, compact))
}

#[cfg(test)]
mod tests {
    use glam::Vec3;

    use super::*;

    #[test]
    fn signed_coordinates_and_rotations_round_trip_at_display_precision() {
        let q = Quat::from_rotation_y(-1.4);
        let p = Vec3::new(-1.234, 0.13, 3.99);
        let (bytes, packed) = encode(&[Mat4::from_rotation_translation(q, p)], true).unwrap();
        assert!(packed);
        assert_eq!(bytes.len(), 18);
        let value =
            |i: usize| i16::from_le_bytes(bytes[4 + 2 * i..6 + 2 * i].try_into().unwrap()) as f32;
        let position = Vec3::new(value(0), value(1), value(2)) / UNITS_PER_METRE;
        assert!((position - p).abs().max_element() <= 0.5 / UNITS_PER_METRE);
        let rotation = Quat::from_xyzw(value(3), value(4), value(5), value(6)).normalize();
        assert!((rotation * Vec3::X - q * Vec3::X).length() < 0.0001);
    }

    #[test]
    fn falls_back_for_the_whole_packet_without_clipping() {
        let poses = [Mat4::IDENTITY, Mat4::from_translation(Vec3::Z * 4.1)];
        let (expected, _) = encode(&poses, false).unwrap();
        assert_eq!(encode(&poses, true).unwrap(), (expected, false));
        assert!(encode(&[Mat4::NAN], true).is_none());
    }
}
