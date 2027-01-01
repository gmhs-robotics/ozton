//! Optional observations carried in native OZLOG events from any producer.
use std::time::Duration;

use crate::{StreamId, Value};

#[cfg(feature = "geometry")]
mod geometry {
    //! Optional geometry for BODY_POSES and the ROBOT_POSE screen_plane field.
    //! Body keys are stable component names. Positions use metres in the
    //! right, forward, up field frame. Orientations are XYZW quaternions.
    use serde::{Deserialize, Serialize};

    /// Rigid body pose in the Z-up field frame.
    #[derive(Clone, Debug, Serialize, Deserialize)]
    pub struct BodyPose {
        /// Resolved string spans and arcs in world coordinates, on the chassis entry.
        #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
        pub cable_segments: std::collections::BTreeMap<String, Vec<[[f32; 3]; 2]>>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        pub tread_patches: Vec<TreadPatch>,
        /// Band centerlines in world coordinates, carried by the chassis entry.
        #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
        pub rubber_band_loops: std::collections::BTreeMap<String, Vec<[f32; 3]>>,
        pub position_m: [f32; 3],
        pub rotation_xyzw: [f32; 4],
    }

    /// Plane of a flattened tread, expressed in the owning rigid body's frame.
    #[derive(Clone, Debug, Serialize, Deserialize)]
    pub struct TreadPatch {
        pub occurrence: Vec<String>,
        pub outward: [f32; 3],
        pub plane_m: f32,
        pub compression_m: f32,
    }

    /// World-space LCD plane in right, forward, up coordinates.
    #[derive(Clone, Copy, Debug, Serialize, Deserialize)]
    pub struct ScreenPlane {
        pub center: [f32; 3],
        pub right: [f32; 3],
        pub down: [f32; 3],
    }

    impl ScreenPlane {
        pub fn is_valid(self) -> bool {
            [self.center, self.right, self.down]
                .into_iter()
                .flatten()
                .all(f32::is_finite)
                && self.right.iter().any(|&x| x != 0.0)
                && self.down.iter().any(|&x| x != 0.0)
        }
    }
}
#[cfg(feature = "geometry")]
pub use geometry::{BodyPose, ScreenPlane, TreadPatch};

pub const FIELD_OBJECTS: &str = "FIELD_OBJECTS";
pub const FIELD_SCORE: &str = "FIELD_SCORE";
pub const DISPLAY_FRAME: &str = "DISPLAY_FRAME";
pub const BODY_POSES: &str = "BODY_POSES";
pub const RECORDING_CHUNK_BYTES: usize = 4_000;

pub fn encode_in(
    stream: StreamId,
    out: &mut Vec<u8>,
    kind: &str,
    time_us: u64,
    payload: &[u8],
) -> std::io::Result<()> {
    out.clear();
    let chunks = payload.chunks(RECORDING_CHUNK_BYTES);
    let count = chunks.len();
    if count == 0 {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "empty observation",
        ));
    }
    // The packet encoder rewrites its buffer, so append each packet to the capture separately.
    let mut packet = Vec::new();
    for (i, chunk) in chunks.enumerate() {
        crate::encode_in(
            &mut packet,
            stream,
            kind,
            Some(Duration::from_micros(time_us)),
            [
                ("chunk", Value::Unsigned(i as u64)),
                ("chunks", Value::Unsigned(count as u64)),
                ("payload", Value::Bytes(chunk)),
            ],
        )?;
        out.extend_from_slice(&packet);
    }
    Ok(())
}
