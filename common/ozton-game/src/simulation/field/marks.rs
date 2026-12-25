//! Solver witnesses and display geometry attached to referee findings.
use super::*;
#[derive(Clone, Debug)]
pub struct Projection {
    pub id: std::sync::Arc<str>,
    pub point_m: [f64; 3],
    pub pose: rapier3d_f64::math::Pose,
    pub shape: rapier3d_f64::prelude::SharedShape,
}

/// Solver witness and, for a projection, the clipped plan view in metres.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mark {
    pub point_m: [f64; 3],
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outline: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub boundary: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sizing: Option<Sizing>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}

/// A level, yaw-oriented box with its origin at the center of its base.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Envelope {
    pub base_m: [f64; 3],
    pub span_m: [f64; 3],
    pub yaw_rad: f64,
}

impl Envelope {
    pub fn top(self) -> [f64; 3] {
        let [x, y, z] = self.base_m;
        [x, y, z + self.span_m[2]]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Sizing {
    pub measured: Envelope,
    pub limit_m: [f64; 3],
}

impl Mark {
    pub fn contact(point_m: [f64; 3]) -> Self {
        Self {
            point_m,
            outline: Vec::new(),
            boundary: Vec::new(),
            sizing: None,
            label: None,
        }
    }

    pub fn labeled(mut self, label: impl Into<String>) -> Self {
        self.label = Some(label.into());
        self
    }

    pub fn with_boundary(mut self, boundary: Vec<[f64; 2]>) -> Self {
        self.boundary = boundary;
        self
    }

    pub fn sizing(measured: Envelope, limit_m: [f64; 3]) -> Self {
        let [x, y, z] = measured.base_m;
        let top = [x, y, z + measured.span_m[2].max(limit_m[2])];
        let mut mark = Self::contact(top);
        mark.sizing = Some(Sizing { measured, limit_m });
        mark
    }
}
