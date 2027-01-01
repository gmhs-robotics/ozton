//! Small projection of the CAD document shared by build scripts and the host.
use std::collections::BTreeSet;

use serde::Deserialize;

use crate::{Geometry, Length};

#[derive(Deserialize, Default, Clone, Copy)]
#[serde(default)]
pub struct Frame {
    pub position_in_onshape_m: [f64; 3],
    pub yaw_in_onshape_rad: f64,
}

impl Frame {
    pub fn point(self, [x, y, z]: [f64; 3]) -> [f64; 3] {
        let [ox, oy, oz] = self.position_in_onshape_m;
        let (s, c) = self.yaw_in_onshape_rad.sin_cos();
        [
            c * (x - ox) + s * (y - oy),
            -s * (x - ox) + c * (y - oy),
            z - oz,
        ]
    }

    /// Preserve the simulator's minimum footprint for incomplete imports.
    pub fn geometry(self, min: [f64; 3], max: [f64; 3], tracking_origin: [Length; 3]) -> Geometry {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for x in [min[0], max[0]] {
            for y in [min[1], max[1]] {
                for z in [min[2], max[2]] {
                    let p = self.point([x, y, z]);
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
            }
        }
        Geometry {
            left: Length::M((-lo[0]).max(0.05)),
            right: Length::M(hi[0].max(0.05)),
            rear: Length::M((-lo[1]).max(0.05)),
            front: Length::M(hi[1].max(0.05)),
            height: Some(Length::M(hi[2].max(0.08))),
            tracking_origin,
        }
    }
}

pub fn wheel_center(wheels: impl Iterator<Item = ([f64; 3], f64)>) -> Option<[f64; 3]> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 2];
    for (center, radius) in wheels {
        for i in 0..2 {
            lo[i] = lo[i].min(center[i]);
            hi[i] = hi[i].max(center[i]);
        }
        lo[2] = lo[2].min(center[2] - radius);
    }
    lo[2]
        .is_finite()
        .then(|| [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, lo[2]])
}

#[derive(Deserialize)]
pub(super) struct Wheel {
    #[serde(default)]
    pub body_id: String,
    #[serde(default)]
    pub spin_axis_onshape: [f64; 3],
    pub occurrence: Vec<String>,
    pub center_onshape_m: [f64; 3],
    pub radius_m: f64,
}

#[derive(Deserialize)]
pub(super) struct Bounds {
    default_drivetrain_origin: Frame,
    cad_bounds_min_onshape_m: [f64; 3],
    cad_bounds_max_onshape_m: [f64; 3],
    pub wheels: Vec<Wheel>,
    #[serde(default)]
    pub wheel_contact_z_onshape_m: Option<f64>,
    #[serde(flatten)]
    pub mechanism: super::differential::Mechanism,
}

#[derive(Default, Deserialize)]
pub(super) struct Configuration {
    #[serde(flatten)]
    pub assignments: super::differential::Assignments,
    drivetrain_origin: Option<Frame>,
    pub drive_wheels: Option<BTreeSet<Vec<String>>>,
}

impl Bounds {
    pub(super) fn frame(&self, config: &Configuration) -> Frame {
        config.drivetrain_origin.unwrap_or_else(|| {
            let mut frame = self.default_drivetrain_origin;
            if let Some(point) = config.drive_wheels.as_ref().and_then(|paths| {
                wheel_center(
                    self.wheels
                        .iter()
                        .filter(|w| paths.contains(&w.occurrence))
                        .map(|w| (w.center_onshape_m, w.radius_m)),
                )
            }) {
                frame.position_in_onshape_m = point;
            }
            frame
        })
    }
    pub(super) fn project(&self, config: &Configuration, saved: Option<Geometry>) -> Geometry {
        self.frame(config).geometry(
            self.cad_bounds_min_onshape_m,
            self.cad_bounds_max_onshape_m,
            saved.map_or([Length::ZERO; 3], |g| g.tracking_origin),
        )
    }
}

#[test]
fn wheel_frame_rotates_bounds_without_losing_survey_offset() {
    let frame = Frame {
        position_in_onshape_m: wheel_center(
            [([-0.1, 0., 0.1], 0.1), ([0.1, 0., 0.1], 0.1)].into_iter(),
        )
        .unwrap(),
        yaw_in_onshape_rad: std::f64::consts::FRAC_PI_2,
    };
    let g = frame.geometry([-0.1, -0.2, 0.], [0.2, 0.3, 0.4], [Length::M(0.01); 3]);
    assert!((g.left.metres() - 0.2).abs() < 1e-10);
    assert!((g.front.metres() - 0.1).abs() < 1e-10);
    assert_eq!(g.tracking_origin[0], Length::M(0.01));
}
