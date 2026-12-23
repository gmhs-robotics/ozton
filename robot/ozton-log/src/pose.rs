//! Common planar robot pose for estimates, reference observations and physics truth.

use std::{io, time::Duration};

use super::{StreamId, Value, encode::field_vector, encode_record, flat, invalid};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PoseMethod {
    Estimated,
    Truth,
    Observed,
    Fused,
}

impl PoseMethod {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Estimated => "estimated",
            Self::Truth => "truth",
            Self::Observed => "observed",
            Self::Fused => "fused",
        }
    }

    pub(super) fn from_flat(method: flat::PoseMethod) -> Option<Self> {
        Some(match method {
            flat::PoseMethod::Estimated => Self::Estimated,
            flat::PoseMethod::Truth => Self::Truth,
            flat::PoseMethod::Observed => Self::Observed,
            flat::PoseMethod::Fused => Self::Fused,
            _ => return None,
        })
    }

    fn as_flat(self) -> flat::PoseMethod {
        match self {
            Self::Estimated => flat::PoseMethod::Estimated,
            Self::Truth => flat::PoseMethod::Truth,
            Self::Observed => flat::PoseMethod::Observed,
            Self::Fused => flat::PoseMethod::Fused,
        }
    }

    pub fn parse(label: &str) -> Option<Self> {
        [Self::Estimated, Self::Truth, Self::Observed, Self::Fused]
            .into_iter()
            .find(|source| source.label() == label)
    }
}

/// Marginal standard deviations in metres, metres and radians. Absent axes are unknown.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PoseUncertainty {
    pub x_std_m: Option<f64>,
    pub y_std_m: Option<f64>,
    pub heading_std_rad: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RobotPose {
    pub method: PoseMethod,
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub uncertainty: PoseUncertainty,
}

impl RobotPose {
    pub fn new(method: PoseMethod, [x_m, y_m, heading_rad]: [f64; 3]) -> Self {
        Self {
            method,
            x_m,
            y_m,
            heading_rad,
            uncertainty: PoseUncertainty::default(),
        }
    }

    pub fn from_fields<'a>(field: impl Fn(&str) -> Option<Value<'a>>) -> Option<Self> {
        let Value::Text(method) = field("method")? else {
            return None;
        };
        let number = |key| match field(key)? {
            value @ (Value::Number(_) | Value::Signed(_) | Value::Unsigned(_)) => value.as_number(),
            _ => None,
        };
        let deviation = |key| match field(key) {
            None => Some(None),
            Some(_) => Some(Some(number(key).filter(|v| *v >= 0.0)?)),
        };
        Some(Self {
            method: PoseMethod::parse(method)?,
            x_m: number("x_m")?,
            y_m: number("y_m")?,
            heading_rad: number("heading_rad")?,
            uncertainty: PoseUncertainty {
                x_std_m: deviation("x_std_m")?,
                y_std_m: deviation("y_std_m")?,
                heading_std_rad: deviation("heading_std_rad")?,
            },
        })
    }

    pub(super) fn from_flat(pose: flat::RobotPose<'_>) -> Option<Self> {
        let position = pose.position();
        let pose = Self {
            method: PoseMethod::from_flat(pose.method())?,
            x_m: position.x_m(),
            y_m: position.y_m(),
            heading_rad: position.heading_rad(),
            uncertainty: PoseUncertainty {
                x_std_m: pose.x_std_m(),
                y_std_m: pose.y_std_m(),
                heading_std_rad: pose.heading_std_rad(),
            },
        };
        pose.is_valid().then_some(pose)
    }

    fn is_valid(self) -> bool {
        let uncertainty = self.uncertainty;
        [self.x_m, self.y_m, self.heading_rad]
            .into_iter()
            .all(f64::is_finite)
            && [
                uncertainty.x_std_m,
                uncertainty.y_std_m,
                uncertainty.heading_std_rad,
            ]
            .into_iter()
            .flatten()
            .all(|v| v.is_finite() && v >= 0.0)
    }

    pub fn encode<'a, I>(self, out: &mut Vec<u8>, time: Duration, context: I) -> io::Result<()>
    where
        I: IntoIterator<Item = (&'a str, Value<'a>)>,
    {
        self.encode_in(out, 0, time, context)
    }

    pub fn encode_in<'a, I>(
        self,
        out: &mut Vec<u8>,
        stream: StreamId,
        time: Duration,
        context: I,
    ) -> io::Result<()>
    where
        I: IntoIterator<Item = (&'a str, Value<'a>)>,
    {
        let uncertainty = self.uncertainty;
        if !self.is_valid() {
            out.clear();
            return Err(invalid("invalid robot pose or standard deviation"));
        }
        encode_record(out, stream, Some(time), |builder| {
            let position = flat::PlanarPose::new(self.x_m, self.y_m, self.heading_rad);
            let fields = field_vector(builder, context, |name| check_context_name(name, false))?;
            let pose = flat::RobotPose::create(
                builder,
                &flat::RobotPoseArgs {
                    method: self.method.as_flat(),
                    position: Some(&position),
                    x_std_m: uncertainty.x_std_m,
                    y_std_m: uncertainty.y_std_m,
                    heading_std_rad: uncertainty.heading_std_rad,
                    observation: None,
                    fields,
                },
            );
            Ok((flat::Payload::RobotPose, pose.as_union_value()))
        })
    }
}

pub(super) fn check_context_name(name: &str, has_observation: bool) -> io::Result<()> {
    if matches!(
        name,
        "method" | "x_m" | "y_m" | "heading_rad" | "x_std_m" | "y_std_m" | "heading_std_rad"
    ) || has_observation
        && matches!(
            name,
            "sequence"
                | "field_map_id"
                | "field_map_revision"
                | "lock_id"
                | "tag_id"
                | "confidence"
                | "reprojection_rmse_px"
        )
    {
        return Err(invalid("pose context duplicates a schema-defined field"));
    }
    Ok(())
}

#[test]
fn pose_round_trips_full_precision_and_distinguishes_unknown_uncertainty() {
    let mut pose = RobotPose::new(PoseMethod::Estimated, [1.234_567_890_123, -0.5, 1.25]);
    pose.uncertainty.x_std_m = Some(0.0);
    pose.uncertainty.heading_std_rad = Some(0.02);
    let mut bytes = Vec::new();
    pose.encode_in(
        &mut bytes,
        7,
        Duration::ZERO,
        [("trusted", Value::Bool(true))],
    )
    .unwrap();
    let packet = super::Packet::from_frame(&bytes).unwrap();
    assert_eq!(packet.stream_id(), 7);
    assert_eq!(packet.micros(), Some(0));
    assert_eq!(packet.robot_pose(), Some(pose));
    assert!(
        packet
            .fields()
            .any(|field| field == ("trusted", Value::Bool(true)))
    );
}
