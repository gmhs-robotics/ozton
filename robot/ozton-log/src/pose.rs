//! Common planar robot pose for estimates, reference observations and physics truth.

use std::{io, time::Duration};

use super::{StreamId, Value, encode_typed_in, invalid};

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

    pub fn encode<'a, I>(self, out: &mut Vec<u8>, time: Duration, context: I) -> io::Result<()>
    where
        I: IntoIterator<Item = (&'a str, Value<'a>)>,
        I::IntoIter: Clone,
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
        I::IntoIter: Clone,
    {
        let deviations = [
            ("x_std_m", self.uncertainty.x_std_m),
            ("y_std_m", self.uncertainty.y_std_m),
            ("heading_std_rad", self.uncertainty.heading_std_rad),
        ];
        if [self.x_m, self.y_m, self.heading_rad]
            .iter()
            .any(|v| !(*v as f32).is_finite())
            || deviations
                .iter()
                .filter_map(|(_, v)| *v)
                .any(|v| v < 0.0 || !(v as f32).is_finite())
        {
            out.clear();
            return Err(invalid("invalid robot pose or standard deviation"));
        }
        encode_typed_in(
            out,
            stream,
            "ROBOT_POSE",
            Some(time),
            [
                ("method", Value::Text(self.method.label())),
                ("x_m", Value::measurement(self.x_m)),
                ("y_m", Value::measurement(self.y_m)),
                ("heading_rad", Value::measurement(self.heading_rad)),
            ]
            .into_iter()
            .chain(
                deviations
                    .into_iter()
                    .filter_map(|(key, v)| Some((key, Value::measurement(v?)))),
            )
            .chain(context),
        )
    }
}
