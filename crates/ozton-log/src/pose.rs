//! Common planar robot pose for estimates, reference observations and physics truth.

use std::{io, time::Duration};

use super::{StreamId, Value, encode_in, invalid};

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
        let fields = [
            Some(("method", Value::Text(self.method.label()))),
            Some(("x_m", Value::Number(self.x_m))),
            Some(("y_m", Value::Number(self.y_m))),
            Some(("heading_rad", Value::Number(self.heading_rad))),
            uncertainty
                .x_std_m
                .map(|value| ("x_std_m", Value::Number(value))),
            uncertainty
                .y_std_m
                .map(|value| ("y_std_m", Value::Number(value))),
            uncertainty
                .heading_std_rad
                .map(|value| ("heading_std_rad", Value::Number(value))),
        ];
        encode_in(
            out,
            stream,
            "ROBOT_POSE",
            Some(time),
            fields
                .into_iter()
                .flatten()
                .map(PoseField::Core)
                .chain(context.into_iter().map(PoseField::Context)),
        )
    }
}

enum PoseField<'a> {
    Core((&'a str, Value<'a>)),
    Context((&'a str, Value<'a>)),
}

impl super::Field for PoseField<'_> {
    fn with_value<R>(self, visit: impl FnOnce(&str, Value<'_>) -> io::Result<R>) -> io::Result<R> {
        match self {
            Self::Core((name, value)) => visit(name, value),
            Self::Context((name, value)) => {
                if matches!(
                    name,
                    "method"
                        | "x_m"
                        | "y_m"
                        | "heading_rad"
                        | "x_std_m"
                        | "y_std_m"
                        | "heading_std_rad"
                ) {
                    return Err(invalid("pose context duplicates a pose field"));
                }
                visit(name, value)
            }
        }
    }
}
