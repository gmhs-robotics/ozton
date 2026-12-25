use std::{io, time::Duration};

use super::{StreamId, Value, encode_typed_in};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointUnit {
    Metres,
    Radians,
}

impl JointUnit {
    pub const fn symbol(self) -> &'static str {
        match self {
            Self::Metres => "m",
            Self::Radians => "rad",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointSource {
    Robot,
    Simulation,
}

impl JointSource {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Robot => "robot",
            Self::Simulation => "simulation",
        }
    }
}

/// A measured joint coordinate, relative to its calibrated zero.
#[derive(Clone, Copy, Debug)]
pub struct JointPosition<'a> {
    pub source: JointSource,
    pub name: &'a str,
    pub unit: JointUnit,
    pub position: f64,
    pub velocity: Option<f64>,
}

impl JointPosition<'_> {
    pub fn encode(self, output: &mut Vec<u8>, at: Duration) -> io::Result<()> {
        self.encode_in(output, 0, at)
    }

    pub fn encode_in(self, output: &mut Vec<u8>, stream: StreamId, at: Duration) -> io::Result<()> {
        if self.name.is_empty()
            || !((self.position as f32).is_finite())
            || self
                .velocity
                .is_some_and(|value| !(value as f32).is_finite())
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid joint sample",
            ));
        }
        encode_typed_in(
            output,
            stream,
            "JOINT_POSITION",
            Some(at),
            [
                ("source", Value::Text(self.source.label())),
                ("name", Value::Text(self.name)),
                ("unit", Value::Text(self.unit.symbol())),
                ("position", Value::measurement(self.position)),
            ]
            .into_iter()
            .chain(
                self.velocity
                    .map(|value| ("velocity", Value::measurement(value))),
            ),
        )
    }
}
