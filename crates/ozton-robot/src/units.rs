//! Unit-bearing length and angle values parsed from human-readable YAML strings.

use core::fmt;

use serde::{Deserialize, Serialize};

#[derive(Debug, thiserror::Error)]
pub enum UnitError {
    #[error("missing unit in '{0}'")]
    Missing(String),
    #[error("expected '<number> <unit>', got '{0}'")]
    Syntax(String),
    #[error("invalid {kind} number in '{input}'")]
    Number {
        kind: &'static str,
        input: String,
        #[source]
        source: std::num::ParseFloatError,
    },
    #[error("non-finite {kind} in '{input}'")]
    NonFinite { kind: &'static str, input: String },
    #[error("unknown {kind} unit '{unit}' in '{input}' (expected {expected})")]
    Unknown {
        kind: &'static str,
        input: String,
        unit: String,
        expected: &'static str,
    },
    #[error("non-zero {0} must specify a unit")]
    UnitRequired(&'static str),
}

/// Numeric zero is the only unitless quantity accepted by robot descriptions.
#[derive(Deserialize)]
#[serde(untagged)]
enum Quantity {
    Text(String),
    Number(f64),
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Quantity", into = "String")]
pub enum Length {
    M(f64),
    Mm(f64),
    Cm(f64),
    In(f64),
    Ft(f64),
}

impl Length {
    pub const ZERO: Self = Self::M(0.0);

    pub fn metres(self) -> f64 {
        match self {
            Self::M(v) => v,
            Self::Mm(v) => v * 0.001,
            Self::Cm(v) => v * 0.01,
            Self::In(v) => v * 0.0254,
            Self::Ft(v) => v * 0.3048,
        }
    }

    pub fn parse(input: &str) -> Result<Self, UnitError> {
        let trimmed = input.trim();
        if trimmed == "0" || trimmed == "0.0" {
            return Ok(Self::M(0.0));
        }
        let (value, unit) = split_number_and_unit(trimmed, "length")?;
        match unit.to_ascii_lowercase().as_str() {
            "m" | "meter" | "meters" | "metre" | "metres" => Ok(Self::M(value)),
            "mm" => Ok(Self::Mm(value)),
            "cm" => Ok(Self::Cm(value)),
            "in" | "inch" | "inches" => Ok(Self::In(value)),
            "ft" | "foot" | "feet" => Ok(Self::Ft(value)),
            _ => Err(UnitError::Unknown {
                kind: "length",
                unit: unit.into(),
                input: input.into(),
                expected: "m, mm, cm, in, or ft",
            }),
        }
    }
}

impl fmt::Display for Length {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::M(v) => write!(f, "{v} m"),
            Self::Mm(v) => write!(f, "{v} mm"),
            Self::Cm(v) => write!(f, "{v} cm"),
            Self::In(v) => write!(f, "{v} in"),
            Self::Ft(v) => write!(f, "{v} ft"),
        }
    }
}

impl From<Length> for String {
    fn from(value: Length) -> Self {
        value.to_string()
    }
}

impl TryFrom<Quantity> for Length {
    type Error = UnitError;
    fn try_from(value: Quantity) -> Result<Self, UnitError> {
        match value {
            Quantity::Text(text) => Self::parse(&text),
            Quantity::Number(0.0) => Ok(Self::ZERO),
            Quantity::Number(_) => Err(UnitError::UnitRequired("length")),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Quantity", into = "String")]
pub enum Angle {
    Deg(f64),
    Rad(f64),
}

impl Angle {
    pub const ZERO: Self = Self::Deg(0.0);

    pub fn degrees(self) -> f64 {
        match self {
            Self::Deg(v) => v,
            Self::Rad(v) => v.to_degrees(),
        }
    }

    pub fn radians(self) -> f64 {
        match self {
            Self::Deg(v) => v.to_radians(),
            Self::Rad(v) => v,
        }
    }

    pub fn parse(input: &str) -> Result<Self, UnitError> {
        let trimmed = input.trim();
        if trimmed == "0" || trimmed == "0.0" {
            return Ok(Self::ZERO);
        }
        let (value, unit) = split_number_and_unit(trimmed, "angle")?;
        match unit.to_ascii_lowercase().as_str() {
            "deg" | "degree" | "degrees" => Ok(Self::Deg(value)),
            "rad" | "radian" | "radians" => Ok(Self::Rad(value)),
            _ => Err(UnitError::Unknown {
                kind: "angle",
                unit: unit.into(),
                input: input.into(),
                expected: "deg or rad",
            }),
        }
    }
}

impl fmt::Display for Angle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Deg(v) => write!(f, "{v} deg"),
            Self::Rad(v) => write!(f, "{v} rad"),
        }
    }
}

impl From<Angle> for String {
    fn from(value: Angle) -> Self {
        value.to_string()
    }
}

impl TryFrom<Quantity> for Angle {
    type Error = UnitError;
    fn try_from(value: Quantity) -> Result<Self, UnitError> {
        match value {
            Quantity::Text(text) => Self::parse(&text),
            Quantity::Number(0.0) => Ok(Self::ZERO),
            Quantity::Number(_) => Err(UnitError::UnitRequired("angle")),
        }
    }
}

fn split_number_and_unit<'a>(
    trimmed: &'a str,
    kind: &'static str,
) -> Result<(f64, &'a str), UnitError> {
    let idx = trimmed
        .find(|c: char| c.is_ascii_alphabetic() || c.is_whitespace())
        .ok_or_else(|| UnitError::Missing(trimmed.into()))?;
    let num = trimmed[..idx].trim();
    let unit = trimmed[idx..].trim();
    if num.is_empty() || unit.is_empty() {
        return Err(UnitError::Syntax(trimmed.into()));
    }
    let value = num.parse::<f64>().map_err(|source| UnitError::Number {
        kind,
        input: trimmed.into(),
        source,
    })?;
    if !value.is_finite() {
        return Err(UnitError::NonFinite {
            kind,
            input: trimmed.into(),
        });
    }
    Ok((value, unit))
}
