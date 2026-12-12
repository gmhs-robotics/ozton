//! Unit-bearing length and angle values parsed from human-readable YAML strings.

use core::fmt;

use serde::{Deserialize, Deserializer, Serialize, Serializer, de};

#[derive(Clone, Copy, Debug, PartialEq)]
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

    pub fn parse(input: &str) -> Result<Self, String> {
        let trimmed = input.trim();
        if trimmed == "0" || trimmed == "0.0" {
            return Ok(Self::M(0.0));
        }
        let (num_str, unit) = split_number_and_unit(trimmed)?;
        let value: f64 = num_str
            .parse()
            .map_err(|_| format!("invalid length number in '{input}'"))?;
        if !value.is_finite() {
            return Err(format!("non-finite length in '{input}'"));
        }
        match unit.to_ascii_lowercase().as_str() {
            "m" | "meter" | "meters" | "metre" | "metres" => Ok(Self::M(value)),
            "mm" => Ok(Self::Mm(value)),
            "cm" => Ok(Self::Cm(value)),
            "in" | "inch" | "inches" => Ok(Self::In(value)),
            "ft" | "foot" | "feet" => Ok(Self::Ft(value)),
            _ => Err(format!(
                "unknown length unit '{unit}' in '{input}' (expected m, mm, cm, in, or ft)"
            )),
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

impl Serialize for Length {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_string())
    }
}

impl<'de> Deserialize<'de> for Length {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Visitor;
        impl de::Visitor<'_> for Visitor {
            type Value = Length;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a length string with units such as '7.55 in' or '0.3 m'")
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Length, E> {
                Length::parse(v).map_err(E::custom)
            }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Length, E> {
                if v == 0 {
                    Ok(Length::ZERO)
                } else {
                    Err(E::custom(
                        "non-zero length must specify a unit (e.g. 'in', 'mm', 'm')",
                    ))
                }
            }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Length, E> {
                if v == 0 {
                    Ok(Length::ZERO)
                } else {
                    Err(E::custom(
                        "non-zero length must specify a unit (e.g. 'in', 'mm', 'm')",
                    ))
                }
            }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Length, E> {
                if v == 0.0 {
                    Ok(Length::ZERO)
                } else {
                    Err(E::custom(
                        "non-zero length must specify a unit (e.g. 'in', 'mm', 'm')",
                    ))
                }
            }
        }
        deserializer.deserialize_any(Visitor)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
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

    pub fn parse(input: &str) -> Result<Self, String> {
        let trimmed = input.trim();
        if trimmed == "0" || trimmed == "0.0" {
            return Ok(Self::ZERO);
        }
        let (num_str, unit) = split_number_and_unit(trimmed)?;
        let value: f64 = num_str
            .parse()
            .map_err(|_| format!("invalid angle number in '{input}'"))?;
        if !value.is_finite() {
            return Err(format!("non-finite angle in '{input}'"));
        }
        match unit.to_ascii_lowercase().as_str() {
            "deg" | "degree" | "degrees" => Ok(Self::Deg(value)),
            "rad" | "radian" | "radians" => Ok(Self::Rad(value)),
            _ => Err(format!(
                "unknown angle unit '{unit}' in '{input}' (expected deg or rad)"
            )),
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

impl Serialize for Angle {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.to_string())
    }
}

impl<'de> Deserialize<'de> for Angle {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Visitor;
        impl de::Visitor<'_> for Visitor {
            type Value = Angle;
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("an angle string with units such as '90 deg' or '1.57 rad'")
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Angle, E> {
                Angle::parse(v).map_err(E::custom)
            }
            fn visit_i64<E: de::Error>(self, v: i64) -> Result<Angle, E> {
                if v == 0 {
                    Ok(Angle::ZERO)
                } else {
                    Err(E::custom(
                        "non-zero angle must specify a unit ('deg' or 'rad')",
                    ))
                }
            }
            fn visit_u64<E: de::Error>(self, v: u64) -> Result<Angle, E> {
                if v == 0 {
                    Ok(Angle::ZERO)
                } else {
                    Err(E::custom(
                        "non-zero angle must specify a unit ('deg' or 'rad')",
                    ))
                }
            }
            fn visit_f64<E: de::Error>(self, v: f64) -> Result<Angle, E> {
                if v == 0.0 {
                    Ok(Angle::ZERO)
                } else {
                    Err(E::custom(
                        "non-zero angle must specify a unit ('deg' or 'rad')",
                    ))
                }
            }
        }
        deserializer.deserialize_any(Visitor)
    }
}

fn split_number_and_unit(trimmed: &str) -> Result<(&str, &str), String> {
    let idx = trimmed
        .find(|c: char| c.is_ascii_alphabetic() || c.is_whitespace())
        .ok_or_else(|| format!("missing unit in '{trimmed}'"))?;
    let num = trimmed[..idx].trim();
    let unit = trimmed[idx..].trim();
    if num.is_empty() || unit.is_empty() {
        return Err(format!("expected '<number> <unit>', got '{trimmed}'"));
    }
    Ok((num, unit))
}
