use std::io;

use super::{MAX_PAYLOAD, Value, invalid};

pub trait Field {
    #[doc(hidden)]
    fn with_value<R>(self, visit: impl FnOnce(&str, Value<'_>) -> io::Result<R>) -> io::Result<R>;
}

impl Field for (&str, Value<'_>) {
    fn with_value<R>(self, visit: impl FnOnce(&str, Value<'_>) -> io::Result<R>) -> io::Result<R> {
        visit(self.0, self.1)
    }
}

/// Adapter for format_args diagnostic call sites.
#[doc(hidden)]
pub enum FormattedField<'a> {
    Typed(&'a str, Value<'a>),
    Raw(&'a str, &'a str, bool),
}

impl Field for FormattedField<'_> {
    fn with_value<R>(self, visit: impl FnOnce(&str, Value<'_>) -> io::Result<R>) -> io::Result<R> {
        let (key, raw, force_text) = match self {
            Self::Typed(key, value) => return visit(key, value),
            Self::Raw(key, raw, force_text) => (key, raw, force_text),
        };
        if !force_text {
            let number = match raw {
                "true" => Some(Value::Bool(true)),
                "false" => Some(Value::Bool(false)),
                _ => raw
                    .parse::<u64>()
                    .ok()
                    .map(Value::Unsigned)
                    .or_else(|| raw.parse::<i64>().ok().map(Value::Signed))
                    .or_else(|| raw.parse::<f64>().ok().map(Value::Number)),
            };
            if let Some(value) = number {
                return visit(key, value);
            }
        }
        if !raw.contains('%') {
            return visit(key, Value::Text(raw));
        }
        if raw.len() > MAX_PAYLOAD {
            return Err(invalid("telemetry text exceeds maximum size"));
        }
        let mut decoded = Vec::with_capacity(raw.len());
        let mut input = raw.as_bytes().iter().copied();
        while let Some(byte) = input.next() {
            if byte == b'%' {
                let mut escape = input.clone();
                let hex = |digit| char::from(digit).to_digit(16).map(|v| v as u8);
                if let Some((high, low)) =
                    escape.next().and_then(hex).zip(escape.next().and_then(hex))
                {
                    decoded.push(high << 4 | low);
                    input = escape;
                    continue;
                }
            }
            decoded.push(byte);
        }
        let text = std::str::from_utf8(&decoded).map_err(|_| invalid("invalid telemetry text"))?;
        visit(key, Value::Text(text))
    }
}
