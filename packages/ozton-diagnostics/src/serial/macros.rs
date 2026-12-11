//! Select the macro definition when compiling the diagnostics crate. Consumers
//! neither read the clock nor evaluate log arguments in an unlogged build.

/// Emit a binary event containing a human-readable message.
#[cfg(feature = "logging")]
#[macro_export]
macro_rules! log_event {
    ($level:ident, $source:expr, $($arg:tt)*) => {{
        let level = $crate::serial::Level::$level;
        if $crate::serial::enabled(level) {
            $crate::serial::message(level, $crate::serial::now(), $source, format_args!($($arg)*));
        }
    }};
}

#[cfg(not(feature = "logging"))]
#[macro_export]
macro_rules! log_event {
    ($level:ident, $source:expr, $($arg:tt)*) => {{
        if false {
            let _ = ($source, format_args!($($arg)*));
        }
    }};
}

/// Emit typed telemetry fields. Values must be comma-free single-line strings.
#[cfg(feature = "logging")]
#[macro_export]
macro_rules! log_row {
    ($level:ident, $kind:expr, $($arg:tt)*) => {{
        if $crate::serial::recording_enabled() {
            $crate::serial::row(
                $crate::serial::Level::$level,
                $crate::serial::now(),
                $kind,
                format_args!($($arg)*),
            );
        }
    }};
}

#[cfg(not(feature = "logging"))]
#[macro_export]
macro_rules! log_row {
    ($level:ident, $kind:expr, $($arg:tt)*) => {{
        if false {
            let _ = ($kind, format_args!($($arg)*));
        }
    }};
}

/// Emit binary fields directly; no format_args or decimal parsing.
#[cfg(feature = "logging")]
#[macro_export]
macro_rules! log_fields {
    ($level:ident, $kind:expr, $fields:expr) => {{
        if $crate::serial::recording_enabled() {
            $crate::serial::row_typed(
                $crate::serial::Level::$level,
                $crate::serial::now(),
                $kind,
                $fields,
            );
        }
    }};
}

#[cfg(not(feature = "logging"))]
#[macro_export]
macro_rules! log_fields {
    ($level:ident, $kind:expr, $fields:expr) => {{
        if false {
            let _ = ($kind, $fields);
        }
    }};
}
