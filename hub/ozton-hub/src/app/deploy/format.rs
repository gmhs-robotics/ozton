//! Human-readable formatting for firmware artifacts, timestamps, sizes, and V5 slot metadata.
use std::time::{SystemTime, UNIX_EPOCH};

use ozton_analysis::deploy::Artifact;
use time::OffsetDateTime;

const J2000_EPOCH_SECS: i64 = 946_684_800;

/// Returns a human-readable size string (`KiB` / `MiB` / `B`).
pub(crate) fn format_bytes(bytes: u64) -> String {
    if bytes >= 1024 * 1024 {
        format!("{:.2} MiB", bytes as f64 / (1024.0 * 1024.0))
    } else if bytes >= 1024 {
        format!("{:.1} KiB", bytes as f64 / 1024.0)
    } else {
        format!("{bytes} B")
    }
}

/// Formats a Unix millisecond timestamp using the local timezone offset when available.
pub(crate) fn format_timestamp_ms(unix_ms: u64) -> String {
    let secs = (unix_ms / 1000) as i64;
    format_unix_secs(secs)
}

/// Formats a VEXos J2000 timestamp (seconds since 2000-01-01T00:00:00Z).
pub(crate) fn format_j2000(ts: i32) -> Option<String> {
    if ts <= 0 {
        return None;
    }
    Some(format_unix_secs(J2000_EPOCH_SECS + i64::from(ts)))
}

fn format_unix_secs(secs: i64) -> String {
    let Ok(dt) = OffsetDateTime::from_unix_timestamp(secs) else {
        return "—".to_owned();
    };
    let month = match dt.month() {
        time::Month::January => "Jan",
        time::Month::February => "Feb",
        time::Month::March => "Mar",
        time::Month::April => "Apr",
        time::Month::May => "May",
        time::Month::June => "Jun",
        time::Month::July => "Jul",
        time::Month::August => "Aug",
        time::Month::September => "Sep",
        time::Month::October => "Oct",
        time::Month::November => "Nov",
        time::Month::December => "Dec",
    };
    format!(
        "{month} {}, {:02}:{:02} UTC",
        dt.day(),
        dt.hour(),
        dt.minute()
    )
}

/// Returns a compact relative age string like `just now`, `4m ago`, `2h ago`, `3d ago`.
pub(crate) fn format_relative_ms(unix_ms: u64) -> String {
    let now_ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(unix_ms, |d| d.as_millis() as u64);
    let secs = now_ms.saturating_sub(unix_ms) / 1000;
    if secs < 45 {
        "just now".to_owned()
    } else if secs < 3600 {
        format!("{}m ago", secs / 60)
    } else if secs < 86_400 {
        format!("{}h ago", secs / 3600)
    } else {
        format!("{}d ago", secs / 86_400)
    }
}

/// Readable display title for a staged firmware build artifact.
pub(crate) fn artifact_title(a: &Artifact) -> String {
    let profile = if a.logging { "Logging" } else { "Standard" };
    let when = format_timestamp_ms(a.created_unix_ms);
    format!("{profile} · {when}")
}

/// Short git revision tag with `*` suffix when built from a dirty tree.
pub(crate) fn short_rev(rev: Option<&str>, dirty: Option<bool>) -> Option<String> {
    let rev = rev?;
    let short = rev.get(..7).unwrap_or(rev);
    if dirty == Some(true) {
        Some(format!("{short}*"))
    } else {
        Some(short.to_owned())
    }
}

/// Human-readable label for a VEXos program icon ID.
pub(crate) fn icon_label(icon_number: Option<u16>) -> &'static str {
    match icon_number {
        Some(0) => "VEX",
        Some(1) => "Cool X",
        Some(2) => "Question",
        Some(3) => "Pizza",
        Some(10) => "Clawbot",
        Some(11) => "Robot",
        Some(12) => "Power",
        Some(13) => "Planets",
        Some(27) => "Alien",
        Some(29) => "UFO",
        Some(50) => "Cup",
        Some(51) => "Ball",
        Some(920) => "Code",
        _ => "Program",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_sizes_and_revs() {
        assert_eq!(format_bytes(512), "512 B");
        assert_eq!(format_bytes(315_392), "308.0 KiB");
        assert_eq!(format_bytes(2 * 1024 * 1024), "2.00 MiB");
        assert_eq!(
            short_rev(Some("e53ffbec8ab8"), Some(true)).as_deref(),
            Some("e53ffbe*")
        );
        assert_eq!(
            short_rev(Some("694fa226abcd"), Some(false)).as_deref(),
            Some("694fa22")
        );
    }
}
