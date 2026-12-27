//! Execute identical queries against a recorded session or a live snapshot.
mod channels;
use ozton_analysis::{analysis, log, tuning};
use serde_json::{json, Value};
pub fn arg(a: &[String], i: usize) -> Result<&str, crate::WorkspaceError> {
    Ok(a.get(i)
        .map(String::as_str)
        .ok_or_else(|| format!("Missing argument {i}; run capabilities"))?)
}
pub fn num<T: std::str::FromStr>(a: &[String], i: usize) -> Result<T, crate::WorkspaceError> {
    arg(a, i)?
        .parse()
        .map_err(|_| format!("Invalid numeric argument {i}"))
        .map_err(Into::into)
}
fn page<T>(
    items: impl Iterator<Item = T>,
    offset: usize,
    limit: usize,
) -> Result<Value, crate::WorkspaceError>
where
    T: serde::Serialize,
{
    if limit == 0 || limit > 10000 {
        return Err("limit must be 1..10000".into());
    }
    let mut iter = items.skip(offset);
    let data: Vec<_> = iter.by_ref().take(limit).collect();
    let next = iter.next().map(|_| offset + data.len());
    Ok(json!({"offset":offset,"count":data.len(),"next_offset":next,"items":data}))
}
fn window(a: &[String], start: usize) -> Result<(f64, f64), crate::WorkspaceError> {
    let lo: f64 = num(a, start)?;
    let hi: f64 = num(a, start + 1)?;
    if !lo.is_finite() || !hi.is_finite() || lo < 0.0 || hi < lo {
        return Err("Invalid interval".into());
    }
    Ok((lo, hi))
}
/// Execute a session-scoped analysis command directly on an already-decoded session.
/// Used by both the standalone CLI/MCP and the running Hub's local IPC server.
pub fn dispatch_on_session(
    a: &[String],
    s: &log::Session,
    path: &str,
    session_index: usize,
) -> Result<Value, crate::WorkspaceError> {
    let cmd = a.first().map(String::as_str).unwrap_or("");
    let result = match cmd {
        "inspect" => json!({
            "path": path,
            "session_index": session_index,
            "source": "hub_live_memory",
            "sessions": [analysis::summary(s)]
        }),
        "channels" => channels::describe(s),
        "events" => {
            let offset = if a.len() > 3 { num(a, 3)? } else { 0 };
            let limit = if a.len() > 4 { num(a, 4)? } else { 200 };
            page(
                s.event_indices.iter().map(|&i| analysis::row(&s.rows[i])),
                offset,
                limit,
            )?
        }
        "decode" => page(s.rows.iter().map(analysis::row), num(a, 3)?, num(a, 4)?)?,
        "query" => {
            let kind = arg(a, 3)?;
            let (lo, hi) = window(a, 4)?;
            page(
                s.rows
                    .iter()
                    .filter(|r| {
                        (r.kind == kind || r.identity() == kind)
                            && r.time.is_some_and(|t| t >= lo && t <= hi)
                    })
                    .map(analysis::row),
                num(a, 6)?,
                num(a, 7)?,
            )?
        }
        "series" => {
            let data = s.series.get(arg(a, 3)?).ok_or("Unknown channel")?;
            let (lo, hi) = window(a, 4)?;
            page(
                data.iter().filter(|p| p[0] >= lo && p[0] <= hi),
                num(a, 6)?,
                num(a, 7)?,
            )?
        }
        "tracking-error" => tuning::error(
            s,
            arg(a, 3)?,
            arg(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
        )?,
        "step" => tuning::step(
            s,
            arg(a, 3)?,
            num(a, 4)?,
            num(a, 5)?,
            num(a, 6)?,
            num(a, 7)?,
            num(a, 8)?,
        )?,
        _ => return Err(format!("Command {cmd} is not session-scoped").into()),
    };
    Ok(json!({"schema_version": 1, "command": cmd, "result": result}))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pagination_only_advertises_existing_pages() -> Result<(), crate::WorkspaceError> {
        assert_eq!(
            page(0..5, 2, 2)?,
            json!({"offset":2,"count":2,"next_offset":4,"items":[2,3]})
        );
        assert_eq!(page(0..4, 2, 2)?["next_offset"], Value::Null);
        assert_eq!(page(0..4, 8, 2)?["items"], json!([]));
        assert!(page(0..4, 0, 0).is_err());
        assert!(page(0..4, 0, 10001).is_err());
        Ok(())
    }

    #[test]
    fn intervals_require_finite_ordered_times() {
        for (lo, hi) in [("nan", "1"), ("1", "inf"), ("-1", "1"), ("2", "1")] {
            assert!(window(&[lo.into(), hi.into()], 0).is_err());
        }
        assert!(matches!(
            window(&["1".into(), "1".into()], 0),
            Ok((1.0, 1.0))
        ));
    }
}
