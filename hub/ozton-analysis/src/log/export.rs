use std::{collections::BTreeMap, io, path::Path};

use ozton_log::{self as wire, Packet};

use super::reader::{read, scan};

pub fn export(path: &Path, format: &str, mut out: impl io::Write) -> Result<(), String> {
    match format {
        "jsonl" => {
            let file = std::fs::File::open(path).map_err(|error| error.to_string())?;
            scan(io::BufReader::new(file), |packet| {
                serde_json::to_writer(&mut out, &json_record(&packet))?;
                writeln!(out)
            })
            .map_err(|error| error.to_string())?;
        }
        "text" => {
            let sessions = read(path).map_err(|error| error.to_string())?;
            for (index, session) in sessions.iter().enumerate() {
                let mut rows: Vec<_> = session.rows.iter().collect();
                rows.sort_by_key(|row| row.line);
                for row in rows {
                    let time = row
                        .time
                        .map(|time| format!("{time:.3}s"))
                        .unwrap_or_default();
                    let fields = if row.kind == "EVENT" {
                        crate::analysis::event_title(row)
                    } else {
                        let fields: BTreeMap<_, _> = row
                            .fields()
                            .map(|(key, value)| (key, value.to_string()))
                            .collect();
                        format!("{fields:?}")
                    };
                    writeln!(
                        out,
                        "session {}  {time:>9}  {:<20}  {fields}",
                        index + 1,
                        row.kind
                    )
                    .map_err(|error| error.to_string())?;
                }
            }
        }
        _ => return Err("Export format must be jsonl or text".into()),
    }
    Ok(())
}

pub(crate) fn json_value(value: wire::Value<'_>) -> serde_json::Value {
    use serde_json::json;
    match value {
        wire::Value::Text(v) => json!(v),
        wire::Value::Bytes(v) => json!(v),
        wire::Value::Bool(v) => json!(v),
        wire::Value::Number(v) => json!(v),
        wire::Value::Unsigned(v) => json!(v),
        wire::Value::Signed(v) => json!(v),
    }
}

pub(super) fn json_record(packet: &Packet) -> serde_json::Value {
    use serde_json::json;
    let mut fields = serde_json::Map::new();
    for (key, value) in packet.fields() {
        let json = json_value(value);
        fields.insert(key.into(), json);
    }
    fields.insert("session".into(), json!(1));
    fields.insert("stream_id".into(), json!(packet.stream_id()));
    fields.insert("kind".into(), json!(packet.kind()));
    if let Some(us) = packet.micros() {
        fields.insert("t_ms".into(), json!(us as f64 / 1000.0));
    }
    fields.into()
}
