use percent_encoding::percent_decode_str;
use std::{collections::{BTreeMap, HashMap}, io::{self, BufRead}, path::Path};

#[derive(Debug, Clone)]
pub struct Row {
    pub kind: String,
    pub fields: BTreeMap<String, String>,
    pub line: usize,
    pub time: Option<f64>,
}
impl Row {
    pub fn text(&self, key: &str) -> &str {
        self.fields.get(key).map(String::as_str).unwrap_or("")
    }
    pub fn num(&self, key: &str) -> Option<f64> {
        let n: f64 = match self.text(key) {
            "true" => 1.0,
            "false" => 0.0,
            v => v.parse().ok()?,
        };
        n.is_finite().then_some(n)
    }
    pub fn identity(&self) -> String {
        let ids = ["source", "port", "index", "name", "axis", "stage"];
        let tags: Vec<_> = ids.iter().filter_map(|k| {
            let v = self.text(k);
            (!v.is_empty()).then(|| format!("{k}={v}"))
        }).collect();
        if tags.is_empty() { self.kind.clone() }
        else { format!("{} [{}]", self.kind, tags.join(" ")) }
    }
}

#[derive(Default)]
pub struct Session {
    pub rows: Vec<Row>,
    pub skipped: usize,
    pub origin: f64,
    /// Tracking sample clock to logger clock, inferred only from paired observations.
    pub tracking_offset_ms: Option<f64>,
    pub duration: f64,
    pub series: BTreeMap<String, Vec<[f64; 2]>>,
    pub streams: BTreeMap<String, Vec<usize>>,
}
impl Session {
    fn finish(&mut self) {
        // Older firmware uses separate clock origins for tracking snapshots and
        // log events. TRACKING_UPDATE reports both clocks on the same row.
        let mut offsets:Vec<f64>=self.rows.iter().filter(|r|r.kind=="TRACKING_UPDATE")
            .filter_map(|r|Some(r.time?-r.num("snapshot_ms")?)).filter(|v|v.is_finite()).collect();
        offsets.sort_by(f64::total_cmp);
        if offsets.len()>=2 {
            let median=offsets[offsets.len()/2];
            // Only align a consistent offset; never silently invent timing.
            if offsets.iter().filter(|&&v|(v-median).abs()<=5.0).count()*4>=offsets.len()*3 {
                self.tracking_offset_ms=Some(median);
            }
        }
        if let Some(offset)=self.tracking_offset_ms {
            for row in &mut self.rows {
                if matches!(row.kind.as_str(),"LOCALIZATION"|"LOCALIZATION_POSE"|"LOCALIZATION_RANGE"|"VELOCITY_UNCERTAINTY"|"TRACKING_INPUT"|"TRACKING_WHEEL") {
                    row.time=row.time.map(|v|v+offset);
                }
            }
        }
        self.origin = self.rows.iter().filter_map(|r| r.time)
            .min_by(f64::total_cmp).unwrap_or(0.0);
        // Keep untimed metadata accessible without assigning it a fabricated clock.
        self.rows.sort_by(|a,b| match (a.time,b.time) {
            (Some(a), Some(b)) => a.total_cmp(&b),
            (None, None) => std::cmp::Ordering::Equal,
            (None, _) => std::cmp::Ordering::Less,
            (_, None) => std::cmp::Ordering::Greater,
        });
        for (i, row) in self.rows.iter_mut().enumerate() {
            if let Some(raw_time) = row.time {
                let time = (raw_time - self.origin) / 1000.0;
                row.time = Some(time);
                self.duration = self.duration.max(time);
                let id = row.identity();
                self.streams.entry(id.clone()).or_default().push(i);
                for key in row.fields.keys() {
                    if ["t_ms", "sample_ms", "sample_us", "seq", "sequence", "port", "index"].contains(&key.as_str()) {
                        continue;
                    }
                    if let Some(v) = row.num(key) {
                        self.series.entry(format!("{id}.{key}")).or_default().push([time, v]);
                    }
                }
            }
        }
    }
    pub fn sample_time(&self, ms:f64)->f64 {(ms+self.tracking_offset_ms.unwrap_or(0.0)-self.origin)/1000.0}
    pub fn latest(&self, stream: &str, time: f64) -> Option<&Row> {
        let indices = self.streams.get(stream)?;
        let end = indices.partition_point(|&i| self.rows[i].time.is_some_and(|t| t <= time));
        self.rows.get(*indices.get(end.checked_sub(1)?)?)
    }
}

type Schema = (String, Vec<String>);
fn decoded(s: &str) -> String {
    percent_decode_str(s).decode_utf8_lossy().into_owned()
}

pub fn read(path: &Path) -> io::Result<Vec<Session>> {
    parse(io::BufReader::new(std::fs::File::open(path)?))
}

pub fn parse(mut reader: impl BufRead) -> io::Result<Vec<Session>> {
    let mut sessions = vec![Session::default()];
    let mut schemas: HashMap<String, Schema> = HashMap::new();
    let mut previous: HashMap<String, Vec<String>> = HashMap::new();
    let mut raw = Vec::new();
    let mut line = 0;
    loop {
        raw.clear();
        if reader.read_until(b'\n', &mut raw)? == 0 { break; }
        line += 1;
        let session = sessions.last_mut().ok_or_else(|| io::Error::other("missing session"))?;
        if !raw.ends_with(b"\n") { session.skipped += 1; break; }
        let decoded_line = String::from_utf8_lossy(&raw);
        let parts: Vec<_> = decoded_line.trim_end_matches(['\r','\n']).split(',').collect();
        if parts.len() < 2 { continue; }
        let id = parts[1];
        let (kind, fields) = match parts[0] {
            "S" if parts.len() >= 4 => {
                schemas.insert(id.into(), (parts[2].into(), parts[3..].iter().map(|s| (*s).into()).collect()));
                previous.remove(id);
                continue;
            }
            "R" | "D" => {
                let Some((kind, keys)) = schemas.get(id) else {
                    session.skipped += 1; continue;
                };
                let values = if parts[0] == "R" {
                    (parts.len() - 2 == keys.len()).then(|| parts[2..].iter().map(|s| (*s).to_owned()).collect::<Vec<_>>())
                } else {
                    previous.get(id).and_then(|base| {
                        let mask = u128::from_str_radix(parts.get(2)?, 16).ok()?;
                        if base.len() != keys.len() || base.len() > 128 ||
                            (base.len() < 128 && mask >> base.len() != 0) ||
                            mask.count_ones() as usize != parts.len().saturating_sub(3) {
                            return None;
                        }
                        let mut changes = parts[3..].iter();
                        base.iter().enumerate().map(|(i,v)| {
                            if mask & (1u128 << i) != 0 { changes.next().map(|s| (*s).to_owned()) }
                            else { Some(v.clone()) }
                        }).collect::<Option<Vec<_>>>()
                    })
                };
                let Some(values) = values else {
                    previous.remove(id);
                    session.skipped += 1;
                    continue;
                };
                let fields = keys.iter().cloned().zip(values.iter().map(|v| decoded(v))).collect();
                previous.insert(id.into(), values);
                (kind.clone(), fields)
            }
            "DBG" => {
                let fields: BTreeMap<_,_> = parts[2..].iter().filter_map(|s| {
                    let (k,v) = s.split_once('=')?;
                    Some((k.to_owned(), decoded(v)))
                }).collect();
                if id == "SESSION" {
                    schemas.clear(); previous.clear();
                    if !session.rows.is_empty() { sessions.push(Session::default()); }
                } else if id == "SD_GAP" && fields.get("uncertain_bytes").is_some_and(|v| v != "0") {
                    previous.clear();
                }
                (id.to_owned(), fields)
            }
            _ => {
                // Preserve operational text (including warnings) for inspection.
                let mut fields = BTreeMap::new();
                fields.insert("message".to_owned(), decoded_line.trim().to_owned());
                ("TEXT".to_owned(), fields)
            }
        };
        let time = fields.get("t_ms").and_then(|s| s.parse::<f64>().ok()).filter(|v| v.is_finite());
        if let Some(session) = sessions.last_mut() {
            session.rows.push(Row {kind, fields, line, time});
        }
    }
    sessions.retain(|s| !s.rows.is_empty() || s.skipped > 0);
    for session in &mut sessions { session.finish(); }
    Ok(sessions)
}

pub fn export(path:&Path,format:&str,mut out:impl io::Write)->Result<(),String>{
    use percent_encoding::{utf8_percent_encode,CONTROLS,AsciiSet};
    const ESC:&AsciiSet=&CONTROLS.add(b',').add(b'%').add(b'=');
    let sessions=read(path).map_err(|e|e.to_string())?;
    if !matches!(format,"jsonl"|"legacy"|"text"){return Err("Export format must be jsonl, legacy or text".into());}
    for (session,s) in sessions.iter().enumerate(){
        let mut rows:Vec<_>=s.rows.iter().collect();
        rows.sort_by_key(|r|r.line);
        for r in rows{
            if r.kind=="TEXT"{continue;}
            match format{
                "jsonl"=>{
                    let mut object=serde_json::Map::new();
                    object.insert("session".into(),serde_json::json!(session+1));
                    object.insert("kind".into(),serde_json::json!(r.kind));
                    for(k,v)in &r.fields{
                        if matches!(k.as_str(),"session"|"kind"){continue;}
                        let value=if r.kind=="BUILD"&&k!="t_ms"{serde_json::json!(v)}
                            else if v=="true"||v=="false"{serde_json::json!(v=="true")}
                            else if matches!(v.to_ascii_lowercase().as_str(),"nan"|"inf"|"-inf"|"none"){serde_json::Value::Null}
                            else if let Ok(n)=v.parse::<i64>(){serde_json::json!(n)}
                            else if let Ok(n)=v.parse::<u64>(){serde_json::json!(n)}
                            else if let Ok(n)=v.parse::<f64>(){serde_json::json!(n)}
                            else{serde_json::json!(v)};
                        object.insert(k.clone(),value);
                    }
                    serde_json::to_writer(&mut out,&object).map_err(|e|e.to_string())?;
                    writeln!(out).map_err(|e|e.to_string())?;
                }
                "legacy"=>{
                    write!(out,"DBG,{}",r.kind).map_err(|e|e.to_string())?;
                    for(k,v)in &r.fields{write!(out,",{}={}",k,utf8_percent_encode(v,ESC)).map_err(|e|e.to_string())?;}
                    writeln!(out).map_err(|e|e.to_string())?;
                }
                _=>{
                    writeln!(out,"session {}  {:>9}  {:<20}  {}",session+1,
                        r.time.map(|v|format!("{v:.3}s")).unwrap_or_default(),r.kind,
                        if r.kind=="EVENT"{crate::analysis::event_title(r)}else{format!("{:?}",r.fields)}).map_err(|e|e.to_string())?;
                }
            }
        }
    }
    Ok(())
}
