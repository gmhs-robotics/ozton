use std::{
    fs::File,
    io::{BufRead, BufReader, Write},
    path::{Path, PathBuf},
};

use super::*;
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Event {
    pub time_s: f64,
    pub profile: String,
    pub node: String,
    pub kind: String,
    pub detail: String,
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Report {
    pub events: Vec<Event>,
    pub releases: u32,
    pub contacts: u32,
    #[serde(default)]
    pub captures: u32,
    pub failures: Vec<String>,
    pub active: BTreeMap<String, Vec<String>>,
    pub pending: Vec<String>,
}
impl Report {
    pub fn push(&mut self, e: Event) {
        let key = format!("{}/{}", e.profile, e.node);
        match e.kind.as_str() {
            "release" => self.releases += 1,
            "contact" => self.contacts += 1,
            "capture" => self.captures += 1,
            "failure" => {
                self.pending
                    .retain(|k| !k.starts_with(&format!("{}/", e.profile)));
                self.failures
                    .push(format!("{key} at {:.3}s: {}", e.time_s, e.detail));
            }
            "waiting" => self.pending.push(key),
            "passed" => self.pending.retain(|k| k != &key),
            "on" => {
                self.active
                    .entry(e.profile.clone())
                    .or_default()
                    .push(e.node.clone());
                return;
            }
            "off" => {
                self.active
                    .entry(e.profile)
                    .or_default()
                    .retain(|n| *n != e.node);
                return;
            }
            "reset" => {
                self.active.clear();
                self.pending.clear();
            }
            _ => {}
        }
        self.events.push(e)
    }
    pub fn read(path: &Path) -> Result<Self, String> {
        let mut report = Self::default();
        let reader = BufReader::new(File::open(path).map_err(|e| e.to_string())?);
        for line in reader.lines() {
            let line = line.map_err(|e| e.to_string())?;
            report.push(serde_json::from_str(&line).map_err(|e| e.to_string())?);
        }
        Ok(report)
    }
}
pub struct Trace(File);
impl Trace {
    pub const ENV: &'static str = "OZTON_SIM_BEHAVIOR_TRACE";
    pub fn path(log: &Path) -> PathBuf {
        log.with_extension("behavior.jsonl")
    }
    pub fn create(path: &Path) -> std::io::Result<Self> {
        File::create_new(path).map(Self)
    }
    pub fn record(&mut self, event: &Event) -> std::io::Result<()> {
        let mut bytes = serde_json::to_vec(event)?;
        bytes.push(b'\n');
        self.0.write_all(&bytes)
    }
}
