//! Stream-local matching shared by live collection and recording analysis.
use super::{RouteEvent, RouteMessage, Row};

#[derive(Debug)]
pub struct Run {
    pub stream_id: u64,
    pub run_id: Option<String>,
    pub label: String,
    /// Indices into the supplied rows, including duplicate representations.
    pub evidence: Vec<usize>,
    pub start: Option<usize>,
    pub end: Option<usize>,
    pub terminal: Option<RouteEvent>,
    /// Display boundary only. A later start never certifies an earlier ending.
    pub superseded: Option<usize>,
    structured_start: bool,
    legacy_start: bool,
    structured_end: bool,
}

impl Run {
    pub fn duration_s(&self, rows: &[Row]) -> Option<f64> {
        let start = &rows[self.start?];
        let end = &rows[self.end?];
        Some(end.timestamp_us?.checked_sub(start.timestamp_us?)? as f64 / 1_000_000.)
    }

    pub fn outcome<'a>(&self, rows: &'a [Row]) -> &'a str {
        self.end
            .and_then(|index| RouteEvent::read(&rows[index]))
            .map(|m| m.raw)
            .unwrap_or("unknown: no terminal event recorded")
    }

    /// Preserve the placement in calibration comparisons across log generations.
    pub fn description(&self, rows: &[Row]) -> String {
        let Some(i) = self.start else {
            return self.label.clone();
        };
        let row = &rows[i];
        if let (Some(alliance), Some(side)) = (row.label("alliance"), row.label("side")) {
            return format!("{:?}, alliance={alliance}, side={side}", self.label);
        }
        RouteEvent::read(row).map_or_else(|| self.label.clone(), |m| m.description.to_owned())
    }
}

#[derive(Default)]
pub struct History {
    pub runs: Vec<Run>,
    pub required: bool,
}

impl History {
    pub fn read(rows: &[Row]) -> Self {
        let mut history = Self::default();
        for (index, row) in rows.iter().enumerate() {
            history.observe(index, row);
        }
        history
    }

    /// Returns the affected run only for the first observation of each transition.
    pub fn observe(&mut self, index: usize, row: &Row) -> Option<&Run> {
        let message = RouteEvent::read(row)?;
        if message.event == RouteEvent::Required {
            self.required = true;
            return None;
        }
        let id = row
            .value("run_id")
            .map(|v| v.to_string())
            .filter(|s| !s.is_empty());
        let stream_id = row.stream_id;
        let start = message.event == RouteEvent::Started;
        let label = if message.label().is_empty() {
            String::new()
        } else {
            message.display_name()
        };
        let by_id = id.as_ref().and_then(|id| {
            self.runs
                .iter()
                .rposition(|r| r.stream_id == stream_id && r.run_id.as_ref() == Some(id))
        });
        let last = self.runs.iter().rposition(|r| r.stream_id == stream_id);
        let matched = by_id.or_else(|| {
            last.filter(|&i| {
                let r = &self.runs[i];
                if id.is_some() && r.run_id.is_some() {
                    return false;
                }
                if !label.is_empty() && !r.label.is_empty() && label != r.label {
                    return false;
                }
                if start {
                    r.end.is_none()
                        && if message.structured {
                            !r.structured_start
                        } else {
                            !r.legacy_start
                        }
                } else {
                    r.end.is_none()
                        || (r.terminal == Some(message.event)
                            && r.structured_end != message.structured)
                }
            })
        });
        let i = matched.unwrap_or_else(|| {
            if start {
                if let Some(i) = last.filter(|&i| self.runs[i].end.is_none()) {
                    self.runs[i].superseded = Some(index);
                }
            }
            self.runs.push(Run {
                stream_id,
                run_id: None,
                label: String::new(),
                evidence: Vec::new(),
                start: None,
                end: None,
                terminal: None,
                superseded: None,
                structured_start: false,
                legacy_start: false,
                structured_end: false,
            });
            self.runs.len() - 1
        });
        let run = &mut self.runs[i];
        run.evidence.push(index);
        if run.run_id.is_none() {
            run.run_id = id;
        }
        if run.label.is_empty() {
            run.label = label;
        }
        let fresh = run.record(index, message);
        fresh.then_some(run)
    }
}

impl Run {
    fn record(&mut self, index: usize, message: RouteMessage<'_>) -> bool {
        let start = message.event == RouteEvent::Started;
        self.legacy_start |= start && !message.structured;
        let (slot, structured) = if start {
            (&mut self.start, &mut self.structured_start)
        } else {
            (&mut self.end, &mut self.structured_end)
        };
        let fresh = slot.is_none();
        if fresh || (message.structured && !*structured) {
            *slot = Some(index);
            *structured = message.structured;
            if !start {
                self.terminal = Some(message.event);
            }
        }
        fresh
    }
}
