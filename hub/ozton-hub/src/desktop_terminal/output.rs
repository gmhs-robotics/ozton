use super::*;

/// Zero-based journal positions let the scroller keep its anchor when old lines expire.
pub(crate) struct TerminalSnapshot {
    pub lines: Vec<(usize, LineKind, String)>,
    pub errors: usize,
    pub warnings: usize,
    sequence: usize,
    filter: String,
    level: LogFilter,
    show_from: usize,
}

impl TerminalSnapshot {
    pub fn matches_filter(&self, terminal: &Terminal) -> bool {
        self.filter == terminal.filter
            && self.level == terminal.level
            && self.show_from == terminal.show_from
    }

    pub fn current(&self, terminal: &Terminal) -> bool {
        self.matches_filter(terminal) && self.sequence == journal::sequence()
    }

    pub fn text(&self) -> String {
        self.lines
            .iter()
            .map(|(_, _, line)| line.as_str())
            .collect::<Vec<_>>()
            .join("\n")
    }
}

impl Terminal {
    pub(crate) fn snapshot(&self) -> TerminalSnapshot {
        let (sequence, lines) = journal::snapshot();
        self.filter_lines(sequence, lines)
    }

    fn filter_lines(&self, sequence: usize, all_lines: Vec<String>) -> TerminalSnapshot {
        let buffer_start = sequence.saturating_sub(all_lines.len());
        let start = buffer_start.max(self.show_from);
        let skip = start.saturating_sub(buffer_start);
        let needle = self.filter.trim().to_ascii_lowercase();

        let mut errors = 0usize;
        let mut warnings = 0usize;
        let mut lines = Vec::new();

        for (index, line) in all_lines.into_iter().enumerate().skip(skip) {
            let kind = classify_line(&line);
            match kind {
                LineKind::Error => errors += 1,
                LineKind::Warning => warnings += 1,
                _ => {}
            }
            let level_match = match self.level {
                LogFilter::All => true,
                LogFilter::Errors => kind == LineKind::Error,
                LogFilter::Warnings => matches!(kind, LineKind::Warning | LineKind::Error),
                LogFilter::Build => {
                    let (source, _, _) = parse_header(&line);
                    matches!(
                        source,
                        "build" | "upload" | "run" | "build+upload" | "terminal"
                    ) || matches!(
                        kind,
                        LineKind::Build | LineKind::Success | LineKind::Error | LineKind::Warning
                    )
                }
            };
            if level_match && (needle.is_empty() || line.to_ascii_lowercase().contains(&needle)) {
                lines.push((buffer_start + index, kind, line));
            }
        }
        TerminalSnapshot {
            lines,
            errors,
            warnings,
            sequence,
            level: self.level,
            filter: self.filter.clone(),
            show_from: self.show_from,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filtering_and_copy_include_the_earliest_retained_match() {
        let lines: Vec<_> = (0..1500)
            .map(|i| format!("[build] ERROR case {i}"))
            .collect();
        let mut term = Terminal {
            level: LogFilter::Errors,
            filter: "CASE".into(),
            ..Default::default()
        };
        let snap = term.filter_lines(2500, lines.clone());
        assert_eq!(snap.errors, 1500);
        assert_eq!(snap.text(), lines.join("\n"));
        term.show_from = 2000;
        assert!(!snap.matches_filter(&term));
        let snap = term.filter_lines(2500, lines);
        assert_eq!(snap.lines.len(), 500);
        assert_eq!(snap.lines[0].0, 2000);
    }
}
