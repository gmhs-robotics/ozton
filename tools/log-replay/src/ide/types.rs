//! Editor-neutral positions, diagnostics and the action queue shared by IDE panels.
use std::path::PathBuf;

/// Zero-based line and Unicode-scalar column inside that line.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct Pos {
    pub line: u32,
    pub col: u32,
}

impl Pos {
    pub(crate) const fn new(line: u32, col: u32) -> Self {
        Self { line, col }
    }
}

/// Half-open text range in [`Pos`] coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub(crate) struct Range {
    pub start: Pos,
    pub end: Pos,
}

impl Range {
    pub(crate) const fn new(start: Pos, end: Pos) -> Self {
        Self { start, end }
    }
    pub(crate) const fn point(at: Pos) -> Self {
        Self { start: at, end: at }
    }
    pub(crate) fn contains(&self, at: Pos) -> bool {
        self.start <= at && at < self.end.max(Pos::new(self.start.line, self.start.col + 1))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) enum Severity {
    Error,
    Warning,
    Info,
    Hint,
}

impl Severity {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
            Self::Info => "info",
            Self::Hint => "hint",
        }
    }
}

/// A compiler or language-server finding against an absolute source path.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Diagnostic {
    pub path: PathBuf,
    pub range: Range,
    pub severity: Severity,
    pub message: String,
    /// Producer, e.g. `rustc`, `clippy`, `rust-analyzer`.
    pub source: String,
    pub code: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Location {
    pub path: PathBuf,
    pub range: Range,
}

/// Replacement of `range` with `text`, in the coordinates of the unmodified document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct TextEdit {
    pub range: Range,
    pub text: String,
}

/// Requests from panels to the IDE shell; applied once per frame by [`super::Ide`].
#[derive(Clone, Debug)]
pub(crate) enum Action {
    /// Open (or focus) a file, optionally placing the cursor/selection.
    Open { path: PathBuf, at: Option<Range> },
    /// Open a read-only diff tab for a working-tree file.
    Diff { path: PathBuf, staged: bool },
    /// Select the file in the explorer.
    Reveal(PathBuf),
    /// A file was renamed on disk; retarget open buffers.
    Renamed { from: PathBuf, to: PathBuf },
    /// A file or directory was deleted on disk; close clean buffers below it.
    Deleted(PathBuf),
    /// Files on disk changed (e.g. checkout, replace-in-files); reload clean buffers.
    Reload,
    /// Run a command line in a new integrated terminal in the project root.
    RunInTerminal { title: String, command: String },
    Info(String),
    Error(String),
}

/// Converts a [`Pos`] to a char index within `text`; clamps to the line end / text end.
pub(crate) fn char_index(text: &str, at: Pos) -> usize {
    let mut index = 0;
    for (line_no, line) in text.split('\n').enumerate() {
        let chars = line.chars().count();
        if line_no as u32 == at.line {
            return index + (at.col as usize).min(chars);
        }
        index += chars + 1;
    }
    text.chars().count()
}

/// Converts a char index to a [`Pos`].
pub(crate) fn pos_of(text: &str, char_index: usize) -> Pos {
    let (mut line, mut col) = (0u32, 0u32);
    for c in text.chars().take(char_index) {
        if c == '\n' {
            line += 1;
            col = 0;
        } else {
            col += 1;
        }
    }
    Pos::new(line, col)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn positions_round_trip() {
        let text = "fn a() {\n    é\n}";
        for i in 0..=text.chars().count() {
            assert_eq!(char_index(text, pos_of(text, i)), i);
        }
        assert_eq!(char_index(text, Pos::new(1, 99)), 14);
        assert_eq!(char_index(text, Pos::new(9, 0)), text.chars().count());
    }
}
