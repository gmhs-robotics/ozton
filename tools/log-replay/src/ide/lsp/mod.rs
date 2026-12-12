//! rust-analyzer (LSP) client. Owned by the LSP worker; the editor uses only this API.
//!
//! All calls are non-blocking. Requests return a [`RequestId`]; results arrive through
//! [`Lsp::poll`], which the shell calls once per frame.
use std::{collections::BTreeMap, path::{Path, PathBuf}};

use super::types::{Diagnostic, Location, Pos, Range, TextEdit};

pub(crate) type RequestId = u64;

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum LspStatus {
    Stopped,
    Starting,
    /// Indexing / loading workspace; message is human-readable progress.
    Busy(String),
    Ready,
    Failed(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CompletionKind { Function, Method, Field, Variable, Struct, Enum, Module, Keyword, Snippet, Constant, Trait, Other }

#[derive(Clone, Debug)]
pub(crate) struct CompletionItem {
    pub label: String,
    pub detail: Option<String>,
    pub documentation: Option<String>,
    pub kind: CompletionKind,
    /// Plain text to insert (snippet placeholders already stripped).
    pub insert: String,
    /// Range replaced by `insert`; `None` means the identifier prefix before the cursor.
    pub replace: Option<Range>,
    /// Extra edits, e.g. auto-imports.
    pub additional_edits: Vec<TextEdit>,
}

#[derive(Clone, Debug)]
pub(crate) struct Symbol {
    pub name: String,
    pub kind: String,
    pub range: Range,
    pub depth: usize,
}

#[derive(Clone, Debug)]
pub(crate) struct SignatureHelp {
    pub label: String,
    pub active_parameter: Option<(usize, usize)>,
    pub documentation: Option<String>,
}

#[derive(Clone, Debug)]
pub(crate) struct CodeAction {
    pub title: String,
    pub edits: BTreeMap<PathBuf, Vec<TextEdit>>,
}

#[derive(Clone, Debug)]
pub(crate) enum LspEvent {
    Completion { id: RequestId, items: Vec<CompletionItem> },
    Hover { id: RequestId, markdown: String },
    /// Results of definition / references / implementation requests.
    Locations { id: RequestId, locations: Vec<Location> },
    /// Rename or formatting result; apply to buffers (or disk for unopened files).
    Edits { id: RequestId, edits: BTreeMap<PathBuf, Vec<TextEdit>> },
    Symbols { id: RequestId, path: PathBuf, symbols: Vec<Symbol> },
    Signature { id: RequestId, help: Option<SignatureHelp> },
    CodeActions { id: RequestId, actions: Vec<CodeAction> },
    /// Request failed or returned nothing useful.
    Failed { id: RequestId, message: String },
}

#[derive(Default)]
pub(crate) struct Lsp {
    diagnostics: BTreeMap<PathBuf, Vec<Diagnostic>>,
}

impl Lsp {
    /// Starts rust-analyzer for a Cargo project root if not already running for it.
    pub(crate) fn start(&mut self, _root: &Path, _command: &str) {}
    pub(crate) fn stop(&mut self) {}
    pub(crate) fn status(&self) -> LspStatus { LspStatus::Stopped }
    pub(crate) fn poll(&mut self) -> Vec<LspEvent> { Vec::new() }
    /// Whether `path` is handled by the server (Rust sources and Cargo manifests).
    pub(crate) fn supports(&self, path: &Path) -> bool { path.extension().is_some_and(|e| e == "rs") }

    pub(crate) fn did_open(&mut self, _path: &Path, _text: &str) {}
    /// Full-document sync; `version` increases monotonically per document.
    pub(crate) fn did_change(&mut self, _path: &Path, _text: &str, _version: i32) {}
    pub(crate) fn did_save(&mut self, _path: &Path) {}
    pub(crate) fn did_close(&mut self, _path: &Path) {}
    pub(crate) fn diagnostics(&self) -> &BTreeMap<PathBuf, Vec<Diagnostic>> { &self.diagnostics }

    pub(crate) fn completion(&mut self, _path: &Path, _at: Pos) -> Option<RequestId> { None }
    pub(crate) fn hover(&mut self, _path: &Path, _at: Pos) -> Option<RequestId> { None }
    pub(crate) fn definition(&mut self, _path: &Path, _at: Pos) -> Option<RequestId> { None }
    pub(crate) fn references(&mut self, _path: &Path, _at: Pos) -> Option<RequestId> { None }
    pub(crate) fn implementations(&mut self, _path: &Path, _at: Pos) -> Option<RequestId> { None }
    pub(crate) fn rename(&mut self, _path: &Path, _at: Pos, _new_name: &str) -> Option<RequestId> { None }
    pub(crate) fn format(&mut self, _path: &Path, _tab_size: u32, _spaces: bool) -> Option<RequestId> { None }
    pub(crate) fn symbols(&mut self, _path: &Path) -> Option<RequestId> { None }
    pub(crate) fn signature(&mut self, _path: &Path, _at: Pos) -> Option<RequestId> { None }
    pub(crate) fn code_actions(&mut self, _path: &Path, _range: Range) -> Option<RequestId> { None }
}

/// Applies non-overlapping edits (original-document coordinates) to `text`.
pub(crate) fn apply_edits(text: &str, edits: &[TextEdit]) -> String {
    let mut sorted: Vec<_> = edits.iter().collect();
    sorted.sort_by_key(|e| std::cmp::Reverse(e.range.start));
    let mut chars: Vec<char> = text.chars().collect();
    for edit in sorted {
        let a = super::types::char_index(text, edit.range.start);
        let b = super::types::char_index(text, edit.range.end).max(a);
        chars.splice(a..b, edit.text.chars());
    }
    chars.into_iter().collect()
}
