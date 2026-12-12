//! Persisted editor preferences.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum AutoSave {
    #[default]
    Off,
    /// Save dirty documents after `auto_save_delay_ms` without edits.
    AfterDelay,
    /// Save dirty documents when switching tabs or leaving the Code workspace.
    OnFocusChange,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct EditorSettings {
    pub font_size: f32,
    pub tab_size: u32,
    pub insert_spaces: bool,
    pub word_wrap: bool,
    pub line_numbers: bool,
    pub indent_guides: bool,
    pub highlight_current_line: bool,
    pub auto_close_brackets: bool,
    pub auto_save: AutoSave,
    pub auto_save_delay_ms: u64,
    pub format_on_save: bool,
    pub trim_trailing_whitespace: bool,
    pub insert_final_newline: bool,
    /// Run `cargo check` after saving a Rust source when rust-analyzer is not running.
    pub check_on_save: bool,
    pub language_server: bool,
    pub rust_analyzer_command: String,
    pub hover_delay_ms: u64,
}

impl Default for EditorSettings {
    fn default() -> Self {
        Self {
            font_size: 13.5,
            tab_size: 4,
            insert_spaces: true,
            word_wrap: false,
            line_numbers: true,
            indent_guides: true,
            highlight_current_line: true,
            auto_close_brackets: true,
            auto_save: AutoSave::Off,
            auto_save_delay_ms: 1000,
            format_on_save: false,
            trim_trailing_whitespace: true,
            insert_final_newline: true,
            check_on_save: false,
            language_server: true,
            rust_analyzer_command: "rust-analyzer".into(),
            hover_delay_ms: 450,
        }
    }
}

impl EditorSettings {
    pub(crate) fn indent_unit(&self) -> String {
        if self.insert_spaces {
            " ".repeat(self.tab_size.clamp(1, 16) as usize)
        } else {
            "\t".into()
        }
    }

    pub(crate) fn clamp(&mut self) {
        self.font_size = self.font_size.clamp(8.0, 40.0);
        self.tab_size = self.tab_size.clamp(1, 16);
        self.auto_save_delay_ms = self.auto_save_delay_ms.clamp(100, 60_000);
        self.hover_delay_ms = self.hover_delay_ms.clamp(100, 5_000);
    }
}
