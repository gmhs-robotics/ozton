//! Code workspace: explorer, tabbed editor, search, source control, problems and terminals.
pub(crate) mod git;
pub(crate) mod lsp;
pub(crate) mod search;
pub(crate) mod term;
pub(crate) mod types;

use std::path::{Path, PathBuf};

use egui_macroquad::egui as eg;

use types::Action;

#[derive(Default)]
pub(crate) struct Ide {
    root: Option<PathBuf>,
    pub(crate) lsp: lsp::Lsp,
    pub(crate) git: git::SourceControl,
    pub(crate) terminals: term::Terminals,
    pub(crate) index: search::FileIndex,
    pub(crate) search: search::Search,
    pub(crate) check: search::CargoCheck,
    actions: Vec<Action>,
}

impl Ide {
    pub(crate) fn set_root(&mut self, root: Option<&Path>) {
        if self.root.as_deref() == root {
            return;
        }
        self.root = root.map(Path::to_path_buf);
        self.git.set_root(root);
        self.index.set_root(root);
    }

    pub(crate) fn ui(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default().show(ctx, |ui| {
            ui.label("Code workspace");
        });
        self.actions.clear();
    }
}

impl crate::App {
    pub(crate) fn code_ui(&mut self, ctx: &eg::Context) {
        let root = self.root().map(Path::to_path_buf);
        self.ide.set_root(root.as_deref());
        self.ide.ui(ctx);
    }
}
