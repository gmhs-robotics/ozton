use gpui::Window;
use ozton_sim_core::behavior::Op;

use super::tabs::delete_profile;
use crate::{shell::Hub, sim::behaviors::Editor};

#[derive(Clone)]
pub(crate) enum BehaviorCommand {
    Undo,
    Redo,
    Add,
    Duplicate,
    Delete,
    Fit,
    Arrange,
    ToggleAddMenu,
    Save,
    ToggleStartPlacement,
    ResetZoom,
    ToggleProperties,
    SelectProfile { name: String, rename: bool },
    RenameProfile(Option<String>),
    DuplicateProfile(Option<String>),
    DeleteProfile(String),
    NewProfile,
    ReloadProfiles,
    Disconnect,
    ShowProperties,
    AddAtContext,
    InsertNode(&'static str, Op),
}

fn select_preserving_bounds(editor: &mut Editor, name: Option<&str>) {
    if let Some(name) = name.filter(|&name| editor.name != name) {
        let bounds = editor.view.bounds;
        editor.select(name.to_owned());
        editor.view.bounds = bounds;
    }
}

impl Hub {
    pub(crate) fn dispatch_behavior(
        &mut self,
        action: BehaviorCommand,
        window: &mut Window,
    ) -> bool {
        let editor = &mut self.model.behaviors;
        match action {
            BehaviorCommand::Undo => editor.undo(),
            BehaviorCommand::Redo => editor.redo(),
            BehaviorCommand::Duplicate => editor.duplicate(),
            BehaviorCommand::Delete => editor.remove(),
            BehaviorCommand::Fit => {
                editor.view.cancel();
                editor.fit();
            }
            BehaviorCommand::Arrange => {
                editor.view.cancel();
                editor.arrange();
            }
            BehaviorCommand::ToggleAddMenu => {
                let v = &mut editor.view;
                if v.menu.is_some() {
                    v.cancel();
                } else {
                    v.open_menu(v.size() * 0.5);
                }
            }
            BehaviorCommand::Save => {
                editor.view.cancel();
                match editor.save() {
                    Ok(()) => self.model.succeed("Behavior profiles saved"),
                    Err(err) => self.model.fail(err),
                }
            }
            BehaviorCommand::ToggleStartPlacement => {
                editor.view.cancel();
                editor.preview.start ^= true;
                editor.hide_properties = false;
            }
            BehaviorCommand::ResetZoom => {
                let view = &mut editor.view;
                view.zoom_at(view.size() * 0.5, 1.0 / view.zoom.max(0.08));
                view.zoom = 1.0;
            }
            BehaviorCommand::ToggleProperties => editor.hide_properties ^= true,
            BehaviorCommand::SelectProfile { name, rename } => {
                if editor.name != name {
                    editor.select(name);
                }
                editor.view.cancel();
                if rename {
                    editor.begin_rename();
                }
            }
            BehaviorCommand::RenameProfile(name) => {
                select_preserving_bounds(editor, name.as_deref());
                editor.begin_rename();
                editor.view.cancel();
            }
            BehaviorCommand::DuplicateProfile(name) => {
                select_preserving_bounds(editor, name.as_deref());
                editor.new_tab(true);
                editor.view.cancel();
            }
            BehaviorCommand::DeleteProfile(name) => {
                editor.view.cancel();
                delete_profile(editor, &name);
            }
            BehaviorCommand::NewProfile => {
                editor.view.cancel();
                editor.new_tab(false);
            }
            BehaviorCommand::ReloadProfiles => {
                editor.view.cancel();
                self.model
                    .request(crate::app::transition::Transition::ReloadProfiles);
            }
            BehaviorCommand::Disconnect => editor.unlink(),
            BehaviorCommand::ShowProperties => {
                editor.hide_properties = false;
                editor.preview.start = false;
                editor.view.cancel();
            }
            BehaviorCommand::AddAtContext => {
                if let Some(menu) = &mut editor.view.menu {
                    menu.context = false;
                    menu.socket = None;
                    menu.category = None;
                }
            }
            BehaviorCommand::InsertNode(title, op) => editor.add(title, op),
            BehaviorCommand::Add if !editor.name.is_empty() => {
                let view = &mut editor.view;
                view.open_menu(view.local(window.mouse_position()));
            }
            BehaviorCommand::Add => return false,
        }

        true
    }
}
