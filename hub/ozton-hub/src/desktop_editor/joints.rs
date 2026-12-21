use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

use eframe::egui as eg;
use ozton_analysis::project::{CadJoint, CadJointMotion};

mod axes;
mod choices;
use choices::Selector;

#[derive(Default)]
pub(super) struct Editor {
    name: String,
    geometry: Option<Selector>,
    model: Option<Model>,
}

struct Model {
    path: PathBuf,
    occurrences: bool,
    choices: Result<Vec<(Selector, String)>, String>,
}

impl Editor {
    pub fn ui(
        &mut self,
        ui: &mut eg::Ui,
        path: &Path,
        joints: &mut BTreeMap<String, CadJoint>,
        occurrences: bool,
    ) -> bool {
        ui.collapsing("Replay joints", |ui| {
            self.edit(ui, path, joints, occurrences)
        })
        .body_returned
        .unwrap_or_default()
    }

    fn edit(
        &mut self,
        ui: &mut eg::Ui,
        path: &Path,
        joints: &mut BTreeMap<String, CadJoint>,
        occurrences: bool,
    ) -> bool {
        if self
            .model
            .as_ref()
            .is_none_or(|model| model.path != path || model.occurrences != occurrences)
        {
            self.model = Some(Model {
                path: path.to_owned(),
                occurrences,
                choices: choices::load(path, occurrences),
            });
            self.geometry = None;
        }
        let choices = match &self.model.as_ref().unwrap().choices {
            Ok(choices) => choices,
            Err(error) => {
                ui.label(error);
                return false;
            }
        };
        let mut selected: BTreeSet<_> = joints.values().map(Selector::from_joint).collect();
        let missing_geometry = selected
            .iter()
            .any(|selector| !choices.iter().any(|(key, _)| key == selector));
        if missing_geometry {
            ui.colored_label(
                crate::theme::Palette::from_ui(ui).red,
                "Some joints need a new geometry selection for this model.",
            );
        }
        let mut changed = false;
        let mut remove = None;
        for (name, joint) in joints.iter_mut() {
            let original = Selector::from_joint(joint);
            ui.push_id(name, |ui| {
                ui.collapsing(name, |ui| {
                    let mut selection = Some(original.clone());
                    let missing = !choices.iter().any(|(key, _)| *key == original);
                    if missing {
                        ui.colored_label(
                            crate::theme::Palette::from_ui(ui).red,
                            "Geometry missing from this model",
                        );
                    }
                    if choose(ui, choices, &mut selection, |key| {
                        key == &original || !selected.contains(key)
                    }) {
                        if let Some(key) = selection {
                            selected.remove(&original);
                            selected.insert(key.clone());
                            key.assign(joint);
                            changed = true;
                        }
                    }
                    changed |= axes::edit(ui, joint);
                    if ui.small_button("Remove binding").clicked() {
                        remove = Some(name.clone());
                    }
                });
            });
        }
        if let Some(name) = remove {
            if let Some(joint) = joints.remove(&name) {
                selected.remove(&Selector::from_joint(&joint));
            }
            changed = true;
        }
        if choices.is_empty() {
            ui.label("The model has no selectable moving geometry.");
        } else {
            ui.horizontal_wrapped(|ui| {
                ui.add(eg::TextEdit::singleline(&mut self.name).hint_text("Recorded joint name"));
                choose(ui, choices, &mut self.geometry, |key| {
                    !selected.contains(key)
                });
                let name = self.name.trim();
                if let Some(geometry) = self
                    .geometry
                    .as_ref()
                    .filter(|key| !selected.contains(*key))
                {
                    if ui
                        .add_enabled(
                            !name.is_empty() && !joints.contains_key(name),
                            eg::Button::new("Bind joint"),
                        )
                        .clicked()
                    {
                        let mut joint = CadJoint {
                            motion: CadJointMotion::Translation,
                            onshape_occurrence: Vec::new(),
                            gltf_node: None,
                            axis_right_forward_up: [0.0, 0.0, 1.0],
                            origin_right_forward_up_m: [0.0; 3],
                            position_at_rest: 0.0,
                        };
                        geometry.assign(&mut joint);
                        joints.insert(name.to_owned(), joint);
                        self.name.clear();
                        self.geometry = None;
                        changed = true;
                    }
                }
            });
        }
        changed
    }
}

fn choose(
    ui: &mut eg::Ui,
    choices: &[(Selector, String)],
    selection: &mut Option<Selector>,
    available: impl Fn(&Selector) -> bool,
) -> bool {
    let label = choices
        .iter()
        .find(|(key, _)| Some(key) == selection.as_ref());
    eg::ComboBox::from_id_salt("geometry")
        .selected_text(label.map_or("Select moving geometry", |(_, label)| label.as_str()))
        .show_ui(ui, |ui| {
            let mut changed = false;
            for (key, label) in choices.iter().filter(|(key, _)| available(key)) {
                if ui
                    .selectable_label(Some(key) == selection.as_ref(), label)
                    .clicked()
                {
                    *selection = Some(key.clone());
                    changed = true;
                }
            }
            changed
        })
        .inner
        .unwrap_or_default()
}
