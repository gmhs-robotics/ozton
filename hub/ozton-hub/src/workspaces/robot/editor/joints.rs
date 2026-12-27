use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

use ozton_analysis::project::{CadJoint, CadJointMotion};

use crate::Form;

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
    choices: Result<Vec<(Selector, String)>, crate::HubError>,
}

impl Editor {
    pub fn ui(
        &mut self,
        ui: &mut Form,
        path: &Path,
        joints: &mut BTreeMap<String, CadJoint>,
        occurrences: bool,
    ) -> bool {
        ui.collapsing("Replay joints", |ui| {
            self.edit(ui, path, joints, occurrences)
        })
        .unwrap_or_default()
    }

    fn edit(
        &mut self,
        ui: &mut Form,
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
                ui.p.red,
                "Some joints need a new geometry selection for this model.",
            );
        }
        let mut changed = false;
        let mut remove = None;
        for (name, joint) in joints.iter_mut() {
            let original = Selector::from_joint(joint);
            ui.scope(name, |ui| {
                ui.collapsing(name, |ui| {
                    let mut selection = Some(original.clone());
                    let missing = !choices.iter().any(|(key, _)| *key == original);
                    if missing {
                        ui.colored_label(ui.p.red, "Geometry missing from this model");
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
                    if ui.button("Remove binding") {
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
            ui.row(|ui| {
                ui.text(&mut self.name, "Recorded joint name");
                choose(ui, choices, &mut self.geometry, |key| {
                    !selected.contains(key)
                });
                let name = self.name.trim();
                if let Some(geometry) = self
                    .geometry
                    .as_ref()
                    .filter(|key| !selected.contains(*key))
                {
                    if ui.enabled_action(
                        !name.is_empty() && !joints.contains_key(name),
                        "Bind joint",
                    ) {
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
    ui: &mut Form,
    choices: &[(Selector, String)],
    selection: &mut Option<Selector>,
    available: impl Fn(&Selector) -> bool,
) -> bool {
    let label = choices
        .iter()
        .find(|(key, _)| Some(key) == selection.as_ref());
    ui.collapsing(
        label.map_or("Select moving geometry", |(_, label)| label.as_str()),
        |ui| {
            let mut changed = false;
            for (key, label) in choices.iter().filter(|(key, _)| available(key)) {
                if ui.action(true, Some(key) == selection.as_ref(), label) {
                    *selection = Some(key.clone());
                    changed = true;
                }
            }
            changed
        },
    )
    .unwrap_or_default()
}
