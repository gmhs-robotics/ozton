use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use eframe::egui as eg;
use ozton_analysis::project::{Cad, CadJoint, CadJointMotion};

#[derive(Default)]
pub(super) struct Editor {
    name: String,
    model: Option<(PathBuf, Result<BTreeMap<usize, String>, String>)>,
}

impl Editor {
    pub fn ui(&mut self, ui: &mut eg::Ui, root: &Path, cad: &mut Cad) -> bool {
        ui.collapsing("Replay joints", |ui| self.edit(ui, root, cad))
            .body_returned
            .unwrap_or_default()
    }

    fn edit(&mut self, ui: &mut eg::Ui, root: &Path, cad: &mut Cad) -> bool {
        let path = root.join(&cad.path);
        if self
            .model
            .as_ref()
            .is_none_or(|(current, _)| *current != path)
        {
            self.model = Some((path.clone(), nodes(&path)));
        }
        let nodes = match &self.model.as_ref().unwrap().1 {
            Ok(nodes) => nodes,
            Err(error) => {
                ui.label(error);
                return false;
            }
        };
        let mut changed = false;
        let mut remove = None;
        for (name, joint) in &mut cad.joints {
            ui.push_id(name, |ui| {
                ui.collapsing(name, |ui| {
                    if joint.gltf_node.is_some() {
                        eg::ComboBox::from_id_salt("node")
                            .selected_text(
                                joint
                                    .gltf_node
                                    .and_then(|node| nodes.get(&node))
                                    .map_or("Select model node", String::as_str),
                            )
                            .show_ui(ui, |ui| {
                                for (&index, label) in nodes {
                                    changed |= ui
                                        .selectable_value(&mut joint.gltf_node, Some(index), label)
                                        .changed();
                                }
                            });
                    } else {
                        ui.label(joint.onshape_occurrence.join(" / "));
                    }
                    ui.horizontal(|ui| {
                        changed |= ui
                            .selectable_value(
                                &mut joint.motion,
                                CadJointMotion::Translation,
                                "Translation",
                            )
                            .changed();
                        changed |= ui
                            .selectable_value(
                                &mut joint.motion,
                                CadJointMotion::Rotation,
                                "Rotation",
                            )
                            .changed();
                    });
                    changed |= vector(ui, "Axis", &mut joint.axis_right_forward_up, "");
                    if joint.motion == CadJointMotion::Rotation {
                        changed |= vector(
                            ui,
                            "Hinge origin",
                            &mut joint.origin_right_forward_up_m,
                            " m",
                        );
                    }
                    ui.horizontal(|ui| {
                        ui.label("Position in the imported model");
                        changed |= ui
                            .add(
                                eg::DragValue::new(&mut joint.position_at_rest)
                                    .speed(0.01)
                                    .suffix(format!(" {}", joint.motion.unit())),
                            )
                            .changed();
                    });
                    if ui.small_button("Remove binding").clicked() {
                        remove = Some(name.clone());
                    }
                });
            });
        }
        if let Some(name) = remove {
            cad.joints.remove(&name);
            changed = true;
        }
        if cad.joints.values().any(|joint| joint.gltf_node.is_none()) {
            return changed;
        }
        let first_available = nodes.keys().copied().find(|node| {
            cad.joints
                .values()
                .all(|joint| joint.gltf_node != Some(*node))
        });
        ui.horizontal(|ui| {
            ui.add(eg::TextEdit::singleline(&mut self.name).hint_text("Recorded joint name"));
            let name = self.name.trim();
            if let Some(node) = first_available {
                if ui
                    .add_enabled(
                        !name.is_empty() && !cad.joints.contains_key(name),
                        eg::Button::new("Bind joint"),
                    )
                    .clicked()
                {
                    cad.joints.insert(
                        name.to_owned(),
                        CadJoint {
                            motion: CadJointMotion::Translation,
                            onshape_occurrence: Vec::new(),
                            gltf_node: Some(node),
                            axis_right_forward_up: [0.0, 0.0, 1.0],
                            origin_right_forward_up_m: [0.0; 3],
                            position_at_rest: 0.0,
                        },
                    );
                    self.name.clear();
                    changed = true;
                }
            }
        });
        changed
    }
}

fn vector(ui: &mut eg::Ui, label: &str, values: &mut [f32; 3], unit: &str) -> bool {
    ui.horizontal(|ui| {
        ui.label(label);
        let mut changed = false;
        for (value, name) in values.iter_mut().zip(["Right", "Forward", "Up"]) {
            changed |= ui
                .add(
                    eg::DragValue::new(value)
                        .speed(0.01)
                        .prefix(format!("{name} "))
                        .suffix(unit),
                )
                .changed();
        }
        changed
    })
    .inner
}

fn nodes(path: &Path) -> Result<BTreeMap<usize, String>, String> {
    let model = gltf::Gltf::open(path).map_err(|error| error.to_string())?;
    let scene = model
        .default_scene()
        .or_else(|| model.scenes().next())
        .ok_or("No GLB scene")?;
    let mut result = BTreeMap::new();
    let mut pending: Vec<_> = scene.nodes().collect();
    while let Some(node) = pending.pop() {
        let index = node.index();
        if result.contains_key(&index) {
            return Err("Model contains a cycle or a repeated node".into());
        }
        if node.mesh().is_some() || node.children().len() > 0 {
            result.insert(
                index,
                format!("{} · #{index}", node.name().unwrap_or("Unnamed node")),
            );
        }
        pending.extend(node.children());
    }
    Ok(result)
}
