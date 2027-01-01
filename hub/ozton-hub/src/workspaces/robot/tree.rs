//! The outliner and viewport share occurrence identity and the same property editors.
mod assembly;
mod properties {
    use super::{Branch, Form, Item, SimConfigPanel};

    pub(in crate::workspaces::robot) fn properties(
        ui: &mut Form,
        config: &mut SimConfigPanel,
        item: &Item,
    ) {
        let Some(bundle) = config.bundle() else {
            return;
        };
        let c = &bundle.constraints;
        let xyz = |a: [f64; 3]| {
            format!(
                "{:.1}, {:.1}, {:.1} mm",
                a[0] * 1000.,
                a[1] * 1000.,
                a[2] * 1000.
            )
        };
        match item {
            Item::Feature(Branch::Joints, i) => {
                if let Some(j) = c.joints.get(*i) {
                    ui.heading("Revolute mate");
                    ui.label(&j.name);
                    ui.readout("Parent", &j.parent_body);
                    ui.readout("Child", &j.child_body);
                    ui.weak("Anchor in assembly coordinates");
                    ui.monospace(xyz(j.anchor_onshape_m));
                    if let Some([lo, hi]) = j.limits_rad {
                        ui.readout(
                            "Limits",
                            format!("{:.1}° to {:.1}°", lo.to_degrees(), hi.to_degrees()),
                        );
                    }
                }
            }
            Item::Feature(Branch::Connectors, i) => {
                if let Some(a) = c.connectors.get(*i) {
                    ui.heading("Mate connector");
                    ui.label(&a.name);
                    ui.weak(&a.owner);
                    ui.readout("Body", &a.body_id);
                    ui.weak("Position in body coordinates");
                    ui.monospace(xyz(a.position_body_m));
                }
            }
            Item::Feature(Branch::Gears, i) => config.gear_properties(ui, *i),
            _ => {}
        }
    }
}
mod rows;
pub(super) use properties::properties;
mod view;
use std::collections::HashSet;

use gpui::{ScrollStrategy, UniformListScrollHandle};

use super::{sim_config::SimConfigPanel, PickedCadPart, RobotSection, RobotSelection as Selection};
use crate::{shell::Hub, Form};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub(crate) enum Branch {
    Cad(usize),
    Joints,
    Gears,
    Connectors,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub(crate) enum Item {
    Branch(Branch),
    Part(usize),
    String(String),
    Band(String),
    Slide(String),
    Sheet(String),
    Contact(Vec<String>),
    Tag(usize),
    Feature(Branch, usize),
}

#[derive(Default)]
pub(crate) struct State {
    query: String,
    open: HashSet<Branch>,
    pub(crate) detail: Option<Item>,
    last_selection: Vec<Item>,
    scroll: UniformListScrollHandle,
    source: Option<std::path::PathBuf>,
}

impl State {
    fn expanded(&self, key: Branch) -> bool {
        self.open.contains(&key) || !self.query.trim().is_empty()
    }
    fn toggle(&mut self, key: Branch) {
        if !self.open.remove(&key) {
            self.open.insert(key);
        }
    }
}

impl Hub {
    fn tree_selection(&self) -> Vec<Item> {
        let app = &self.model;
        if app.robot_ui.section == RobotSection::Parts {
            if let Some((id, guide)) = app.sim_config.route_key() {
                return vec![if guide {
                    Item::Slide(id.into())
                } else {
                    Item::String(id.into())
                }];
            }
            if let Some(item) = &app.robot_ui.tree.detail {
                return vec![item.clone()];
            }
        }
        let mut items: Vec<_> = app
            .robot_ui
            .selected()
            .iter()
            .filter_map(|selection| {
                Some(match selection {
                    Selection::RubberBand(id) => Item::Band(id.clone()),
                    Selection::Polycarbonate(id) => Item::Sheet(id.clone()),
                    Selection::ContactMaterial(path) => Item::Contact(path.clone()),
                    Selection::AprilTag(i) => Item::Tag(*i),
                    _ => return None,
                })
            })
            .collect();
        if items.is_empty() {
            if let Some(robot) = app.preview_geometry.robot() {
                let tree = robot.hierarchy();
                for path in app.selected_cad_occurrences() {
                    if let Some(&i) = tree.by_occurrence.get(path) {
                        items.push(if tree.nodes[i].children.is_empty() {
                            Item::Part(i)
                        } else {
                            Item::Branch(Branch::Cad(i))
                        });
                    }
                }
            }
        }
        items
    }

    fn activate_tree_item(&mut self, item: &Item, shift: bool) {
        use Item::*;
        if let Branch(key) = item {
            self.model.robot_ui.hovered_string = None;
            self.model.robot_ui.tree.toggle(*key);
            return;
        }
        let app = &mut self.model;
        if app.sim_config.importing() || app.deployment.busy() {
            return;
        }
        if app.description.editing_device() {
            app.fail("Finish the device edit before changing selection.");
            return;
        }
        if app.require_finished_component() {
            return;
        }
        if app.robot_ui.adding.is_some() {
            app.fail("Finish or cancel the component first.");
            return;
        }
        app.sim_config.close_route();
        app.robot_ui.tree.detail = None;
        app.robot_ui.clear_modes();
        let selection = match item {
            Part(index) => {
                let Some(robot) = app.preview_geometry.robot() else {
                    return;
                };
                let Some(hit) = robot
                    .hierarchy()
                    .nodes
                    .get(*index)
                    .and_then(|n| n.part)
                    .and_then(|i| robot.part_at(i))
                else {
                    return;
                };
                Selection::CadPart(PickedCadPart::from_hit(app.sim_config.bundle(), hit))
            }
            Band(id) => Selection::RubberBand(id.clone()),
            Sheet(id) => Selection::Polycarbonate(id.clone()),
            Contact(path) => Selection::ContactMaterial(path.clone()),
            Tag(i) => {
                app.robot_ui.active_tag_index = *i;
                app.robot_ui.set_section(RobotSection::AprilTags);
                app.robot_ui.selection = Some(Selection::AprilTag(*i));
                return;
            }
            _ => {
                app.robot_ui.clear_selection();
                app.robot_ui.set_section(RobotSection::Parts);
                match item {
                    String(id) => app.sim_config.edit_string(id),
                    Slide(id) => app.sim_config.edit_guide(id),
                    Feature(..) => app.robot_ui.tree.detail = Some(item.clone()),
                    _ => {}
                }
                return;
            }
        };
        let selection =
            if shift && matches!(selection, Selection::CadPart(_) | Selection::RubberBand(_)) {
                let Some(s) = app.robot_ui.toggle(selection) else {
                    app.robot_ui.clear_selection();
                    return;
                };
                s
            } else {
                selection
            };
        self.inspect_robot_modification(selection);
    }
}

#[cfg(test)]
mod tests {
    use ozton_robot_model::RobotCadBundle;

    use super::*;
    use crate::models::robot::RobotModel;

    #[test]
    fn exported_assembly_and_viewport_share_occurrences() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton");
        let bundle = RobotCadBundle::load_file(&dir, None).unwrap();
        let robot =
            RobotModel::load_sim(&bundle.compile().unwrap(), &bundle.meshes_path(), None).unwrap();
        let model = robot.hierarchy();
        let mut state = State::default();
        state.open.extend((0..model.nodes.len()).map(Branch::Cad));
        let rows = state.rows(Some(model), &bundle, &[]);
        assert!(rows.iter().any(|r| matches!(r.item, Item::Feature(..))));
        assert!(rows
            .iter()
            .all(|r| r.depth > 0 || !matches!(r.item, Item::Feature(..))));
        let mut parts = HashSet::new();
        for row in &rows {
            if let Item::Part(index) = row.item {
                let part = model.nodes[index].part.unwrap();
                assert!(parts.insert(part));
                assert!(robot.part_at(part).is_some());
            }
        }
        assert!(!parts.is_empty());
        for (part, (path, _, _)) in robot.cad_parts().enumerate() {
            assert!(parts.remove(&part));
            let index = model.by_occurrence[path];
            assert_eq!(model.nodes[index].part, Some(part));
        }
        assert!(parts.is_empty());

        let leaf = rows
            .iter()
            .filter(|r| matches!(r.item, Item::Part(_)))
            .max_by_key(|r| r.depth)
            .unwrap();
        assert!(leaf.depth > 0);
        state.open.clear();
        state.reveal(&leaf.item, Some(model), &bundle);
        assert!(state
            .rows(Some(model), &bundle, &[])
            .iter()
            .any(|r| r.item == leaf.item));
        state.open.clear();
        state.query = leaf.name.to_uppercase();
        let results = state.rows(Some(model), &bundle, &[]);
        assert!(results
            .iter()
            .any(|r| r.item == leaf.item && r.depth == leaf.depth));
        state.query = "missing assembly XYZ987".into();
        assert!(state.rows(Some(model), &bundle, &[]).is_empty());
    }
}
