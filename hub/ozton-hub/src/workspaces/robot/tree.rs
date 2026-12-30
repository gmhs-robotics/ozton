//! The outliner and viewport share occurrence identity and the same property editors.
mod assembly;
mod properties;
mod rows;
#[cfg(test)]
mod tests;
pub(super) use properties::properties;
mod view;
use std::collections::HashSet;

use gpui::{ScrollStrategy, UniformListScrollHandle};

use super::{sim_config::SimConfigPanel, PickedCadPart, RobotSection, RobotSelection as Selection};
use crate::{shell::Hub, Form};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub(crate) enum Branch {
    Components,
    Strings,
    Bands,
    Slides,
    Materials,
    Tags,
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
    Band(String, bool),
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
    pub(crate) collapsed: bool,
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
                    Selection::RubberBand(id) => Item::Band(id.clone(), false),
                    Selection::RubberBandNet(id) => Item::Band(id.clone(), true),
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
        if app.sim_config.route_modified() || app.robot_ui.adding.is_some() {
            if app.robot_ui.adding.is_none() {
                app.robot_ui.set_section(RobotSection::Parts);
            }
            app.fail("Apply or cancel the component edit first.");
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
            Band(id, true) => Selection::RubberBandNet(id.clone()),
            Band(id, false) => Selection::RubberBand(id.clone()),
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
        let selection = if shift
            && matches!(
                selection,
                Selection::CadPart(_) | Selection::RubberBand(_) | Selection::RubberBandNet(_)
            ) {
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
