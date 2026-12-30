//! Robot viewport Add actions share the same selection and editors as direct picking.
use gpui::{Context, Window};

use super::{command, header, Command, Hub};
use crate::workspaces::robot::{Addition, RobotSection, RobotSelection};

impl Hub {
    pub(crate) fn open_robot_add_menu(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.open_context_menu(window.mouse_position(), add_items(), window, cx);
    }
    pub(crate) fn begin_addition(&mut self, kind: Addition) {
        if self.model.require_finished_component() {
            return;
        }
        self.model.field.inspector_open = Some(true);
        if kind == Addition::Roller && self.selected_sprockets().is_some() {
            self.add_roller();
            return;
        }
        if kind == Addition::Band && self.model.robot_ui.connectors.len() == 2 {
            self.add_selected_band();
            return;
        }
        self.model.sim_config.close_route();
        let ui = &mut self.model.robot_ui;
        ui.clear_modes();
        ui.clear_selection();
        ui.set_section(if kind == Addition::Tags {
            RobotSection::AprilTags
        } else {
            RobotSection::Parts
        });
        ui.adding = Some(kind);
        ui.show_band_connectors = !matches!(kind, Addition::Tags | Addition::Roller);
        ui.show_all_cad_connectors = kind != Addition::Band;
    }

    pub(crate) fn pick_connector(&mut self, id: &str, shift: bool) {
        if self.model.deployment.busy()
            || self.model.sim_config.importing()
            || self.model.description.editing_device()
        {
            return;
        }
        if self.model.robot_ui.drawing.is_some() {
            self.model.robot_ui.notice = self
                .model
                .string_node(id)
                .err()
                .map(|e| (false, e.to_string()));
            return;
        }
        let ui = &mut self.model.robot_ui;
        ui.set_section(RobotSection::Parts);
        ui.selection = None;
        ui.notice = None;
        self.model.field.inspector_open = Some(true);
        if let Some(i) = ui.connectors.iter().position(|c| c == id) {
            ui.connectors.remove(i);
        } else {
            let sequence = matches!(ui.adding, Some(Addition::String | Addition::Guide));
            let direct = !sequence
                && (!shift || ui.adding == Some(Addition::Band))
                && ui.connectors.len() == 1;
            if !sequence && !shift && !direct {
                ui.connectors.clear();
            }
            ui.connectors.push(id.to_owned());
            if direct {
                self.add_selected_band();
            }
        }
    }

    pub(crate) fn add_selected_band(&mut self) {
        let [a, b] = self.model.robot_ui.connectors.as_slice() else {
            return;
        };
        match self.model.sim_config.connect_rubber_band(a, b) {
            Ok(id) => self.inspect_robot_modification(RobotSelection::RubberBand(id)),
            Err(error) => {
                let ui = &mut self.model.robot_ui;
                ui.connectors.pop();
                ui.notice = Some((false, error.to_string()));
            }
        }
    }

    pub(crate) fn selected_sprockets(&self) -> Option<[&[String]; 2]> {
        let [RobotSelection::CadPart(a), RobotSelection::CadPart(b)] =
            self.model.robot_ui.selected()
        else {
            return None;
        };
        let bundle = self.model.sim_config.bundle();
        (a.kind(bundle) == "Sprocket" && b.kind(bundle) == "Sprocket")
            .then_some([&a.occurrence, &b.occurrence])
    }

    pub(crate) fn add_roller(&mut self) {
        let Some(paths) = self
            .selected_sprockets()
            .map(|paths| paths.map(<[String]>::to_vec))
        else {
            return;
        };
        let Some(model) = self.model.preview_geometry.robot() else {
            return;
        };
        match self
            .model
            .sim_config
            .start_roller(model, paths.each_ref().map(Vec::as_slice))
        {
            Ok(()) => {
                let items = self.model.robot_ui.selected().to_vec();
                self.inspect_robot_modification(RobotSelection::Roller(items));
            }
            Err(error) => {
                self.model.robot_ui.notice = Some((false, error.to_owned()));
                self.model.field.inspector_open = Some(true);
            }
        }
    }
}

pub(super) fn add_items() -> Vec<super::MenuItem> {
    use super::MenuItem;
    let item =
        |kind: Addition, glyph| command(kind.title(), Some(glyph), None, Command::AddRobot(kind));
    vec![
        header("ADD"),
        command(
            "Search commands…",
            Some("search"),
            None,
            Command::QuickActions,
        ),
        MenuItem::Separator,
        MenuItem::Submenu(
            "Rigging",
            vec![item(Addition::Band, "link"), item(Addition::String, "link")],
        ),
        MenuItem::Submenu(
            "Mechanisms",
            vec![
                item(Addition::Roller, "circle"),
                item(Addition::Guide, "ruler"),
            ],
        ),
        MenuItem::Submenu("Tracking", vec![item(Addition::Tags, "tag")]),
    ]
}
