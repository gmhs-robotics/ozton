use super::{Cable, Draft, Editor, Form, SimRobotSpec};
use crate::{
    workspaces::robot::{routing::Drawing, sim_config::SimConfigPanel, Addition, RobotInteraction},
    HubError,
};

impl Editor {
    pub(in crate::workspaces::robot::sim_config) fn active(&self) -> bool {
        self.draft.is_some()
    }

    pub(super) fn open(&mut self, id: &str, line: &Cable) {
        self.repair_spec = None;
        self.query.clear();
        self.draft = Some(Draft::Cable(id.to_owned(), line.clone()));
    }

    pub(super) fn redraw(
        &self,
        ui: &mut Form,
        state: &mut RobotInteraction,
        spec: Option<&SimRobotSpec>,
    ) {
        let Some(Draft::Cable(_, line)) = &self.draft else {
            return;
        };
        let Some(spec) = spec else { return };
        if !line.selected_only {
            return;
        }
        let (draw, select) = ui.row(|ui| (ui.button("Redraw"), ui.button("Edit points")));
        if !draw && !select {
            return;
        }
        let points = nodes(line).cloned().collect::<Vec<_>>();
        state.clear_modes();
        state.adding = Some(Addition::String);
        state.redrawing = true;
        state.show_band_connectors = true;
        state.show_all_cad_connectors = true;
        if draw {
            match Drawing::new(spec, &points) {
                Ok(d) => state.drawing = Some(d),
                Err(e) => state.notice = Some((false, e.to_string())),
            }
        }
        state.connectors = points;
    }
}

fn nodes(line: &Cable) -> impl Iterator<Item = &String> {
    std::iter::once(&line.start)
        .chain(&line.spacers)
        .chain([&line.end])
}

pub(super) fn reroute(old: &Cable, mut new: Cable) -> Cable {
    new.length_m = old.length_m;
    new.rope = old.rope;
    new
}

impl SimConfigPanel {
    pub(crate) fn editing_route(&self) -> bool {
        self.cable_editor.active()
    }
    pub(crate) fn close_route(&mut self) {
        self.cable_editor = Editor::default();
    }

    pub(in crate::workspaces::robot) fn route_nodes(&self) -> Vec<&str> {
        match &self.cable_editor.draft {
            Some(Draft::Cable(_, line)) => nodes(line)
                .chain(
                    line.pulleys
                        .iter()
                        .flat_map(|p| std::iter::once(&p.entry).chain(&p.exit)),
                )
                .map(String::as_str)
                .collect(),
            Some(Draft::Slide(_, slide)) => vec![&slide.lower, &slide.upper, &slide.carriage],
            None => vec![],
        }
    }
    pub(in crate::workspaces::robot) fn draft_slide(&self) -> Option<&super::LinearSlide> {
        match &self.cable_editor.draft {
            Some(Draft::Slide(_, slide)) => Some(slide),
            _ => None,
        }
    }
    pub(in crate::workspaces::robot) fn draft_string(&self) -> Option<(&str, &Cable)> {
        match &self.cable_editor.draft {
            Some(Draft::Cable(id, line)) => Some((id, line)),
            _ => None,
        }
    }
    pub(crate) fn route_key(&self) -> Option<(&str, bool)> {
        self.cable_editor.draft.as_ref().map(|d| match d {
            Draft::Cable(id, _) => (id.as_str(), false),
            Draft::Slide(id, _) => (id.as_str(), true),
        })
    }
    pub(crate) fn edit_guide(&mut self, id: &str) {
        if let Some(s) = self
            .bundle
            .as_ref()
            .and_then(|b| b.overrides.components.slides.get(id))
        {
            self.cable_editor.draft = Some(Draft::Slide(id.to_owned(), s.clone()));
        }
    }
    pub(crate) fn route_modified(&self) -> bool {
        let Some(bundle) = self.bundle.as_ref() else {
            return false;
        };
        let p = &bundle.overrides.components;
        match &self.cable_editor.draft {
            Some(Draft::Cable(id, c)) => p.cables.get(id) != Some(c),
            Some(Draft::Slide(id, s)) => p.slides.get(id) != Some(s),
            None => false,
        }
    }
    pub(crate) fn edit_string(&mut self, id: &str) {
        if let Some(line) = self
            .bundle
            .as_ref()
            .and_then(|b| b.overrides.components.cables.get(id))
        {
            self.cable_editor.open(id, line);
        }
    }
    pub(in crate::workspaces::robot) fn finish_string(
        &mut self,
        line: Cable,
        redraw: bool,
    ) -> Result<(), HubError> {
        let cables = &self
            .bundle
            .as_ref()
            .ok_or("Load CAD first.")?
            .overrides
            .components
            .cables;
        if redraw {
            let Some(Draft::Cable(_, old)) = &mut self.cable_editor.draft else {
                return Err("Reopen the string to redraw it.".into());
            };
            *old = reroute(old, line);
        } else {
            let id = (1..)
                .map(|i| format!("String {i}"))
                .find(|id| !cables.contains_key(id))
                .unwrap();
            self.cable_editor.open(&id, &line);
        }
        Ok(())
    }
}
