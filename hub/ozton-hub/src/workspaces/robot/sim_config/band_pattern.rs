use ozton_onshape_import::sprocket::named_pairs;
use ozton_robot_model::{
    components::mechanical::rubber_band::{
        net::{RubberBandNet, SprocketGrooves},
        RubberBandModel,
    },
    CadConnector, RobotCadBundle,
};

use crate::Form;

pub(super) struct Editor {
    selected: Option<String>,
    draft: RubberBandNet,
    measured: Vec<CadConnector>,
}

impl Default for Editor {
    fn default() -> Self {
        Self {
            selected: None,
            measured: Vec::new(),
            draft: RubberBandNet {
                sprockets: Default::default(),
                model: RubberBandModel::OfficeDepot64Crepe,
                count: 1,
                shaft_clearance_m: 0.005,
            },
        }
    }
}

impl Editor {
    pub(super) fn roller(sprockets: [SprocketGrooves; 2], measured: Vec<CadConnector>) -> Self {
        let mut editor = Self::default();
        editor.draft.sprockets = sprockets;
        editor.measured = measured;
        editor
    }

    pub(super) fn show_roller(&mut self, ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
        ui.heading("Rubber-band roller");
        for (index, guide) in self.draft.sprockets.iter().enumerate() {
            ui.label(format!("End {} · {} teeth", index + 1, guide.teeth));
        }
        let mut anchors = bundle.constraints.connectors.clone();
        anchors.extend_from_slice(&self.measured);
        if !self.install(ui, &anchors, &mut bundle.overrides.components) {
            return false;
        }
        bundle.constraints.connectors.append(&mut self.measured);
        true
    }

    pub(super) fn show_legacy(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        id: &str,
    ) -> bool {
        let Some(net) = bundle.overrides.components.rubber_band_nets.get(id) else {
            return false;
        };
        if self.selected.as_deref() != Some(id) {
            self.selected = Some(id.to_owned());
            self.draft = net.clone();
        }
        self.show_pattern(ui, bundle, false)
    }

    pub(super) fn show(&mut self, ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
        self.show_pattern(ui, bundle, true)
    }

    fn show_pattern(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        choose_pattern: bool,
    ) -> bool {
        let anchors = &bundle.constraints.connectors;
        let options = named_pairs(anchors);
        let profiles = &mut bundle.overrides.components;
        if choose_pattern && !profiles.rubber_band_nets.is_empty() {
            ui.menu(
                self.selected
                    .clone()
                    .unwrap_or_else(|| "New pattern".into()),
                |ui| {
                    if ui.button("New pattern") {
                        *self = Self::default();
                    }
                    for (id, net) in &profiles.rubber_band_nets {
                        if ui.button(format!("Convert {id}")) {
                            self.selected = Some(id.clone());
                            self.draft = net.clone();
                        }
                    }
                },
            );
        }
        if options.len() < 2 {
            ui.weak("Add two opposite groove connectors to each part in CAD. Name them OZTON_SPROCKET_<ID>_<TEETH>_A and OZTON_SPROCKET_<ID>_<TEETH>_B.");
        }
        for (index, guide) in self.draft.sprockets.iter_mut().enumerate() {
            let label = options
                .iter()
                .find(|(_, option)| option == guide)
                .map_or("Choose groove pair", |(label, _)| label.as_str());
            ui.menu(format!("End {} · {label}", index + 1), |ui| {
                for (label, option) in &options {
                    ui.choice(guide, option.clone(), label);
                }
            });
        }
        self.install(ui, anchors, profiles)
    }

    fn install(
        &mut self,
        ui: &mut Form,
        anchors: &[CadConnector],
        profiles: &mut ozton_robot_model::components::ComponentProfiles,
    ) -> bool {
        ui.menu(self.draft.model.label(), |ui| {
            for model in RubberBandModel::ALL {
                ui.choice(&mut self.draft.model, model, model.label());
            }
        });
        ui.row(|ui| {
            ui.label("Loops");
            ui.number(&mut self.draft.count, Some(1..=u16::MAX / 2), "");
        });
        ui.row(|ui| {
            let mut clearance_mm = self.draft.shaft_clearance_m * 1000.0;
            ui.label("Shaft clearance");
            if ui.number(&mut clearance_mm, None, "mm") {
                self.draft.shaft_clearance_m = clearance_mm * 0.001;
            }
        });
        if self.draft.sprockets.iter().any(|guide| guide.teeth == 0) {
            return false;
        }
        let bands = match self.draft.generate_bands(anchors) {
            Ok(bands) => bands,
            Err(error) => {
                ui.colored_label(ui.p.yellow, error);
                return false;
            }
        };
        let conflict = bands.iter().any(|candidate| {
            profiles.rubber_bands.values().any(|existing| {
                existing
                    .route
                    .as_ref()
                    .zip(candidate.route.as_ref())
                    .is_some_and(|(existing, candidate)| existing.overlaps(candidate))
            })
        }) || profiles.rubber_band_nets.iter().any(|(id, net)| {
            Some(id) != self.selected.as_ref()
                && net.sprockets.iter().any(|old| {
                    self.draft.sprockets.iter().any(|new| {
                        old.grooves
                            .iter()
                            .any(|groove| new.grooves.contains(groove))
                    })
                })
        });
        if conflict {
            ui.colored_label(
                ui.p.yellow,
                "Generated loops overlap existing rubber bands.",
            );
        }
        let action = if self.selected.is_some() {
            "Convert to rubber bands"
        } else {
            "Add rubber bands"
        };
        if !ui.enabled_action(!conflict, action) {
            return false;
        }
        if let Some(id) = self.selected.take() {
            profiles.rubber_band_nets.remove(&id);
        }
        for band in bands {
            let id = super::rubber_bands::next_id(&profiles.rubber_bands);
            profiles.rubber_bands.insert(id, band);
        }
        true
    }
}
