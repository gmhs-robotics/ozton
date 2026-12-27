use std::collections::BTreeMap;

use ozton_sim_core::{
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
}

impl Default for Editor {
    fn default() -> Self {
        Self {
            selected: None,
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
        let options = sprocket_options(anchors);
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

fn sprocket_options(connectors: &[CadConnector]) -> Vec<(String, SprocketGrooves)> {
    let mut groups = BTreeMap::<_, Vec<_>>::new();
    for connector in connectors {
        let name = connector.name.trim().to_ascii_uppercase();
        let Some(((id, teeth), end)) = name
            .strip_prefix("OZTON_SPROCKET_")
            .and_then(|name| name.rsplit_once('_'))
            .and_then(|(name, end)| Some((name.rsplit_once('_')?, end)))
            .and_then(|((id, teeth), end)| Some(((id, teeth.parse::<u16>().ok()?), end)))
        else {
            continue;
        };
        if !id.is_empty() && matches!(end, "A" | "B") {
            groups
                .entry((connector.owner.as_str(), id.to_owned(), teeth))
                .or_default()
                .push((end == "B", &connector.id));
        }
    }
    groups
        .into_iter()
        .filter_map(|((owner, id, teeth), mut grooves)| {
            grooves.sort_unstable();
            let [(false, a), (true, b)] = grooves.as_slice() else {
                return None;
            };
            Some((
                format!("{id} · {teeth} teeth · {owner}"),
                SprocketGrooves {
                    grooves: [(*a).clone(), (*b).clone()],
                    teeth,
                },
            ))
        })
        .collect()
}
