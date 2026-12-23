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
    pub(super) fn show(&mut self, ui: &mut Form, bundle: &mut RobotCadBundle) -> bool {
        let anchors = &bundle.constraints.connectors;
        let options = sprocket_options(anchors);
        let nets = &mut bundle.overrides.components.rubber_band_nets;
        let mut changed = false;
        ui.panel(|ui| {
            ui.strong("Sprocket band nets");
            if options.len() < 2 {
                ui.weak("On each sprocket’s outside face, name two part-owned groove connectors OZTON_SPROCKET_<ID>_<TEETH>_A and OZTON_SPROCKET_<ID>_<TEETH>_B.");
            }
            let selection_label = self.selected.clone().unwrap_or_else(|| "New net".into());
            ui.menu(selection_label, |ui| {
                if ui.action(true, self.selected.is_none(), "New net") {
                    *self = Self::default();
                }
                for (id, net) in nets.iter() {
                    if ui.action(true, self.selected.as_ref() == Some(id), id) {
                        self.selected = Some(id.clone());
                        self.draft = net.clone();
                    }
                }
            });
            if options.len() < 2 && self.selected.is_none() {
                return;
            }
            for (index, sprocket) in self.draft.sprockets.iter_mut().enumerate() {
                let label = options
                    .iter()
                    .find(|(_, option)| option == sprocket)
                    .map_or("Choose sprocket", |(label, _)| label.as_str());
                ui.menu(format!("Sprocket {} · {label}", index + 1), |ui| {
                    for (label, option) in &options {
                        ui.choice(sprocket, option.clone(), label);
                    }
                });
            }
            ui.menu(self.draft.model.label(), |ui| {
                for model in RubberBandModel::ALL {
                    ui.choice(&mut self.draft.model, model, model.label());
                }
            });
            ui.row(|ui| {
                ui.label("Evenly spaced loops");
                ui.number(&mut self.draft.count, Some(1..=u16::MAX / 2), "loops");
                ui.weak(format!("{} runs", u32::from(self.draft.count) * 2));
            });
            ui.row(|ui| {
                let mut clearance_mm = self.draft.shaft_clearance_m * 1000.0;
                ui.label("Shaft clearance radius");
                if ui.number(&mut clearance_mm, None, "mm") {
                    self.draft.shaft_clearance_m = clearance_mm * 0.001;
                }
            });

            let result = self.draft.geometry_from_connectors(anchors).and_then(|geometry| {
                if nets.iter().any(|(id, net)| {
                    Some(id) != self.selected.as_ref() && net.sprockets.iter().any(|old| {
                        self.draft.sprockets.iter().any(|new| {
                            old.grooves.iter().any(|groove| new.grooves.contains(groove))
                        })
                    })
                }) {
                    return Err("A selected sprocket already belongs to another net.".into());
                }
                self.draft.validate_installation(&geometry)?;
                Ok(geometry)
            });
            match result {
                Ok(geometry) => {
                    ui.weak(format!("{:.0}% of relaxed loop length", geometry.max_stretch * 100.0));
                    if ui.primary("Apply net") {
                        let id = self.selected.clone().unwrap_or_else(|| {
                            (1..).map(|n| format!("Net {n}"))
                                .find(|id| !nets.contains_key(id))
                                .expect("unused net ID")
                        });
                        nets.insert(id.clone(), self.draft.clone());
                        self.selected = Some(id);
                        changed = true;
                    }
                }
                Err(error) if self.draft.sprockets.iter().all(|s| s.teeth > 0) => {
                    ui.colored_label(ui.p.yellow, error);
                }
                Err(_) => {}
            }
            if let Some(id) = self.selected.as_ref().filter(|_| ui.button("Remove net")) {
                changed |= nets.remove(id).is_some();
                *self = Self::default();
            }
        });
        changed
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
