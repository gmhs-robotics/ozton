use ozton_sim_core::{
    components::mechanical::rubber_band::{
        RubberBand, RubberBandModel, RubberBandSpec, TensionSample,
    },
    CadConnector, RobotCadBundle,
};

use super::connector_drivetrain_pos;
use crate::{
    theme::Palette,
    ui::form::units::{ForceUnit, LengthUnit},
    workspaces::robot::{RobotInteraction, RobotSelection},
    Form,
};

pub(super) fn next_id(bands: &std::collections::BTreeMap<String, RubberBand>) -> String {
    (1..)
        .map(|n| format!("Band {n}"))
        .find(|id| !bands.contains_key(id))
        .expect("an unused band ID")
}

const N_TO_LBF: f64 = 0.224_808_943;

#[derive(Default)]
pub(super) struct Editor {
    draft: Option<(String, RubberBand)>,
}

impl Editor {
    pub(super) fn select_band(&mut self, id: &str, bundle: &RobotCadBundle) {
        if let Some(band) = bundle.overrides.components.rubber_bands.get(id) {
            self.draft = Some((id.to_owned(), band.clone()));
        }
    }

    pub(super) fn show(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        palette: Palette,
        interaction: &mut RobotInteraction,
        properties: bool,
    ) -> bool {
        let has_ozton = bundle.has_ozton_connectors();
        let pending_auto = bundle.pending_ozton_band_pairs();
        let anchors = &bundle.constraints.connectors;
        let anchor_positions: std::collections::HashMap<String, [f64; 3]> = anchors
            .iter()
            .map(|c| (c.id.clone(), connector_drivetrain_pos(bundle, c)))
            .collect();
        let bands = &mut bundle.overrides.components.rubber_bands;
        let used_ids: std::collections::HashSet<String> = bands
            .values()
            .flat_map(|b| b.anchors.iter().cloned())
            .collect();
        let mates = super::mate_connectors(anchors);
        let total = mates.clone().count();
        let visible_anchors: Vec<CadConnector> = mates
            .filter(|c| {
                !has_ozton
                    || interaction.show_all_cad_connectors
                    || c.is_ozton_defined()
                    || used_ids.contains(&c.id)
            })
            .cloned()
            .collect();
        let hidden_count = total - visible_anchors.len();
        let mut changed = false;
        let mut run_auto_connect = false;

        ui.panel(|ui| {
            if properties {
                changed = self.show_properties(ui, &visible_anchors, anchors, &anchor_positions, bands, interaction);
                return;
            }
            ui.row(|ui| {
                ui.strong(format!("Rubber bands ({})", bands.len()));
                ui.weak(format!("· {} connectors", visible_anchors.len()));
            });

            if total < 2 {
                ui.weak("Add mate connectors on two bodies in CAD to create a tension band.");
            } else {
                run_auto_connect = pending_auto > 0
                    && ui.primary(format!(
                        "Auto-connect {pending_auto} OZTON_BAND pair{}",
                        if pending_auto == 1 { "" } else { "s" }
                    ));

                if has_ozton && (hidden_count > 0 || interaction.show_all_cad_connectors) {
                    let toggle_label = if interaction.show_all_cad_connectors {
                        "Showing all CAD connectors".to_owned()
                    } else {
                        format!("Show all CAD connectors ({hidden_count} hidden)")
                    };
                    ui.toggle(&mut interaction.show_all_cad_connectors, toggle_label);
                } else if !has_ozton {
                    ui.weak("Tip: name mate connectors OZTON_BAND_<ID> on two bodies to auto-connect on import.");
                }

                if let Some(from_id) = interaction.connecting_from() {
                    let from_name = anchor_label(anchors, from_id);
                    ui.colored_label(
                        palette.accent,
                        format!("Linking from {from_name} — click a mate connector on another body in the 3D viewport."),
                    );
                    if ui.button("Cancel link") {
                        interaction.connectors.clear();
                        interaction.notice = None;
                    }
                } else {
                    ui.toggle(&mut interaction.show_band_connectors, "Pick mate connectors in the viewport");
                    if interaction.show_band_connectors {
                        ui.weak("Shift-click connectors on different bodies, then use the Add menu.");
                    } else {
                        interaction.connectors.clear();
                    }
                }

                if let Some((ok, msg)) = &interaction.notice {
                    ui.colored_label(if *ok { palette.green } else { palette.yellow }, msg);
                }
            }
            if !bands.is_empty() {
                ui.menu("Saved rubber bands", |ui| {
                    for (id, band) in bands.iter() {
                        let model_tag = band
                            .spec
                            .map_or_else(|| "Custom".to_owned(), RubberBandSpec::summary);
                        let rest = anchor_spacing(&anchor_positions, &band.anchors)
                            .map(|d| band.tension_at(d));
                        let tension_str = match rest {
                            _ if band.route.is_some() => "Routed loop".into(),
                            Some(n) if n > 0.01 => format!("{n:.1} N"),
                            Some(_) => "slack".into(),
                            None => "—".into(),
                        };
                        let is_selected = self
                            .draft
                            .as_ref()
                            .is_some_and(|(draft_id, _)| draft_id == id);
                        if ui.action(true, is_selected, format!("{id} · {model_tag} · {tension_str}")) {
                            self.draft = Some((id.clone(), band.clone()));
                            interaction.selection = Some(RobotSelection::RubberBand(id.clone()));
                        }
                    }

                });
            }


            if total >= 2 && ui.button("Add rubber band") {
                let id = next_id(bands);
                let spec = RubberBandSpec::new(RubberBandModel::OfficeDepot64Crepe, 1, 1);
                self.draft = Some((
                    id.clone(),
                    RubberBand::from_spec([String::new(), String::new()], spec),
                ));
                interaction.selection = Some(RobotSelection::RubberBand(id));
            }

        });

        if changed {
            // A removed roller should leave no synthetic mounts behind.
            bundle.constraints.connectors.retain(|point| {
                !ozton_sim_onshape::sprocket::is_measured(point)
                    || bands.values().any(|band| {
                        band.route
                            .as_ref()
                            .is_some_and(|route| route.uses_connector(&point.id))
                    })
            });
        }
        if run_auto_connect {
            let report = bundle.auto_connect_ozton_bands();
            if !report.connected.is_empty() {
                changed = true;
                interaction.notice = Some((
                    true,
                    format!("Auto-connected {}", report.connected.join(", ")),
                ));
            } else if let Some(warn) = report.warnings.first() {
                interaction.notice = Some((false, warn.clone()));
            }
        }

        changed
    }

    fn show_properties(
        &mut self,
        ui: &mut Form,
        visible_anchors: &[CadConnector],
        anchors: &[CadConnector],
        anchor_positions: &std::collections::HashMap<String, [f64; 3]>,
        bands: &mut std::collections::BTreeMap<String, RubberBand>,
        interaction: &mut RobotInteraction,
    ) -> bool {
        let palette = ui.p;
        let mut changed = false;
        let draft = self.draft.as_mut().filter(|(id, _)| {
            matches!(&interaction.selection, Some(RobotSelection::RubberBand(selected)) if selected == id)
        });
        if let Some((id, band)) = draft {
            ui.heading(id.as_str());
            let error = if let Some(route) = &band.route {
                ui.label("Routed loop");
                let mut model = band
                    .spec
                    .map_or(RubberBandModel::OfficeDepot64Crepe, |spec| spec.model);
                let mut edited = false;
                ui.menu(model.label(), |ui| {
                    for option in RubberBandModel::ALL {
                        edited |= ui.choice(&mut model, option, option.label());
                    }
                });
                let error = route
                    .validate_connectors(anchors, model)
                    .err()
                    .map(crate::HubError::from);
                if edited {
                    band.apply_spec(RubberBandSpec::new(model, 1, 1));
                }
                error
            } else {
                let rest_spacing = anchor_spacing(anchor_positions, &band.anchors);
                edit_band(ui, visible_anchors, anchors, band, rest_spacing, palette);
                validate(anchors, band).err()
            };
            if let Some(error) = &error {
                ui.colored_label(palette.yellow, error);
            }
            let mut close = false;
            ui.row(|ui| {
                if ui.enabled_action(error.is_none(), "Apply band") {
                    bands.insert(id.clone(), band.clone());
                    changed = true;
                }
                if ui.button("Close") {
                    close = true;
                }
                if bands.contains_key(id) && ui.destructive("Delete") {
                    bands.remove(id);
                    changed = true;
                    close = true;
                }
            });
            if close {
                self.draft = None;
                interaction.clear_selection();
            }
        }
        changed
    }
}

fn anchor_spacing(
    positions: &std::collections::HashMap<String, [f64; 3]>,
    anchors: &[String; 2],
) -> Option<f64> {
    let a = positions.get(&anchors[0])?;
    let b = positions.get(&anchors[1])?;
    Some(((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt())
}

fn lookup<'a>(anchors: &'a [CadConnector], id: &str) -> Option<&'a CadConnector> {
    anchors.iter().find(|anchor| anchor.id == id)
}

fn anchor_label(anchors: &[CadConnector], id: &str) -> String {
    match lookup(anchors, id) {
        Some(anchor) => match anchor.ozton_tag() {
            Some(tag) => format!(
                "[{}] {} · {}",
                tag.kind.short_label(),
                tag.user_id,
                ozton_sim_onshape::vex_catalog::part_label(&anchor.owner)
            ),
            None => format!(
                "{} · {}",
                anchor.name,
                ozton_sim_onshape::vex_catalog::part_label(&anchor.owner)
            ),
        },
        None if id.is_empty() => "Choose a mate connector".into(),
        None => format!("Missing connector ({id})"),
    }
}

pub(super) fn validate(anchors: &[CadConnector], band: &RubberBand) -> Result<(), crate::HubError> {
    let [Some(a), Some(b)] = band.anchors.each_ref().map(|id| lookup(anchors, id)) else {
        return Err("Choose two imported mate connectors.".into());
    };
    if a.body_id == b.body_id {
        return Err("Choose connectors on two different rigid bodies.".into());
    }
    Ok(band.validate_curve()?)
}

fn edit_band(
    ui: &mut Form,
    visible_anchors: &[CadConnector],
    all_anchors: &[CadConnector],
    band: &mut RubberBand,
    rest_spacing_m: Option<f64>,
    p: Palette,
) {
    // Anchor selection
    for (label, id) in ["Anchor A", "Anchor B"].into_iter().zip(&mut band.anchors) {
        ui.menu(
            format!("{label}: {}", anchor_label(all_anchors, id)),
            |ui| {
                for anchor in visible_anchors {
                    ui.choice(id, anchor.id.clone(), anchor_label(all_anchors, &anchor.id));
                }
            },
        );
    }

    // Catalog model selector grouped cleanly by brand: VEX Robotics vs Office Depot vs Custom
    let current_label = band
        .spec
        .map_or("Custom measured curve", |s| s.model.label());
    let mut chosen_model: Option<RubberBandModel> = band.spec.map(|s| s.model);
    let prev_model = chosen_model;
    ui.section(format!("Band: {current_label}"), false, |ui| {
        ui.weak("VEX Robotics");
        ui.row(|ui| {
            for model in RubberBandModel::VEX_MODELS {
                ui.choice(&mut chosen_model, Some(model), model.short_label());
            }
        });
        ui.weak("Office Depot (Natural Crepe)");
        ui.row(|ui| {
            for model in RubberBandModel::OFFICE_DEPOT_MODELS {
                ui.choice(&mut chosen_model, Some(model), model.short_label());
            }
        });
        ui.choice(&mut chosen_model, None, "Custom measured curve");
    });
    if chosen_model != prev_model {
        match chosen_model {
            Some(model) => {
                let next_spec = if let Some(prev) = band.spec {
                    RubberBandSpec::new(model, prev.effective_count(), prev.effective_wraps())
                } else if let Some(spacing) = rest_spacing_m {
                    RubberBandSpec::default_for_spacing(model, spacing)
                } else {
                    RubberBandSpec::new(model, 1, 1)
                };
                band.apply_spec(next_spec);
            }
            None => {
                band.spec = None;
            }
        }
    }

    // Count + Loop wraps for catalog models
    if let Some(mut spec) = band.spec {
        let entry = spec.model.entry();
        let prev = spec;
        ui.row(|ui| {
            ui.weak("Count");
            ui.number(&mut spec.count, Some(1..=16), "×");
        });
        ui.segmented(|ui| {
            ui.seg(&mut spec.wraps, 1, "1× Single");
            ui.seg(&mut spec.wraps, 2, "2× Doubled");
            ui.seg(&mut spec.wraps, 3, "3× Tripled");
        });
        if spec != prev {
            band.apply_spec(spec);
        }
        let gauge_str = if (entry.thickness_m / 0.0254 - 1.0 / 16.0).abs() < 0.005 {
            "1/16\""
        } else {
            "1/32\""
        };
        ui.weak(format!(
            "{:.3}\" × {:.4}\" × {gauge_str} · {} · slack {:.1} mm ({:.2}\")",
            entry.flat_length_m / 0.0254,
            entry.width_m / 0.0254,
            entry.material,
            spec.slack_spacing_m() * 1000.0,
            spec.slack_spacing_m() / 0.0254,
        ));
    }

    // Live CAD spacing & computed rest force readout
    if let Some(dist_m) = rest_spacing_m {
        let force_n = band.tension_at(dist_m);
        let force_lbf = force_n * N_TO_LBF;
        let (status_col, stretch_note) = if let Some(spec) = band.spec {
            let ratio = dist_m / spec.slack_spacing_m().max(1e-6);
            if ratio <= 1.0 {
                (p.dim, "Slack at rest".to_owned())
            } else if ratio > spec.model.entry().max_working_stretch {
                (
                    p.yellow,
                    format!(
                        "{:.0}% stretch (exceeds {:.0}% working range)",
                        (ratio - 1.0) * 100.0,
                        (spec.model.entry().max_working_stretch - 1.0) * 100.0
                    ),
                )
            } else {
                (
                    p.green,
                    format!("{:.0}% stretch at rest", (ratio - 1.0) * 100.0),
                )
            }
        } else if force_n > 0.0 {
            (p.green, "Taut at rest".to_owned())
        } else {
            (p.dim, "Slack at rest".to_owned())
        };
        ui.row(|ui| {
            ui.monospace(format!(
                "{:.1} mm ({:.2}\") → {:.2} N ({:.2} lbf)",
                dist_m * 1000.0,
                dist_m / 0.0254,
                force_n,
                force_lbf
            ));
        });
        ui.colored_label(status_col, stretch_note);
    }

    // Visual Force vs. Spacing curve plot (with live cursor at current CAD rest spacing)
    if band.tension_curve.len() >= 2 {
        let pts: Vec<[f64; 2]> = band
            .tension_curve
            .iter()
            .map(|s| [s.spacing_m * 1000.0, s.tension_n])
            .collect();
        ui.plot(vec![(pts, p.accent)], rest_spacing_m.map(|d| d * 1000.0));
        if band.spec.is_some() {
            ui.weak("Nominal elastomer curve (mm vs. N) · edit points below to override with scale measurements.");
        }
    }

    // Collapsible exact curve samples table (editing switches to Custom measured curve)
    let curve_open = band.spec.is_none();
    ui.section(
        format!("Force curve points ({})", band.tension_curve.len()),
        curve_open,
        |ui| {
            let mut curve_edited = false;
            let mut remove = None;
            let can_remove = band.tension_curve.len() > 2;
            for (index, sample) in band.tension_curve.iter_mut().enumerate() {
                ui.scope(("band-sample", index), |ui| {
                    ui.row(|ui| {
                        curve_edited |= ui.quantity_unit(
                            "",
                            &mut sample.spacing_m,
                            LengthUnit::Mm,
                            Some(0.0..=2.0),
                        );
                        curve_edited |= ui.quantity_unit(
                            "",
                            &mut sample.tension_n,
                            ForceUnit::N,
                            Some(0.0..=500.0),
                        );
                        if index > 0 && can_remove && ui.button("×") {
                            remove = Some(index);
                        }
                    });
                });
            }
            if let Some(index) = remove {
                band.tension_curve.remove(index);
                curve_edited = true;
            }
            if ui.button("+ Add measurement") {
                let mut last = *band
                    .tension_curve
                    .last()
                    .unwrap_or(&TensionSample::default());
                last.spacing_m += 0.025;
                last.tension_n += 2.0;
                band.tension_curve.push(last);
                curve_edited = true;
            }
            if curve_edited {
                band.spec = None;
            }
        },
    );
}
