use eframe::egui as eg;
use ozton_sim_core::{
    CadConnector, RobotCadBundle,
    components::mechanical::rubber_band::{RubberBand, TensionSample},
};

use crate::theme::Palette;

#[cfg(test)]
mod tests;

#[derive(Default)]
pub(super) struct Editor {
    draft: Option<(String, RubberBand)>,
}

impl Editor {
    pub(super) fn show(
        &mut self,
        ui: &mut eg::Ui,
        bundle: &mut RobotCadBundle,
        palette: Palette,
    ) -> bool {
        let anchors = &bundle.constraints.connectors;
        let bands = &mut bundle.overrides.components.rubber_bands;
        ui.collapsing("Rubber bands", |ui| {
            let mut changed = false;
            if anchors.is_empty() {
                ui.label(
                    "Add named, part-owned mate connectors in the Onshape assembly and reimport.",
                );
            }
            for (id, band) in bands.iter() {
                let [a, b] = band.anchors.each_ref().map(|id| anchor_label(anchors, id));
                if ui.button(format!("{id} · {a} ↔ {b}")).clicked() {
                    self.draft = Some((id.clone(), band.clone()));
                }
            }
            if ui
                .add_enabled(anchors.len() >= 2, eg::Button::new("Add rubber band"))
                .clicked()
            {
                let id = (1..)
                    .map(|n| format!("Band {n}"))
                    .find(|id| !bands.contains_key(id))
                    .expect("an unused band ID");
                self.draft = Some((
                    id,
                    RubberBand {
                        anchors: [String::new(), String::new()],
                        tension_curve: vec![TensionSample::default(); 2],
                    },
                ));
            }
            if let Some((id, band)) = &mut self.draft {
                ui.separator();
                ui.strong(id.as_str());
                edit_band(ui, anchors, band);
                let error = validate(anchors, band).err();
                if let Some(error) = error {
                    ui.colored_label(palette.yellow, error);
                }
                let mut close = false;
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(error.is_none(), eg::Button::new("Keep band"))
                        .clicked()
                    {
                        bands.insert(id.clone(), band.clone());
                        changed = true;
                        close = true;
                    }
                    if ui.button("Cancel").clicked() {
                        close = true;
                    }
                    if bands.contains_key(id) && ui.button("Remove band").clicked() {
                        bands.remove(id);
                        changed = true;
                        close = true;
                    }
                });
                if close {
                    self.draft = None;
                }
            }
            ui.label("Use Save Overrides, then start a new simulation to apply band changes.");
            changed
        })
        .body_returned
        .unwrap_or_default()
    }
}

fn lookup<'a>(anchors: &'a [CadConnector], id: &str) -> Option<&'a CadConnector> {
    anchors.iter().find(|anchor| anchor.id == id)
}

fn anchor_label(anchors: &[CadConnector], id: &str) -> String {
    match lookup(anchors, id) {
        Some(anchor) => format!("{} · {}", anchor.name, anchor.owner),
        None if id.is_empty() => "Choose a mate connector".into(),
        None => format!("Missing connector ({id})"),
    }
}

fn validate(anchors: &[CadConnector], band: &RubberBand) -> Result<(), &'static str> {
    let [Some(a), Some(b)] = band.anchors.each_ref().map(|id| lookup(anchors, id)) else {
        return Err("Choose two imported mate connectors.");
    };
    if a.body_id == b.body_id {
        return Err("Choose connectors on two different rigid bodies.");
    }
    band.validate_curve()
}

fn edit_band(ui: &mut eg::Ui, anchors: &[CadConnector], band: &mut RubberBand) {
    for (label, id) in ["First anchor", "Second anchor"]
        .into_iter()
        .zip(&mut band.anchors)
    {
        eg::ComboBox::from_label(label)
            .selected_text(anchor_label(anchors, id))
            .show_ui(ui, |ui| {
                for anchor in anchors {
                    ui.selectable_value(
                        id,
                        anchor.id.clone(),
                        format!("{} · {}", anchor.name, anchor.owner),
                    );
                }
            });
    }
    ui.label("Measure the force at each anchor spacing. Start at the spacing where the band begins to pull.");
    eg::Grid::new("rubber_band_curve").show(ui, |ui| {
        ui.strong("Anchor spacing (mm)");
        ui.strong("Pulling force (N)");
        ui.end_row();
        let mut remove = None;
        let can_remove = band.tension_curve.len() > 2;
        for (index, sample) in band.tension_curve.iter_mut().enumerate() {
            let mut spacing_mm = sample.spacing_m * 1000.0;
            if ui
                .add(
                    eg::DragValue::new(&mut spacing_mm)
                        .range(0.0..=f64::INFINITY)
                        .speed(0.5),
                )
                .changed()
            {
                sample.spacing_m = spacing_mm / 1000.0;
            }
            ui.add_enabled(
                index != 0,
                eg::DragValue::new(&mut sample.tension_n)
                    .range(0.0..=f64::INFINITY)
                    .speed(0.1),
            );
            if index > 0 && can_remove && ui.small_button("Remove").clicked() {
                remove = Some(index);
            }
            ui.end_row();
        }
        if let Some(index) = remove {
            band.tension_curve.remove(index);
        }
    });
    if ui.button("Add measurement").clicked() {
        band.tension_curve
            .push(*band.tension_curve.last().expect("at least two samples"));
    }
    ui.label("Beyond the last measurement, the band holds the last measured force.");
}
