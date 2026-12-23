use ozton_sim_core::{
    components::mechanical::rubber_band::{RubberBand, TensionSample},
    CadConnector, RobotCadBundle,
};

use crate::{theme::Palette, Form};

#[cfg(test)]
mod tests;

#[derive(Default)]
pub(super) struct Editor {
    draft: Option<(String, RubberBand)>,
}

impl Editor {
    pub(super) fn show(
        &mut self,
        ui: &mut Form,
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
                if ui.button(format!("{id} · {a} ↔ {b}")) {
                    self.draft = Some((id.clone(), band.clone()));
                }
            }
            if ui.enabled_action(anchors.len() >= 2, "Add rubber band") {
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
                ui.row(|ui| {
                    if ui.enabled_action(error.is_none(), "Keep band") {
                        bands.insert(id.clone(), band.clone());
                        changed = true;
                        close = true;
                    }
                    if ui.button("Cancel") {
                        close = true;
                    }
                    if bands.contains_key(id) && ui.button("Remove band") {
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

fn edit_band(ui: &mut Form, anchors: &[CadConnector], band: &mut RubberBand) {
    for (label, id) in ["First anchor", "Second anchor"]
        .into_iter()
        .zip(&mut band.anchors)
    {
        ui.menu(format!("{} · {}", label, anchor_label(anchors, id)), |ui| {
            for anchor in anchors {
                ui.choice(
                    id,
                    anchor.id.clone(),
                    format!("{} · {}", anchor.name, anchor.owner),
                );
            }
        });
    }
    ui.label("Measure the force at each anchor spacing. Start at the spacing where the band begins to pull.");
    ui.table("rubber_band_curve", |ui| {
        ui.strong("Anchor spacing (mm)");
        ui.strong("Pulling force (N)");
        ui.end_row();
        let mut remove = None;
        let can_remove = band.tension_curve.len() > 2;
        for (index, sample) in band.tension_curve.iter_mut().enumerate() {
            let mut spacing_mm = sample.spacing_m * 1000.0;
            if ui.number(&mut spacing_mm, Some(0.0..=f64::INFINITY), "") {
                sample.spacing_m = spacing_mm / 1000.0;
            }
            ui.number(&mut sample.tension_n, Some(0.0..=f64::INFINITY), "");
            if index > 0 && can_remove && ui.button("Remove") {
                remove = Some(index);
            }
            ui.end_row();
        }
        if let Some(index) = remove {
            band.tension_curve.remove(index);
        }
    });
    if ui.button("Add measurement") {
        band.tension_curve
            .push(*band.tension_curve.last().expect("at least two samples"));
    }
    ui.label("Beyond the last measurement, the band holds the last measured force.");
}
