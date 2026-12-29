//! Catalog identity is editable without touching physics, motor wiring or CAD labels.
use ozton_onshape_import::vex_catalog::products::{self, Product};
use ozton_robot_model::{spec::CadPartAssignment, RobotCadBundle};

use crate::{
    workspaces::robot::{object, PickedCadPart},
    Form,
};

#[derive(Default)]
pub(super) struct Picker {
    occurrence: Vec<String>,
    query: String,
    page: usize,
    changing: bool,
}

pub(super) fn store_button(ui: &mut Form, product: &Product) {
    let (label, url) = product.store_link();
    if ui.button(label) {
        ui.cx.open_url(&url);
    }
}

fn assign(bundle: &mut RobotCadBundle, path: &[String], product: Option<&Product>) {
    let ov = &mut bundle.overrides;
    ov.part_assignments.retain(|entry| entry.occurrence != path);
    if let Some(product) = product {
        ov.custom_parts.remove(path);
        ov.part_assignments.push(CadPartAssignment {
            occurrence: path.to_vec(),
            product: product.key.clone(),
        });
    }
}

impl Picker {
    pub(super) fn show(
        &mut self,
        ui: &mut Form,
        bundle: &mut RobotCadBundle,
        part: &PickedCadPart,
    ) -> bool {
        let path = &part.occurrence;
        if self.occurrence != *path {
            *self = Self {
                occurrence: path.clone(),
                ..Self::default()
            };
        }
        let kind = part.kind(Some(bundle));
        let assigned = object::assigned(bundle, path).is_some();
        if let Some(product) = object::product(bundle, path, &part.label, kind) {
            let cleared = ui.panel(|ui| {
                ui.strong(format!("VEX · {}", product.name));
                if !product.skus.is_empty() {
                    ui.weak(product.skus.join(" · "));
                } else if product.is_family() {
                    ui.weak("Product family");
                }
                if let Some(kg) = product.mass_kg {
                    ui.label(format!("{:.1} g each", kg * 1000.));
                }
                ui.row(|ui| {
                    store_button(ui, product);
                    if assigned && ui.button("Change") {
                        self.changing = !self.changing;
                    }
                    assigned && ui.destructive("Clear")
                })
            });
            if cleared {
                assign(bundle, path, None);
                self.changing = false;
                return true;
            }
            if !assigned || !self.changing {
                return false;
            }
        } else if !matches!(kind, "Unidentified" | "Clear sheet" | "Custom CAD part") {
            return false;
        }
        if path.is_empty() {
            ui.weak("This mesh has no CAD occurrence to assign.");
            return false;
        }
        ui.scope(path, |ui| {
            ui.section("Assign VEX part", self.changing, |ui| {
                if ui.text(&mut self.query, "Search by name or SKU") {
                    self.page = 0;
                }
                let matches: Vec<_> = products::all()
                    .iter()
                    .filter(|p| p.matches(&self.query))
                    .collect();
                let range = super::parts::page(ui, &mut self.page, matches.len());
                for product in &matches[range] {
                    let selected = ui.scope(&product.key, |ui| {
                        ui.label(&product.name);
                        ui.row(|ui| {
                            let select = ui.button("Assign");
                            if !product.skus.is_empty() {
                                ui.weak(product.skus.join(" · "));
                            } else {
                                ui.weak("Product family");
                            }
                            select
                        })
                    });
                    if selected {
                        assign(bundle, path, Some(product));
                        self.changing = false;
                        return true;
                    }
                }
                false
            })
            .unwrap_or_default()
        })
    }
}

#[test]
fn assignment_round_trips_by_occurrence_without_changing_physics() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&dir, None).unwrap();
    let original = bundle.compile().unwrap();
    let path = vec!["part/1".to_owned(), "A".to_owned()];
    let sibling = vec!["part".to_owned(), "1/A".to_owned()];
    bundle.overrides.custom_parts.insert(path.clone());
    assign(&mut bundle, &path, products::by_sku("275-1027"));
    assert!(!bundle.overrides.custom_parts.contains(&path));
    assign(&mut bundle, &path, products::by_sku("217-8004"));
    let saved = serde_json::to_string(&bundle.overrides).unwrap();
    bundle.overrides = serde_json::from_str(&saved).unwrap();
    assert_eq!(bundle.overrides.part_assignments.len(), 1);
    assert_eq!(
        object::kind_with_fallback(Some(&bundle), &path, "Unidentified"),
        "VersaHex adapter"
    );
    assert!(object::assigned(&bundle, &sibling).is_none());
    assert_eq!(bundle.compile().unwrap(), original);
    assign(&mut bundle, &path, None);
    assert!(object::assigned(&bundle, &path).is_none());
}
