use super::{Branch, Form, Item, SimConfigPanel};

pub(in crate::workspaces::robot) fn properties(
    ui: &mut Form,
    config: &mut SimConfigPanel,
    item: &Item,
) {
    let Some(bundle) = config.bundle() else {
        return;
    };
    let c = &bundle.constraints;
    let xyz = |a: [f64; 3]| {
        format!(
            "{:.1}, {:.1}, {:.1} mm",
            a[0] * 1000.,
            a[1] * 1000.,
            a[2] * 1000.
        )
    };
    match item {
        Item::Feature(Branch::Joints, i) => {
            if let Some(j) = c.joints.get(*i) {
                ui.heading("Revolute mate");
                ui.label(&j.name);
                ui.readout("Parent", &j.parent_body);
                ui.readout("Child", &j.child_body);
                ui.weak("Anchor in assembly coordinates");
                ui.monospace(xyz(j.anchor_onshape_m));
                if let Some([lo, hi]) = j.limits_rad {
                    ui.readout(
                        "Limits",
                        format!("{:.1}° to {:.1}°", lo.to_degrees(), hi.to_degrees()),
                    );
                }
            }
        }
        Item::Feature(Branch::Connectors, i) => {
            if let Some(a) = c.connectors.get(*i) {
                ui.heading("Mate connector");
                ui.label(&a.name);
                ui.weak(&a.owner);
                ui.readout("Body", &a.body_id);
                ui.weak("Position in body coordinates");
                ui.monospace(xyz(a.position_body_m));
            }
        }
        Item::Feature(Branch::Gears, i) => config.gear_properties(ui, *i),
        _ => {}
    }
}
