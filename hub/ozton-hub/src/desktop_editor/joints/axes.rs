use eframe::egui as eg;
use ozton_analysis::project::{CadJoint, CadJointMotion};

pub(super) fn edit(ui: &mut eg::Ui, joint: &mut CadJoint) -> bool {
    let mut changed = ui
        .horizontal(|ui| {
            ui.selectable_value(
                &mut joint.motion,
                CadJointMotion::Translation,
                "Translation",
            )
            .changed()
                | ui.selectable_value(&mut joint.motion, CadJointMotion::Rotation, "Rotation")
                    .changed()
        })
        .inner;
    changed |= vector(ui, "Axis", &mut joint.axis_right_forward_up, "");
    if joint.motion == CadJointMotion::Rotation {
        changed |= vector(
            ui,
            "Hinge origin",
            &mut joint.origin_right_forward_up_m,
            " m",
        );
    }
    changed |= ui
        .horizontal(|ui| {
            ui.label("Position in the imported model");
            ui.add(
                eg::DragValue::new(&mut joint.position_at_rest)
                    .speed(0.01)
                    .suffix(format!(" {}", joint.motion.unit())),
            )
            .changed()
        })
        .inner;
    changed
}

fn vector(ui: &mut eg::Ui, label: &str, values: &mut [f32; 3], unit: &str) -> bool {
    ui.horizontal(|ui| {
        ui.label(label);
        let mut changed = false;
        for (value, name) in values.iter_mut().zip(["Right", "Forward", "Up"]) {
            changed |= ui
                .add(
                    eg::DragValue::new(value)
                        .speed(0.01)
                        .prefix(format!("{name} "))
                        .suffix(unit),
                )
                .changed();
        }
        changed
    })
    .inner
}
