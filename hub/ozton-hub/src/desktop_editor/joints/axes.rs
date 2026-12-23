use ozton_analysis::project::{CadJoint, CadJointMotion};

use crate::Form;

pub(super) fn edit(ui: &mut Form, joint: &mut CadJoint) -> bool {
    let mut changed = ui.row(|ui| {
        ui.choice(
            &mut joint.motion,
            CadJointMotion::Translation,
            "Translation",
        ) | ui.choice(&mut joint.motion, CadJointMotion::Rotation, "Rotation")
    });
    changed |= vector(ui, "Axis", &mut joint.axis_right_forward_up, "");
    if joint.motion == CadJointMotion::Rotation {
        changed |= vector(
            ui,
            "Hinge origin",
            &mut joint.origin_right_forward_up_m,
            " m",
        );
    }
    changed |= ui.row(|ui| {
        ui.label("Position in the imported model");
        ui.number(
            &mut joint.position_at_rest,
            None,
            &format!(" {}", joint.motion.unit()),
        )
    });
    changed
}

fn vector(ui: &mut Form, label: &str, values: &mut [f32; 3], unit: &str) -> bool {
    ui.row(|ui| {
        ui.label(label);
        let mut changed = false;
        for (value, name) in values.iter_mut().zip(["Right", "Forward", "Up"]) {
            ui.weak(name);
            changed |= ui.number(value, None, unit);
        }
        changed
    })
}
