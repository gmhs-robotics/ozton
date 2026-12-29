use ozton_analysis::project::{CadJoint, CadJointMotion};

use crate::{ui::form::units::LengthUnit, Form};

pub(super) fn edit(ui: &mut Form, joint: &mut CadJoint) -> bool {
    let mut changed = ui.row(|ui| {
        ui.choice(
            &mut joint.motion,
            CadJointMotion::Translation,
            "Translation",
        ) | ui.choice(&mut joint.motion, CadJointMotion::Rotation, "Rotation")
    });
    let mut axis = joint.axis_right_forward_up.map(f64::from);
    if ui.vec3_meters("Axis (X, Y, Z)", &mut axis, ["X", "Y", "Z"], LengthUnit::M) {
        joint.axis_right_forward_up = axis.map(|v| v as f32);
        changed = true;
    }
    if joint.motion == CadJointMotion::Rotation {
        let mut origin = joint.origin_right_forward_up_m.map(f64::from);
        if ui.vec3_meters(
            "Hinge origin (X, Y, Z)",
            &mut origin,
            ["X", "Y", "Z"],
            LengthUnit::In,
        ) {
            joint.origin_right_forward_up_m = origin.map(|v| v as f32);
            changed = true;
        }
    }
    changed |= ui.row(|ui| {
        ui.weak("Rest position");
        ui.number(
            &mut joint.position_at_rest,
            None,
            joint.motion.unit().trim(),
        )
    });
    changed
}
