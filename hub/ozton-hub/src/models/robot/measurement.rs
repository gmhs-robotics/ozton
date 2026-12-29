//! Convert mesh-local measurements into the occurrence's physical frame.
use glam::{DVec3, Mat3, Mat4};
use ozton_simulator::components::polycarbonate::MeshMeasurement;

pub(super) fn in_frame(mut mesh: MeshMeasurement, transform: Mat4) -> MeshMeasurement {
    let linear = Mat3::from_mat4(transform).as_dmat3();
    let scale = linear.determinant().abs();
    mesh.volume_m3 *= scale;
    if scale == 0.0 || !scale.is_finite() {
        mesh.sheet = None;
    } else if let Some(sheet) = &mut mesh.sheet {
        // Transform the two parallel planes. The inverse-transpose normal's
        // length gives the reciprocal change in their perpendicular separation.
        let normal = linear.inverse().transpose() * DVec3::from(sheet.normal);
        sheet.thickness_m /= normal.length();
        sheet.normal = normal.normalize().into();
        sheet.area_m2 = mesh.volume_m3 / sheet.thickness_m;
    }
    mesh
}

#[cfg(test)]
mod tests {
    use std::{collections::BTreeMap, path::PathBuf};

    use ozton_simulator::components::polycarbonate::{Polycarbonate, THICKNESS_0_070_IN_M};

    use super::{super::glb::Assembly, in_frame};

}
