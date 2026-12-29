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

    #[test]
    #[ignore = "set OZTON_CAD_LAB_BUNDLE to the local robot.ozcad directory"]
    fn match_loader_floaty() {
        let path =
            PathBuf::from(std::env::var_os("OZTON_CAD_LAB_BUNDLE").unwrap()).join("meshes.glb");
        let assembly = Assembly::load_with_materials(&path, &BTreeMap::new(), None).unwrap();
        let part = assembly
            .instances
            .iter()
            .find(|p| p.label == "Match Loader Floaty")
            .unwrap();
        let mesh = assembly.meshes[part.mesh].as_ref().unwrap();
        let sheet = in_frame(mesh.measurement(), part.transform).sheet.unwrap();
        assert!((sheet.thickness_m - THICKNESS_0_070_IN_M).abs() < 1e-8);
        assert!((sheet.area_m2 - 0.02228774).abs() < 1e-6);
        let component = Polycarbonate {
            thickness_m: sheet.thickness_m,
            area_m2: Some(sheet.area_m2),
            ..Default::default()
        };
        // Independent mass from the corresponding CAD bundle's rigid body.
        assert!((component.effective_mass_kg().unwrap() - 0.0475531234).abs() < 1e-6);
    }
}
