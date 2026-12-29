//! Read-only, instanced rest geometry for the mobile viewer. See companion/v1.
use super::RobotModel;

const LIMIT: usize = 32 * 1024 * 1024;

impl RobotModel {
    // GPU mesh IDs are process-unique and each assembly load creates fresh meshes.
    pub(crate) fn mobile_revision(&self) -> u64 {
        self.assembly
            .meshes
            .iter()
            .flatten()
            .next()
            .expect("loaded assembly")
            .gpu
            .data()
            .id
    }

    pub(crate) fn mobile_mesh(&self) -> Option<Vec<u8>> {
        let mut output = b"OZM1".to_vec();
        let mut groups = vec![Vec::new(); self.assembly.meshes.len()];
        for instance in &self.assembly.instances {
            groups[instance.mesh].push(self.root * instance.transform);
        }
        for (index, transforms) in groups.into_iter().enumerate() {
            if transforms.is_empty() {
                continue;
            }
            let source = self.assembly.meshes[index].as_ref()?.gpu.data();
            let mesh = source
                .detail
                .as_ref()
                .and_then(|detail| detail.levels.last())
                .map_or(source, |(_, level)| level);
            let size =
                12 + mesh.vertices.len() * 28 + mesh.indices.len() * 4 + transforms.len() * 64;
            if size > LIMIT - output.len() {
                return None;
            }
            output.reserve(size);
            for count in [mesh.vertices.len(), mesh.indices.len(), transforms.len()] {
                output.extend((count as u32).to_le_bytes());
            }
            for v in &mesh.vertices {
                for value in v.pos.into_iter().chain(v.normal) {
                    output.extend(value.to_le_bytes());
                }
                output.extend(v.color.map(|v| (v.clamp(0., 1.) * 255.).round() as u8));
            }
            for i in &mesh.indices {
                output.extend(i.to_le_bytes());
            }
            for matrix in transforms {
                for value in matrix.to_cols_array() {
                    output.extend(value.to_le_bytes());
                }
            }
        }
        Some(output)
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use ozton_sim_core::RobotCadBundle;

    use super::*;

    #[test]
    fn mobile_drivetrain() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let bundle = RobotCadBundle::load_from_dir(
            &root.join("examples/drivetrain-28002a/cad/robot.ozcad"),
            None,
        )
        .unwrap();
        let robot =
            RobotModel::load_sim(&bundle.compile().unwrap(), &bundle.meshes_path(), None).unwrap();
        let bytes = robot.mobile_mesh().unwrap();
        assert_eq!(&bytes[..4], b"OZM1");
        let mut data = &bytes[4..];
        let mut instances = 0;
        while !data.is_empty() {
            let count = |at| u32::from_le_bytes(data[at..at + 4].try_into().unwrap()) as usize;
            let (vertices, indices, copies) = (count(0), count(4), count(8));
            assert!(vertices > 0 && indices > 0 && indices % 3 == 0 && copies > 0);
            let start = 12 + vertices * 28;
            let end = start + indices * 4;
            assert!((start..end).step_by(4).all(|i| count(i) < vertices));
            instances += copies;
            data = &data[end + copies * 64..];
        }
        assert_eq!(instances, robot.assembly.instances.len());
        if std::env::var_os("OZTON_UPDATE_IOS_DEMO").is_some() {
            std::fs::write(root.join("ios/OztonHub/Drivetrain.ozmesh"), bytes).unwrap();
        }
    }
}
