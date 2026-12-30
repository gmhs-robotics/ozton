//! Static display batches. This path runs only on a layout change.
use std::collections::BTreeMap;

use super::{Sample, Snapshot};
use crate::{render3d, scene};

const MAX_SCENE: usize = 48 * 1024 * 1024;

impl Snapshot {
    // The field is immutable for a given robot revision and fixture mode.
    // Only collect its draws on a geometry packet, never on the pose path.
    pub(super) fn install(&mut self, sample: &Sample, out: &mut Vec<u8>) -> Option<()> {
        let dynamic = self.layout.instances.len();
        if let Some(field) = &sample.model.field {
            let fixed = render3d::capture_geometry(|| {
                if self.layout.fixtures {
                    field.draw_field_dynamic(&[]);
                    field.draw_moving(None);
                } else {
                    field.draw_field(scene::FieldLayout::Empty);
                }
            });
            for (mesh, local, _) in fixed {
                self.instance(&mesh, 0, local);
            }
        }
        if self.meshes.is_empty() {
            return None;
        }
        self.geometry(out)?;
        self.layout.instances.truncate(dynamic);
        Some(())
    }

    fn geometry(&self, out: &mut Vec<u8>) -> Option<()> {
        let mut batches = BTreeMap::<_, Vec<_>>::new();
        for &(id, pose, local) in &self.layout.instances {
            batches.entry(id).or_default().push((pose, local));
        }
        let mut sorted: Vec<_> = batches.into_iter().collect();
        sorted.sort_by_key(|(id, _)| self.meshes[id].has_transparency);
        out.extend((sorted.len() as u32).to_le_bytes());
        for (id, instances) in sorted {
            let mesh = &self.meshes[&id];
            let size =
                mesh.vertices.len() * 16 + mesh.indices.len() * 4 + instances.len() * 68 + 16;
            if size + out.len() > MAX_SCENE {
                return None;
            }
            for count in [
                mesh.vertices.len(),
                mesh.indices.len(),
                instances.len(),
                usize::from(mesh.has_transparency),
            ] {
                out.extend((count as u32).to_le_bytes());
            }
            out.reserve(size);
            for v in &mesh.vertices {
                for f in v.pos {
                    out.extend(f.to_le_bytes());
                }
                out.extend(v.color.map(|v| (v * 255.).round() as u8));
            }
            for &i in &mesh.indices {
                out.extend(i.to_le_bytes());
            }
            for (pose, local) in instances {
                out.extend(pose.to_le_bytes());
                for f in local.to_cols_array() {
                    out.extend(f.to_le_bytes());
                }
            }
        }
        Some(())
    }
}
