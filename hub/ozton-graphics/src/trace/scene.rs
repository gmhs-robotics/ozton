use std::{
    collections::{HashMap, HashSet},
    hash::{DefaultHasher, Hash, Hasher},
};

use wgpu::{util::DeviceExt, *};

use super::geometry::{Face, Instance};

struct Mesh {
    blas: Blas,
    offset: Option<u32>,
}

#[derive(Default)]
pub(super) struct Scene {
    meshes: HashMap<u64, Mesh>,
    attributes: Option<Buffer>,
    used: u64,
    pub objects: Option<Objects>,
}

pub(super) struct Objects {
    pub revision: u64,
    pub tlas: Tlas,
    pub instances: Buffer,
}

impl Scene {
    pub fn prepare(
        &mut self,
        device: &Device,
        queue: &Queue,
        encoder: &mut CommandEncoder,
        draws: &[Instance<'_>],
    ) -> Result<(&Objects, &Buffer), &'static str> {
        let mut hash = DefaultHasher::new();
        for draw in draws {
            draw.id.hash(&mut hash);
            hash.write(bytemuck::bytes_of(&draw.transform.to_cols_array()));
            hash.write(bytemuck::bytes_of(&draw.tint.unwrap_or_default()));
        }
        let revision = hash.finish();
        if self
            .objects
            .as_ref()
            .is_none_or(|scene| scene.revision != revision)
        {
            self.objects = Some(self.build(device, queue, encoder, draws, revision)?);
        }
        self.objects
            .as_ref()
            .zip(self.attributes.as_ref())
            .ok_or("Missing path scene")
    }

    fn build(
        &mut self,
        device: &Device,
        queue: &Queue,
        encoder: &mut CommandEncoder,
        draws: &[Instance<'_>],
        revision: u64,
    ) -> Result<Objects, &'static str> {
        let limits = device.limits();
        if draws.len() as u64 > u64::from(limits.max_tlas_instance_count)
            || draws.len() as u64 * 8 > limits.max_storage_buffer_binding_size
        {
            return Err("Too many instances for path tracing");
        }
        let mut live = HashSet::new();
        let mut total = 0;
        let mut added = 0;
        for draw in draws {
            if !draw.transform.is_finite() || draw.transform.determinant() == 0. {
                return Err("Invalid path instance transform");
            }
            if live.insert(draw.id) {
                let bytes = (draw.indices.len() / 3 * size_of::<Face>()) as u64;
                total += bytes;
                if !self.meshes.contains_key(&draw.id) {
                    draw.validate(&limits)?;
                    added += bytes;
                }
            }
        }
        let max = limits
            .max_storage_buffer_binding_size
            .min(limits.max_buffer_size);
        if total > max {
            return Err("Scene exceeds the path tracing geometry budget");
        }
        self.meshes.retain(|id, _| live.contains(id));
        // LOD changes and deforming meshes append to the arena. Only compact
        // when full, without rebuilding any unchanged acceleration structures.
        if self
            .attributes
            .as_ref()
            .is_none_or(|b| self.used + added > b.size())
        {
            self.attributes = Some(device.create_buffer(&BufferDescriptor {
                label: Some("Path faces"),
                size: (total * 2).next_power_of_two().min(max),
                usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
            self.used = 0;
            for mesh in self.meshes.values_mut() {
                mesh.offset = None;
            }
        }
        let attributes = self.attributes.as_ref().ok_or("Missing path attributes")?;
        let mut tlas = device.create_tlas(&CreateTlasDescriptor {
            label: Some("Path instances"),
            max_instances: draws.len() as u32,
            flags: AccelerationStructureFlags::PREFER_FAST_BUILD,
            update_mode: AccelerationStructureUpdateMode::Build,
        });
        let mut objects = Vec::with_capacity(draws.len());
        for (i, draw) in draws.iter().enumerate() {
            let mesh = self.meshes.entry(draw.id).or_insert_with(|| Mesh {
                blas: draw.build(device, encoder),
                offset: None,
            });
            let offset = *mesh.offset.get_or_insert_with(|| {
                let faces = draw.faces();
                let bytes = bytemuck::cast_slice(&faces);
                queue.write_buffer(attributes, self.used, bytes);
                let offset = self.used / size_of::<Face>() as u64;
                self.used += bytes.len() as u64;
                offset as u32
            });
            let transform = draw.transform.transpose().to_cols_array();
            tlas[i] = Some(TlasInstance::from_blas_transformed(
                &mesh.blas,
                std::array::from_fn(|j| transform[j]),
            ));
            let tint = draw
                .tint
                .unwrap_or_default()
                .map(|v| (v * 255.).round() as u8);
            objects.push([offset, u32::from_le_bytes(tint)]);
        }
        encoder.build_acceleration_structures([], [&tlas]);
        let instances = device.create_buffer_init(&util::BufferInitDescriptor {
            label: Some("Path materials"),
            contents: bytemuck::cast_slice(&objects),
            usage: BufferUsages::STORAGE,
        });
        Ok(Objects {
            revision,
            tlas,
            instances,
        })
    }
}
