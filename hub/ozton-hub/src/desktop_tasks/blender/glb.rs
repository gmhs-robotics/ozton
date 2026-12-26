//! Aligned glTF 2.0 buffers. All accessors here use 32-bit little-endian components.
use std::{collections::HashMap, io::Write};

use glam::Vec3;
use gltf::binary::{Glb, Header};
use serde_json::{json, Value};

#[derive(Default)]
pub(super) struct Document {
    pub nodes: Vec<Value>,
    pub materials: Vec<Value>,
    pub meshes: Vec<Value>,
    pub mesh_ids: HashMap<u64, usize>,
    pub finishes: HashMap<[u32; 6], usize>,
    views: Vec<Value>,
    accessors: Vec<Value>,
    bin: Vec<u8>,
}

impl Document {
    fn accessor(&mut self, offset: usize, count: usize, shape: &str, component: u32) -> usize {
        let index = self.accessors.len();
        self.views.push(json!({
            "buffer": 0, "byteOffset": offset, "byteLength": self.bin.len() - offset,
        }));
        self.accessors.push(json!({
            "bufferView": index, "componentType": component, "count": count, "type": shape,
        }));
        index
    }

    pub fn indices(&mut self, indices: &[u32]) -> usize {
        let offset = self.bin.len();
        for i in indices {
            self.bin.extend_from_slice(&i.to_le_bytes());
        }
        self.accessor(offset, indices.len(), "SCALAR", 5125)
    }

    pub fn floats<const N: usize>(
        &mut self,
        data: impl ExactSizeIterator<Item = [f32; N]>,
    ) -> usize {
        let offset = self.bin.len();
        let count = data.len();
        for row in data {
            for v in row {
                self.bin.extend_from_slice(&v.to_le_bytes());
            }
        }
        let shape = match N {
            1 => "SCALAR",
            3 => "VEC3",
            4 => "VEC4",
            _ => unreachable!(),
        };
        self.accessor(offset, count, shape, 5126)
    }

    pub fn positions(&mut self, values: impl ExactSizeIterator<Item = [f32; 3]>) -> usize {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        let id = self.floats(values.inspect(|&p| {
            min = min.min(Vec3::from_array(p));
            max = max.max(Vec3::from_array(p));
        }));
        self.accessors[id]["min"] = json!(min.to_array());
        self.accessors[id]["max"] = json!(max.to_array());
        id
    }

    pub fn times(&mut self, values: &[f32]) -> usize {
        let id = self.floats(values.iter().map(|&s| [s]));
        self.accessors[id]["min"] = json!([values[0]]);
        self.accessors[id]["max"] = json!([values[values.len() - 1]]);
        id
    }

    pub fn write(
        self,
        roots: Vec<usize>,
        animation: Value,
        output: &mut impl Write,
    ) -> Result<(), String> {
        let json = serde_json::to_vec(&json!({
            "asset": {"version":"2.0", "generator":"Ozton Hub"},
            "scene": 0, "scenes": [{"name":"Ozton route", "nodes": roots}],
            "nodes": self.nodes, "meshes": self.meshes, "materials": self.materials,
            "animations": [animation], "accessors": self.accessors,
            "bufferViews": self.views, "buffers": [{"byteLength": self.bin.len()}],
        }))
        .map_err(|e| e.to_string())?;
        // Header + JSON/BIN chunk headers + padded content.
        let size = 28 + (json.len() as u64).next_multiple_of(4) + self.bin.len() as u64;
        let length = u32::try_from(size).map_err(|_| "Scene exceeds the 4 GiB GLB limit")?;
        Glb {
            header: Header {
                magic: *b"glTF",
                version: 2,
                length,
            },
            json: json.into(),
            bin: Some(self.bin.into()),
        }
        .to_writer(output)
        .map_err(|e| e.to_string())
    }
}
