//! Fast, lossless, GPU-resident robot GLB loader with automatic axis, scale, and floor normalization.
use std::{f32::consts::FRAC_PI_2, path::Path, time::Instant};

use macroquad::prelude::*;
use ozton_analysis::project::{Cad, Config};

use super::gpu::{GpuMesh, GpuVertex};

pub struct RobotModel {
    gpu: GpuMesh,
    pub triangles: usize,
}

struct RawTri {
    pos: [Vec3; 3],
    norm: [Vec3; 3],
    color: Color,
}

impl RobotModel {
    pub fn load(cad: &Cad, cfg: &Config, base_dir: &Path) -> Result<Self, String> {
        Self::load_inner(cad, cfg, base_dir, false)
    }

    pub fn load_sim(cad: &ozton_sim_core::CadModelSpec, base_dir: &Path) -> Result<Self, String> {
        let [x, y, z, w] = cad.rotation_xyzw;
        let sim_rotation = Quat::from_xyzw(x as f32, y as f32, z as f32, w as f32);
        let rotation = Quat::from_rotation_x(-FRAC_PI_2) * sim_rotation;
        Self::load_inner(
            &Cad {
                path: cad.glb_path.clone(),
                metres_per_unit: cad.metres_per_unit,
                translation_right_forward_up_m: cad.translation_m,
                rotation_xyzw: rotation.to_array().map(f64::from),
                joints: Default::default(),
            },
            &Config::default(),
            base_dir,
            true,
        )
    }

    fn load_inner(
        cad: &Cad,
        cfg: &Config,
        base_dir: &Path,
        assembly_frame: bool,
    ) -> Result<Self, String> {
        let started = Instant::now();
        let path = if cad.path.is_relative() {
            base_dir.join(&cad.path)
        } else {
            cad.path.clone()
        };
        let gltf = gltf::Gltf::open(&path).map_err(|e| {
            let msg = e.to_string();
            if msg.contains("bufferView: Missing data") {
                format!(
                    "{}: GLB uses compressed mesh accessors (e.g. KHR_draco_mesh_compression). Re-export without Draco compression or decompress with `gltf-transform copy`.",
                    path.display()
                )
            } else {
                format!("{}: {msg}", path.display())
            }
        })?;
        let bytes = gltf.blob.as_deref().ok_or("Expected embedded GLB buffer")?;
        let scene = gltf
            .default_scene()
            .or_else(|| gltf.scenes().next())
            .ok_or("No glTF scene")?;

        let mut tris = Vec::new();
        for root in scene.nodes() {
            walk_node(root, Mat4::IDENTITY, bytes, &mut tris)?;
        }
        if tris.is_empty() {
            return Err("GLB contains no valid triangle geometry".into());
        }

        // Compute raw AABB.
        let (mut raw_min, mut raw_max) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for tri in &tris {
            for p in tri.pos {
                raw_min = raw_min.min(p);
                raw_max = raw_max.max(p);
            }
        }
        let raw_size = raw_max - raw_min;
        let max_dim = raw_size.x.max(raw_size.y).max(raw_size.z);
        let mut notes = Vec::new();

        // 1. Scale (respect explicit user scale; auto-detect mm/in if left at 1.0 and huge).
        let user_scale = if cad.metres_per_unit.is_finite() && cad.metres_per_unit > 0.0 {
            cad.metres_per_unit as f32
        } else {
            1.0
        };
        let scale = if !assembly_frame && (user_scale - 1.0).abs() < 1e-4 && max_dim > 2.0 {
            if max_dim > 100.0 {
                notes.push("Auto-scaled mm→m (0.001×)".into());
                0.001
            } else if max_dim > 5.0 {
                notes.push("Auto-scaled in→m (0.0254×)".into());
                0.0254
            } else {
                1.0
            }
        } else {
            user_scale
        };

        // 2. Rotation (respect explicit user rotation; otherwise fix Z-up exports to Y-up).
        let q = Quat::from_xyzw(
            cad.rotation_xyzw[0] as f32,
            cad.rotation_xyzw[1] as f32,
            cad.rotation_xyzw[2] as f32,
            cad.rotation_xyzw[3] as f32,
        );
        let user_rot = if q.length_squared() > 1e-6 {
            q.normalize()
        } else {
            Quat::IDENTITY
        };
        let is_z_up_cad = gltf
            .extensions_used()
            .any(|ext| ext.eq_ignore_ascii_case("PTC_onshape_metadata"))
            || gltf.document.as_json().asset.generator.as_deref().is_some_and(|g| {
                let low = g.to_ascii_lowercase();
                low.contains("onshape") || low.contains("solidworks") || low.contains("fusion")
            });
        let z_is_vertical = (raw_size.z < raw_size.x * 0.65 && raw_size.z < raw_size.y * 0.65)
            || (raw_size.z > raw_size.x * 1.05 && raw_size.z > raw_size.y * 1.05);
        let is_identity = user_rot.dot(Quat::IDENTITY).abs() > 0.9999;
        let rot = if !assembly_frame && is_identity && (is_z_up_cad || z_is_vertical) {
            notes.push("Auto-rotated Z-up→Y-up".into());
            Quat::from_rotation_x(-FRAC_PI_2)
        } else {
            user_rot
        };

        // 3. Transform vertices/normals by scale + rotation, then ground on y = 0.
        let sr = Mat4::from_scale_rotation_translation(Vec3::splat(scale), rot, Vec3::ZERO);
        let nrm_mat = Mat3::from_quat(rot);
        let (mut min, mut max) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for tri in &mut tris {
            for p in &mut tri.pos {
                *p = sr.transform_point3(*p);
                min = min.min(*p);
                max = max.max(*p);
            }
            for n in &mut tri.norm {
                *n = (nrm_mat * *n).normalize_or_zero();
            }
        }

        // Ground bottom flush to floor (y = 0) and center horizontally when far from origin.
        let [user_r, user_f, user_u] = cad.translation_right_forward_up_m;
        let user_offset = vec3(user_r as f32, user_u as f32, -user_f as f32);
        let center_xz = (min + max) * 0.5;
        let target_cx = cfg.robot_center_right_m;
        let target_cz = -cfg.robot_center_forward_m;
        let mut auto_offset = Vec3::ZERO;
        if !assembly_frame && min.y.abs() > 0.002 {
            auto_offset.y = -min.y;
            notes.push(format!("Grounded to floor ({:+.1} mm)", auto_offset.y * 1000.0));
        }
        if !assembly_frame
            && ((center_xz.x - target_cx).abs() > 0.05 || (center_xz.z - target_cz).abs() > 0.05)
        {
            auto_offset.x = target_cx - center_xz.x;
            auto_offset.z = target_cz - center_xz.z;
            notes.push("Auto-centered on footprint".into());
        }
        let total_offset = auto_offset + user_offset;

        // 4. Pre-bake lighting and upload 100% of triangles once to immutable GPU VRAM buffers.
        let light = vec3(-0.4, 1.0, 0.6).normalize();
        let triangles = tris.len();
        let mut vertices = Vec::with_capacity(triangles * 3);
        for tri in &tris {
            for i in 0..3 {
                let pos = tri.pos[i] + total_offset;
                let n = tri.norm[i];
                let diffuse = n.dot(light).abs();
                let shade = 0.62 + 0.38 * diffuse;
                let c = tri.color;
                vertices.push(GpuVertex {
                    pos: [pos.x, pos.y, pos.z],
                    color: [c.r * shade, c.g * shade, c.b * shade, c.a],
                });
            }
        }
        let gpu = GpuMesh::from_triangles(&vertices, true)?;

        let elapsed_ms = started.elapsed().as_millis();
        crate::desktop_journal::event(
            "INFO",
            "robot_model",
            format!(
                "loaded {} ({triangles} tris, {} GPU batches) in {elapsed_ms}ms {}",
                path.display(),
                gpu.draw_calls(),
                if notes.is_empty() {
                    String::new()
                } else {
                    format!("· {}", notes.join(", "))
                }
            ),
        );

        Ok(Self { gpu, triangles })
    }

    pub fn draw_calls(&self) -> usize {
        self.gpu.draw_calls()
    }

    /// Draws the GPU-resident robot mesh with zero per-frame CPU vertex copies.
    pub fn draw(&self, world: Mat4) {
        self.gpu.draw(world);
    }
}

fn walk_node(
    node: gltf::Node<'_>,
    parent: Mat4,
    bytes: &[u8],
    out: &mut Vec<RawTri>,
) -> Result<(), String> {
    let local = Mat4::from_cols_array_2d(&node.transform().matrix());
    let transform = parent * local;
    let flip = transform.determinant() < 0.0;
    let nrm_mat = transform.inverse().transpose();

    if let Some(mesh) = node.mesh() {
        for primitive in mesh.primitives() {
            if primitive.mode() != gltf::mesh::Mode::Triangles {
                continue;
            }
            let reader = primitive.reader(|buffer| (buffer.index() == 0).then_some(bytes));
            let Some(pos_iter) = reader.read_positions() else {
                continue;
            };
            let positions: Vec<Vec3> = pos_iter
                .map(|p| transform.transform_point3(Vec3::from_array(p)))
                .collect();
            let normals: Option<Vec<Vec3>> = reader.read_normals().map(|iter| {
                iter.map(|n| nrm_mat.transform_vector3(Vec3::from_array(n)).normalize_or_zero())
                    .collect()
            });
            let indices: Vec<u32> = reader.read_indices().map_or_else(
                || (0..positions.len() as u32).collect(),
                |v| v.into_u32().collect(),
            );
            let [r, g, b, a] = primitive
                .material()
                .pbr_metallic_roughness()
                .base_color_factor();
            let color = Color::new(r, g, b, a);

            for idx in indices.chunks_exact(3) {
                let (i0, i1, i2) = if flip {
                    (idx[0] as usize, idx[2] as usize, idx[1] as usize)
                } else {
                    (idx[0] as usize, idx[1] as usize, idx[2] as usize)
                };
                if i0 >= positions.len() || i1 >= positions.len() || i2 >= positions.len() {
                    continue;
                }
                let p0 = positions[i0];
                let p1 = positions[i1];
                let p2 = positions[i2];
                let face_n = (p1 - p0).cross(p2 - p0);
                // Skip only truly degenerate zero-area triangles (1e-12 drops valid sub-mm CAD bevels).
                if face_n.length_squared() < 1e-20 {
                    continue;
                }
                let fallback_n = face_n.normalize();
                let norm = match &normals {
                    Some(ns) => [
                        ns.get(i0).copied().unwrap_or(fallback_n),
                        ns.get(i1).copied().unwrap_or(fallback_n),
                        ns.get(i2).copied().unwrap_or(fallback_n),
                    ],
                    None => [fallback_n; 3],
                };
                out.push(RawTri {
                    pos: [p0, p1, p2],
                    norm,
                    color,
                });
            }
        }
    }
    for child in node.children() {
        walk_node(child, transform, bytes, out)?;
    }
    Ok(())
}
