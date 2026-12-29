//! WebGPU-backed 3D scene recording and viewport painting for Ozton Hub.
pub(crate) mod lod;
mod picking;
mod presentation;
mod stats;
mod textures;
mod wgpu_pass;

use std::{
    cell::RefCell,
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, RwLock,
    },
};

mod worker;
pub use glam::{vec2, vec3, vec4, Mat4, Quat, Vec2, Vec3};
pub(crate) use worker::{Remote, Scenes, Viewport};

use crate::models::gpu::{GpuMeshData, GpuVertex};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Color {
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
}

impl Color {
    pub const fn new(r: f32, g: f32, b: f32, a: f32) -> Self {
        Self { r, g, b, a }
    }

    pub fn to_rgba8(self) -> [u8; 4] {
        [
            (self.r.clamp(0.0, 1.0) * 255.0).round() as u8,
            (self.g.clamp(0.0, 1.0) * 255.0).round() as u8,
            (self.b.clamp(0.0, 1.0) * 255.0).round() as u8,
            (self.a.clamp(0.0, 1.0) * 255.0).round() as u8,
        ]
    }

    pub fn to_f32_array(self) -> [f32; 4] {
        [self.r, self.g, self.b, self.a]
    }
}

pub const WHITE: Color = Color::new(1.0, 1.0, 1.0, 1.0);
pub const YELLOW: Color = Color::new(0.99, 0.98, 0.0, 1.0);
pub const BROWN: Color = Color::new(0.50, 0.42, 0.31, 1.0);

#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    pub position: Vec3,
    pub normal: [f32; 3],
    pub uv: Vec2,
    pub color: [u8; 4],
    pub material: [f32; 4],
}

impl Vertex {
    pub(crate) fn finished(
        position: Vec3,
        normal: Vec3,
        finish: ozton_scene::materials::Finish,
        axis: usize,
    ) -> Self {
        let [r, g, b, a] = finish.srgb();
        let mut vertex = Self::new2(position, Vec2::ZERO, Color::new(r, g, b, a));
        if !finish.unlit {
            vertex.normal = normal.to_array();
        }
        vertex.material = surface_params(finish, axis);
        vertex
    }

    pub fn new2(position: Vec3, uv: Vec2, color: Color) -> Self {
        Self {
            position,
            normal: [0.0, 0.0, 0.0],
            uv,
            color: color.to_rgba8(),
            material: [0.0, 1.0, 0., 1.],
        }
    }
}

static NEXT_TEXTURE_ID: AtomicU64 = AtomicU64::new(1);

#[derive(Clone)]
pub struct Texture2D {
    pub(crate) inner: Arc<TextureData>,
}

pub(crate) struct TextureData {
    pub id: u64,
    pub version: AtomicU64,
    pub state: RwLock<(u32, u32, Vec<u8>)>,
}

impl Texture2D {
    pub fn from_rgba8(width: u16, height: u16, bytes: &[u8]) -> Self {
        Self {
            inner: Arc::new(TextureData {
                id: NEXT_TEXTURE_ID.fetch_add(1, Ordering::Relaxed),
                version: AtomicU64::new(1),
                state: RwLock::new((u32::from(width), u32::from(height), bytes.to_vec())),
            }),
        }
    }

    pub fn update_from_bytes(&self, width: u32, height: u32, bytes: &[u8]) {
        if let Ok(mut guard) = self.inner.state.write() {
            guard.0 = width;
            guard.1 = height;
            guard.2.clear();
            guard.2.extend_from_slice(bytes);
            self.inner.version.fetch_add(1, Ordering::Release);
        }
    }
}

#[derive(Clone)]
pub struct Mesh {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u16>,
    pub texture: Option<Texture2D>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Projection {
    #[default]
    Perspective,
    Orthographics,
}

#[derive(Clone, Copy, Debug)]
pub struct Camera3D {
    pub lens_shift: Vec2,
    pub position: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub projection: Projection,
    pub fovy: f32,
    pub z_near: f32,
    pub z_far: f32,
    pub aspect: Option<f32>,
}

impl Default for Camera3D {
    fn default() -> Self {
        Self {
            lens_shift: Vec2::ZERO,
            position: vec3(0.0, 2.0, 4.0),
            target: Vec3::ZERO,
            up: Vec3::Y,
            projection: Projection::Perspective,
            fovy: 45.0_f32.to_radians(),
            z_near: 0.08,
            z_far: 35.0,
            aspect: None,
        }
    }
}

pub trait Camera {
    fn matrix(&self) -> Mat4;
    fn eye(&self) -> Vec3;
    fn orbit_target(&self) -> Option<Vec3> {
        None
    }
}

impl Camera for Camera3D {
    fn matrix(&self) -> Mat4 {
        let aspect = self.aspect.unwrap_or(16.0 / 9.0).max(1e-3);
        let view = Mat4::look_at_rh(self.position, self.target, self.up);
        let proj = match self.projection {
            Projection::Perspective => {
                Mat4::perspective_rh_gl(self.fovy, aspect, self.z_near, self.z_far)
            }
            Projection::Orthographics => {
                let top = self.fovy * 0.5;
                let right = top * aspect;
                Mat4::orthographic_rh_gl(-right, right, -top, top, self.z_near, self.z_far)
            }
        };
        Mat4::from_translation(self.lens_shift.extend(0.)) * proj * view
    }

    fn eye(&self) -> Vec3 {
        self.position
    }

    fn orbit_target(&self) -> Option<Vec3> {
        Some(self.target)
    }
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct TexturedVertex {
    pub pos: [f32; 3],
    pub uv: [f32; 2],
    pub color: [f32; 4],
}

pub(crate) struct TexturedDraw {
    pub texture: Texture2D,
    pub vertices: Vec<TexturedVertex>,
    pub indices: Vec<u16>,
}

pub(super) type MeshDraw = (Arc<GpuMeshData>, Mat4, Option<Color>);

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct LineSegment {
    pub a: [f32; 3],
    pub width_px: f32,
    pub b: [f32; 3],
    pub feather_px: f32,
    pub color_a: [f32; 4],
    pub color_b: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct GridSpec {
    pub half_extent_m: f32,
    pub minor_step_m: f32,
    pub major_step_m: f32,
    pub height_m: f32,
}

pub(crate) struct ScenePass {
    pub view_proj: Mat4,
    pub camera_pos: Vec3,
    pub orbit_target: Option<Vec3>,
    pub effects: Effects,
    pub static_draws: Vec<MeshDraw>,
    pub triangles: Vec<GpuVertex>,
    pub overlay_tris: Vec<GpuVertex>,
    pub grid: Option<GridSpec>,
    pub underlay_lines: Vec<LineSegment>,
    pub lines: Vec<LineSegment>,
    pub textured: Vec<TexturedDraw>,
}

impl ScenePass {
    fn new(view_proj: Mat4, camera_pos: Vec3, effects: Effects) -> Self {
        Self {
            view_proj,
            camera_pos,
            orbit_target: None,
            effects,
            static_draws: Vec::new(),
            triangles: Vec::new(),
            overlay_tris: Vec::new(),
            grid: None,
            underlay_lines: Vec::new(),
            lines: Vec::new(),
            textured: Vec::new(),
        }
    }
}

thread_local! {
    static ACTIVE_PASS: RefCell<Option<ScenePass>> = const { RefCell::new(None) };
}

mod rig;
mod settings;
pub use settings::Effects;
pub(crate) use settings::{Graphics, World};

/// Bits 0..3 select a texture layer, 3..5 the grain axis. Carry the catalog
/// slot above them without growing every GPU vertex. Slot zero means raw CAD.
pub fn surface_params(f: ozton_scene::materials::Finish, axis: usize) -> [f32; 4] {
    [
        f.metal,
        f.rough,
        (f.surface as usize + 8 * axis + 32 * (usize::from(f.index()) + 1)) as f32,
        f.surface.repeat_m().recip(),
    ]
}

pub fn set_camera(camera: &dyn Camera, effects: Effects) {
    record_camera(camera, effects, camera.orbit_target());
}

pub(crate) fn record_camera(camera: &dyn Camera, effects: Effects, orbit_target: Option<Vec3>) {
    let vp = camera.matrix();
    let eye = camera.eye();
    ACTIVE_PASS.with(|cell| {
        let mut pass = ScenePass::new(vp, eye, effects);
        pass.orbit_target = orbit_target;
        *cell.borrow_mut() = Some(pass);
    });
}

pub(crate) fn take_scene_pass() -> Option<ScenePass> {
    ACTIVE_PASS.with(|cell| cell.borrow_mut().take())
}

/// Collect full resolution mesh instances before camera culling or LOD.
pub(crate) fn capture_geometry(draw: impl FnOnce()) -> Vec<MeshDraw> {
    let pass = ScenePass::new(Mat4::IDENTITY, Vec3::ZERO, Effects::default());
    let previous = ACTIVE_PASS.replace(Some(pass));
    draw();
    let Some(mut pass) = ACTIVE_PASS.replace(previous) else {
        return Vec::new();
    };
    if !pass.triangles.is_empty() {
        let indices = (0..pass.triangles.len() as u32).collect();
        let mesh = crate::models::gpu::GpuMesh::from_indexed(pass.triangles, indices);
        pass.static_draws
            .push((mesh.into_data(), Mat4::IDENTITY, None));
    }
    pass.static_draws
}

pub(crate) fn record_triangles(vertices: impl Iterator<Item = GpuVertex>) {
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.triangles.extend(vertices);
        }
    });
}

pub(crate) fn record_gpu_mesh(data: &Arc<GpuMeshData>, world: Mat4, tint: Option<Color>) {
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.static_draws.push((Arc::clone(data), world, tint));
        }
    });
}

pub fn draw_line_styled(start: Vec3, end: Vec3, width_px: f32, color_a: Color, color_b: Color) {
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.lines.push(LineSegment {
                a: start.to_array(),
                width_px,
                b: end.to_array(),
                feather_px: 0.0,
                color_a: color_a.to_f32_array(),
                color_b: color_b.to_f32_array(),
            });
        }
    });
}

pub fn draw_underlay_line(start: Vec3, end: Vec3, width_px: f32, color_a: Color, color_b: Color) {
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.underlay_lines.push(LineSegment {
                a: start.to_array(),
                width_px,
                b: end.to_array(),
                feather_px: 0.85,
                color_a: color_a.to_f32_array(),
                color_b: color_b.to_f32_array(),
            });
        }
    });
}

pub fn draw_overlay_tri(a: Vec3, b: Vec3, c: Vec3, color: Color) {
    draw_overlay_tri_colored(a, b, c, color, color, color);
}

pub fn draw_overlay_tri_colored(a: Vec3, b: Vec3, c: Vec3, ca: Color, cb: Color, cc: Color) {
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.overlay_tris
                .push(GpuVertex::unlit(a.to_array(), ca.to_f32_array()));
            pass.overlay_tris
                .push(GpuVertex::unlit(b.to_array(), cb.to_f32_array()));
            pass.overlay_tris
                .push(GpuVertex::unlit(c.to_array(), cc.to_f32_array()));
        }
    });
}

pub fn draw_floor_grid(half_extent_m: f32, minor_step_m: f32, major_step_m: f32, height_m: f32) {
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.grid = Some(GridSpec {
                half_extent_m,
                minor_step_m,
                major_step_m,
                height_m,
            });
        }
    });
}

pub fn draw_mesh(mesh: &Mesh) {
    ACTIVE_PASS.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let Some(pass) = borrow.as_mut() else {
            return;
        };
        if let Some(texture) = &mesh.texture {
            let vertices = mesh
                .vertices
                .iter()
                .map(|v| TexturedVertex {
                    pos: v.position.to_array(),
                    uv: v.uv.to_array(),
                    color: [
                        f32::from(v.color[0]) / 255.0,
                        f32::from(v.color[1]) / 255.0,
                        f32::from(v.color[2]) / 255.0,
                        f32::from(v.color[3]) / 255.0,
                    ],
                })
                .collect();
            pass.textured.push(TexturedDraw {
                texture: texture.clone(),
                vertices,
                indices: mesh.indices.clone(),
            });
            return;
        }
        pass.triangles.reserve(mesh.indices.len());
        for &idx in &mesh.indices {
            if let Some(v) = mesh.vertices.get(usize::from(idx)) {
                pass.triangles.push(GpuVertex {
                    pos: v.position.to_array(),
                    normal: v.normal,
                    color: [
                        f32::from(v.color[0]) / 255.0,
                        f32::from(v.color[1]) / 255.0,
                        f32::from(v.color[2]) / 255.0,
                        f32::from(v.color[3]) / 255.0,
                    ],
                    material: v.material,
                });
            }
        }
    });
}

pub fn draw_cube(position: Vec3, size: Vec3, _texture: Option<&Texture2D>, color: Color) {
    draw_box(Mat4::from_translation(position), size, color);
}

pub fn draw_box(transform: Mat4, size: Vec3, color: Color) {
    draw_lit_box(transform, size, color, 0.12, 0.45);
}

pub fn draw_lit_box(transform: Mat4, size: Vec3, color: Color, metallic: f32, roughness: f32) {
    let h = size * 0.5;
    let c = color.to_f32_array();
    let corners = [
        vec3(-h.x, -h.y, -h.z),
        vec3(h.x, -h.y, -h.z),
        vec3(h.x, h.y, -h.z),
        vec3(-h.x, h.y, -h.z),
        vec3(-h.x, -h.y, h.z),
        vec3(h.x, -h.y, h.z),
        vec3(h.x, h.y, h.z),
        vec3(-h.x, h.y, h.z),
    ]
    .map(|p| transform.transform_point3(p));
    const FACES: [([usize; 6], [f32; 3]); 6] = [
        ([4, 5, 6, 4, 6, 7], [0.0, 0.0, 1.0]),
        ([1, 0, 3, 1, 3, 2], [0.0, 0.0, -1.0]),
        ([3, 7, 6, 3, 6, 2], [0.0, 1.0, 0.0]),
        ([0, 1, 5, 0, 5, 4], [0.0, -1.0, 0.0]),
        ([5, 1, 2, 5, 2, 6], [1.0, 0.0, 0.0]),
        ([0, 4, 7, 0, 7, 3], [-1.0, 0.0, 0.0]),
    ];
    ACTIVE_PASS.with(|cell| {
        if let Some(pass) = cell.borrow_mut().as_mut() {
            pass.triangles.reserve(36);
            for (face, normal) in FACES {
                let normal = transform
                    .transform_vector3(Vec3::from_array(normal))
                    .normalize();
                for idx in face {
                    pass.triangles.push(GpuVertex::lit(
                        corners[idx].to_array(),
                        normal.to_array(),
                        c,
                        metallic,
                        roughness,
                    ));
                }
            }
        }
    });
}

pub(crate) fn draw_robot_grid() {
    draw_floor_grid(0.95, 0.10, 0.50, -0.0005);
}
