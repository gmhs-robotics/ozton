//! WebGPU-backed 3D scene recording and viewport painting for Ozton Hub.
pub(crate) mod lod {
    //! Project the simplifier's object-space error into each viewport independently.
    use super::{Mat4, ScenePass};
    use crate::models::gpu::Detail;

    fn pixels_per_unit(detail: &Detail, clip: Mat4, size: emath::Vec2) -> Option<f32> {
        let c = detail.center.extend(1.);
        let radius = |plane: glam::Vec4| plane.truncate().abs().dot(detail.half);
        let w = clip.row(3);
        // Reject only when the entire transformed box lies outside one clip plane.
        let mut scale = 0f32;
        for (i, span) in [size.x, size.y, 0.].into_iter().enumerate() {
            let axis = clip.row(i);
            for plane in [w + axis, w - axis] {
                if plane.dot(c) < -radius(plane) {
                    return None;
                }
                scale = scale.max(plane.truncate().length_squared() * span * span);
            }
        }
        // At the nearest point in the box, bound the perspective divide using
        // |NDC| <= 1. This also handles orthographic and off-centre phone optics.
        let near = w.dot(c) - radius(w);
        Some(if near > 0. {
            0.5 * scale.sqrt() / near
        } else {
            f32::INFINITY
        })
    }

    pub(crate) fn select(pass: &mut ScenePass, size: emath::Vec2) {
        const MAX_ERROR_PX: f32 = 0.65;
        pass.static_draws.retain_mut(|(mesh, world, _)| {
            let Some(detail) = mesh.detail.as_ref() else {
                return true;
            };
            let Some(scale) = pixels_per_unit(detail, pass.view_proj * *world, size) else {
                return false;
            };
            if !pass.effects.full_cad {
                if let Some((_, level)) = detail
                    .levels
                    .iter()
                    .rev()
                    .find(|(err, _)| scale * err <= MAX_ERROR_PX)
                {
                    *mesh = level.clone();
                }
            }
            true
        });
    }
}
mod picking;
mod presentation;
mod stats {
    use std::time::{Duration, Instant};

    /// Submitted geometry in the main viewport pass.
    #[derive(Default)]
    pub(crate) struct DrawStats {
        pub calls: usize,
        pub triangles: u64,
    }

    impl DrawStats {
        pub(super) fn record(&mut self, vertices_or_indices: u32, instances: u32) {
            self.calls += 1;
            self.triangles += u64::from(vertices_or_indices / 3) * u64::from(instances);
        }
    }

    pub(crate) struct FrameStats {
        pub size: [u32; 2],
        pub worker_time: Duration,
        pub draws: DrawStats,
    }

    /// Measures the cadence of fresh scene images accepted by the viewport.
    #[derive(Default)]
    pub(crate) struct FrameCadence {
        last_frame: Option<Instant>,
        frame_seconds: Option<f64>,
        window_start: Option<Instant>,
        longest: Duration,
        last_peak: Option<Duration>,
    }

    impl FrameCadence {
        const IDLE_AFTER: Duration = Duration::from_secs(1);
        const SMOOTHING_SECONDS: f64 = 0.25;

        pub(super) fn record(&mut self, now: Instant) {
            self.frame_seconds = self
                .last_frame
                .map(|last| now.duration_since(last))
                .filter(|interval| !interval.is_zero() && *interval < Self::IDLE_AFTER)
                .map(|interval| {
                    self.longest = self.longest.max(interval);
                    let start = self.window_start.get_or_insert(now);
                    if now.duration_since(*start) >= Duration::from_secs(1) {
                        self.last_peak = Some(std::mem::take(&mut self.longest));
                        *start = now;
                    }
                    let seconds = interval.as_secs_f64();
                    let weight = 1.0 - (-seconds / Self::SMOOTHING_SECONDS).exp();
                    let previous = self.frame_seconds.unwrap_or(seconds);
                    previous + weight * (seconds - previous)
                });
            if self.frame_seconds.is_none() {
                self.window_start = Some(now);
                self.longest = Duration::ZERO;
                self.last_peak = None;
            }
            self.last_frame = Some(now);
        }

        pub(crate) fn peak(&self) -> Option<Duration> {
            self.frame_seconds().and(self.last_peak)
        }

        pub(crate) fn frame_seconds(&self) -> Option<f64> {
            self.last_frame
                .filter(|last| last.elapsed() < Self::IDLE_AFTER)
                .and(self.frame_seconds)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn peak_highlights_stalls_and_resets_after_idle() {
            let mut cadence = FrameCadence::default();
            let start = Instant::now();
            for ms in [0, 250, 500, 600, 1000] {
                cadence.record(start + Duration::from_millis(ms));
            }
            assert_eq!(cadence.peak(), Some(Duration::from_millis(400)));
            cadence.record(start + Duration::from_secs(3));
            assert!(cadence.peak().is_none());
            assert!(cadence.frame_seconds().is_none());
        }
    }
}
mod textures {
    use ozton_scene::texture::{LAYERS, PREVIEW_SIZE};
    use wgpu::util::DeviceExt;

    pub(super) fn surfaces(device: &wgpu::Device, queue: &wgpu::Queue) -> wgpu::TextureView {
        let size = PREVIEW_SIZE as u32;
        device
            .create_texture_with_data(
                queue,
                &wgpu::TextureDescriptor {
                    label: Some("Ozton material tiles"),
                    size: wgpu::Extent3d {
                        width: size,
                        height: size,
                        depth_or_array_layers: LAYERS.len() as u32,
                    },
                    mip_level_count: size.ilog2() + 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: wgpu::TextureFormat::Rgba8Unorm,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING,
                    view_formats: &[],
                    texture_binding_view_dimension: None,
                },
                wgpu::util::TextureDataOrder::LayerMajor,
                ozton_scene::PREVIEW_ATLAS,
            )
            .create_view(&Default::default())
    }

    pub(super) fn wear(device: &wgpu::Device, queue: &wgpu::Queue) -> wgpu::TextureView {
        let size = ozton_scene::texture::WEAR_SIZE as u32;
        device
            .create_texture_with_data(
                queue,
                &wgpu::TextureDescriptor {
                    label: Some("Field tyre wear"),
                    size: wgpu::Extent3d {
                        width: size,
                        height: size,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: size.ilog2() + 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: wgpu::TextureFormat::R8Unorm,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING,
                    view_formats: &[],
                    texture_binding_view_dimension: None,
                },
                wgpu::util::TextureDataOrder::LayerMajor,
                ozton_scene::FIELD_WEAR,
            )
            .create_view(&Default::default())
    }
}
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
mod settings {
    use ozton_graphics::{Scaling, ShadowSize, SyncMode};
    use serde::{Deserialize, Serialize};

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
    #[repr(u8)]
    pub(crate) enum World {
        Flat,
        #[serde(alias = "Panorama")]
        Studio,
        Daylight,
        Sunset,
        #[default]
        Gym,
        Violet,
        Arena,
    }

    #[derive(Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(default)]
    pub(crate) struct Graphics {
        pub prefer_discrete: bool,
        pub occlusion: bool,
        pub fps: u16,
        pub sync: SyncMode,
        pub scaling: Scaling,
        pub msaa: bool,
        pub shadow_size: ShadowSize,
    }

    impl Default for Graphics {
        fn default() -> Self {
            Self {
                prefer_discrete: true,
                occlusion: true,
                fps: 60,
                sync: SyncMode::On,
                scaling: Scaling::Native,
                msaa: true,
                shadow_size: ShadowSize::High,
            }
        }
    }

    #[derive(Clone, Copy, Default, PartialEq, Eq)]
    pub struct Effects {
        pub detail: bool,
        pub occlusion: bool,
        pub reflections: bool,
        pub shadows: bool,
        pub full_cad: bool,
        pub msaa: bool,
        pub scaling: Scaling,
        pub shadow_size: ShadowSize,
        pub(crate) world: World,
        pub exposure: i8,
    }

    impl crate::app::preferences::Preferences {
        pub(crate) fn effects(&self) -> Effects {
            Effects {
                detail: self.render_detail(),
                occlusion: self.graphics.occlusion,
                reflections: self.render_reflections(),
                shadows: self.render_shadows(),
                full_cad: self.render_full_cad(),
                msaa: self.graphics.msaa,
                scaling: self.graphics.scaling,
                shadow_size: self.graphics.shadow_size,
                world: self.world,
                exposure: self.exposure.clamp(-4, 4),
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::app::preferences::Preferences;

        #[test]
        fn migrate_graphics_without_resetting_device_preferences() -> Result<(), serde_json::Error>
        {
            let prefs: Preferences = serde_json::from_str(
                r#"{"world":"Panorama","graphics":{"fps":90,"scaling":"Quality","samples":128,"prefer_discrete":false}}"#,
            )?;
            let fx = prefs.effects();
            assert_eq!(fx.world, World::Studio);
            assert!(fx.shadows && fx.detail && fx.reflections && fx.msaa && fx.occlusion);
            assert_eq!(fx.scaling, Scaling::Quality);
            assert_eq!(prefs.graphics.fps, 90);
            assert!(!prefs.graphics.prefer_discrete);
            Ok(())
        }
    }
}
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
