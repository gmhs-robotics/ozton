//! Persistent GPU-resident static meshes via miniquad immutable VRAM buffers.
//! Eliminates per-frame CPU->GPU vertex streaming and Macroquad's 5,000-index draw cap.
use std::cell::Cell;

use macroquad::{
    miniquad::{
        Bindings, BlendFactor, BlendState, BlendValue, BufferId, BufferLayout, BufferSource,
        BufferType, BufferUsage, Comparison, CullFace, Equation, FrontFaceOrder, PassAction,
        Pipeline, PipelineParams, RenderingBackend, ShaderMeta, ShaderSource, UniformBlockLayout,
        UniformDesc, UniformType, UniformsSource, VertexAttribute, VertexFormat,
    },
    prelude::*,
    window::get_internal_gl,
};

const MAX_TRIS_PER_BATCH: usize = 21_840; // 65,520 vertices < u16::MAX (65,535)

const VERTEX_SHADER: &str = r#"#version 100
attribute vec3 in_pos;
attribute vec4 in_color;
varying lowp vec4 v_color;
uniform mat4 u_mvp;
void main() {
    gl_Position = u_mvp * vec4(in_pos, 1.0);
    v_color = in_color;
}
"#;

const FRAGMENT_SHADER: &str = r#"#version 100
varying lowp vec4 v_color;
void main() {
    gl_FragColor = v_color;
}
"#;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct GpuVertex {
    pub pos: [f32; 3],
    pub color: [f32; 4],
}

#[repr(C)]
struct Uniforms {
    mvp: Mat4,
}

thread_local! {
    static PIPELINE_DOUBLE_SIDED: Cell<Option<Pipeline>> = const { Cell::new(None) };
    static PIPELINE_CULL_BACK: Cell<Option<Pipeline>> = const { Cell::new(None) };
}

fn get_or_create_pipeline(
    ctx: &mut dyn RenderingBackend,
    cull_back: bool,
) -> Result<Pipeline, String> {
    let slot = if cull_back {
        &PIPELINE_CULL_BACK
    } else {
        &PIPELINE_DOUBLE_SIDED
    };
    if let Some(p) = slot.with(Cell::get) {
        return Ok(p);
    }
    let meta = ShaderMeta {
        uniforms: UniformBlockLayout {
            uniforms: vec![UniformDesc::new("u_mvp", UniformType::Mat4)],
        },
        images: vec![],
    };
    let shader = ctx
        .new_shader(
            ShaderSource::Glsl {
                vertex: VERTEX_SHADER,
                fragment: FRAGMENT_SHADER,
            },
            meta,
        )
        .map_err(|e| format!("Failed to compile static mesh shader: {e}"))?;
    let pipeline = ctx.new_pipeline(
        &[BufferLayout::default()],
        &[
            VertexAttribute::new("in_pos", VertexFormat::Float3),
            VertexAttribute::new("in_color", VertexFormat::Float4),
        ],
        shader,
        PipelineParams {
            cull_face: if cull_back {
                CullFace::Back
            } else {
                CullFace::Nothing
            },
            front_face_order: FrontFaceOrder::CounterClockwise,
            depth_test: Comparison::LessOrEqual,
            depth_write: true,
            color_blend: Some(BlendState::new(
                Equation::Add,
                BlendFactor::Value(BlendValue::SourceAlpha),
                BlendFactor::OneMinusValue(BlendValue::SourceAlpha),
            )),
            ..Default::default()
        },
    );
    slot.with(|cell| cell.set(Some(pipeline)));
    Ok(pipeline)
}

struct GpuBatch {
    vbuf: BufferId,
    ibuf: BufferId,
    bindings: Bindings,
    num_elements: i32,
}

impl Drop for GpuBatch {
    fn drop(&mut self) {
        let gl = unsafe { get_internal_gl() };
        gl.quad_context.delete_buffer(self.vbuf);
        gl.quad_context.delete_buffer(self.ibuf);
    }
}

pub struct GpuMesh {
    pipeline: Pipeline,
    batches: Vec<GpuBatch>,
}

impl GpuMesh {
    /// Uploads triangle vertex slices (`len % 3 == 0`) once into immutable VRAM buffers.
    pub fn from_triangles(vertices: &[GpuVertex], cull_back: bool) -> Result<Self, String> {
        let gl = unsafe { get_internal_gl() };
        let ctx = &mut *gl.quad_context;
        let pipeline = get_or_create_pipeline(ctx, cull_back)?;
        let chunk_verts = MAX_TRIS_PER_BATCH * 3;
        let mut batches = Vec::with_capacity(vertices.len().div_ceil(chunk_verts));
        for chunk in vertices.chunks(chunk_verts) {
            if chunk.is_empty() {
                continue;
            }
            let indices: Vec<u16> = (0..chunk.len() as u16).collect();
            let vbuf = ctx.new_buffer(
                BufferType::VertexBuffer,
                BufferUsage::Immutable,
                BufferSource::slice(chunk),
            );
            let ibuf = ctx.new_buffer(
                BufferType::IndexBuffer,
                BufferUsage::Immutable,
                BufferSource::slice(&indices),
            );
            batches.push(GpuBatch {
                vbuf,
                ibuf,
                bindings: Bindings {
                    vertex_buffers: vec![vbuf],
                    index_buffer: ibuf,
                    images: vec![],
                },
                num_elements: indices.len() as i32,
            });
        }
        Ok(Self { pipeline, batches })
    }

    /// Uploads indexed geometry once so repeated CAD parts share GPU buffers.
    pub fn from_indexed(vertices: &[GpuVertex], indices: &[u32]) -> Result<Self, String> {
        let gl = unsafe { get_internal_gl() };
        let ctx = &mut *gl.quad_context;
        let pipeline = get_or_create_pipeline(ctx, false)?;
        let vbuf = ctx.new_buffer(
            BufferType::VertexBuffer,
            BufferUsage::Immutable,
            BufferSource::slice(vertices),
        );
        let ibuf = ctx.new_buffer(
            BufferType::IndexBuffer,
            BufferUsage::Immutable,
            BufferSource::slice(indices),
        );
        Ok(Self {
            pipeline,
            batches: vec![GpuBatch {
                vbuf,
                ibuf,
                bindings: Bindings {
                    vertex_buffers: vec![vbuf],
                    index_buffer: ibuf,
                    images: vec![],
                },
                num_elements: indices.len() as i32,
            }],
        })
    }

    /// Converts Macroquad immediate-mode meshes into persistent VRAM buffers.
    pub fn from_mq_meshes(meshes: &[Mesh]) -> Result<Self, String> {
        let total_indices: usize = meshes.iter().map(|m| m.indices.len()).sum();
        let mut verts = Vec::with_capacity(total_indices);
        for mesh in meshes {
            for &idx in &mesh.indices {
                let v = &mesh.vertices[idx as usize];
                verts.push(GpuVertex {
                    pos: [v.position.x, v.position.y, v.position.z],
                    color: [
                        v.color[0] as f32 / 255.0,
                        v.color[1] as f32 / 255.0,
                        v.color[2] as f32 / 255.0,
                        v.color[3] as f32 / 255.0,
                    ],
                });
            }
        }
        Self::from_triangles(&verts, false)
    }

    pub fn draw_calls(&self) -> usize {
        self.batches.len()
    }

    /// Draws all static VRAM batches with zero per-frame CPU vertex copies.
    pub fn draw(&self, world: Mat4) {
        if self.batches.is_empty() {
            return;
        }
        let gl = unsafe { get_internal_gl() };
        let proj = gl.quad_gl.get_projection_matrix();
        let (vx, vy, vw, vh) = gl.quad_gl.get_viewport();
        if vw <= 0 || vh <= 0 {
            return;
        }
        // Flush any queued Macroquad immediate-mode geometry before switching pipelines.
        gl.quad_gl.draw(gl.quad_context, proj);
        let ctx = &mut *gl.quad_context;
        let uniforms = Uniforms { mvp: proj * world };
        ctx.begin_default_pass(PassAction::Nothing);
        ctx.apply_pipeline(&self.pipeline);
        ctx.apply_viewport(vx, vy, vw, vh);
        ctx.apply_scissor_rect(vx, vy, vw, vh);
        ctx.apply_uniforms(UniformsSource::table(&uniforms));
        for batch in &self.batches {
            ctx.apply_bindings(&batch.bindings);
            ctx.draw(0, batch.num_elements, 1);
        }
        ctx.end_render_pass();
    }

    /// Draws many `(mesh, world)` instances inside a single GPU render pass.
    pub fn draw_instances<'a>(items: impl IntoIterator<Item = (&'a Self, Mat4)>) {
        let mut iter = items.into_iter().peekable();
        let Some(&(first_mesh, _)) = iter.peek() else {
            return;
        };
        let gl = unsafe { get_internal_gl() };
        let proj = gl.quad_gl.get_projection_matrix();
        let (vx, vy, vw, vh) = gl.quad_gl.get_viewport();
        if vw <= 0 || vh <= 0 {
            return;
        }
        gl.quad_gl.draw(gl.quad_context, proj);
        let ctx = &mut *gl.quad_context;
        ctx.begin_default_pass(PassAction::Nothing);
        ctx.apply_pipeline(&first_mesh.pipeline);
        ctx.apply_viewport(vx, vy, vw, vh);
        ctx.apply_scissor_rect(vx, vy, vw, vh);
        for (mesh, world) in iter {
            if mesh.batches.is_empty() {
                continue;
            }
            let uniforms = Uniforms { mvp: proj * world };
            ctx.apply_uniforms(UniformsSource::table(&uniforms));
            for batch in &mesh.batches {
                ctx.apply_bindings(&batch.bindings);
                ctx.draw(0, batch.num_elements, 1);
            }
        }
        ctx.end_render_pass();
    }
}
