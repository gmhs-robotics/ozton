#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub struct GpuVertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 4],
    pub material: [f32; 4],
}

impl GpuVertex {
    pub const fn lit(
        pos: [f32; 3],
        normal: [f32; 3],
        color: [f32; 4],
        metallic: f32,
        roughness: f32,
    ) -> Self {
        Self {
            pos,
            normal,
            color,
            material: [metallic, roughness, 0., 1.],
        }
    }

    pub const fn unlit(pos: [f32; 3], color: [f32; 4]) -> Self {
        Self {
            pos,
            normal: [0.0, 0.0, 0.0],
            color,
            material: [0.0, 1.0, 0., 1.],
        }
    }
}
