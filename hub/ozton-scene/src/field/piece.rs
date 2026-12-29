use glam::{Mat4, Quat, vec3};
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    /// Original slot in the simulation snapshot, including inactive pieces.
    pub index: usize,
    pub kind_code: u8,
    pub variant: u8,
    pub x_m: f32,
    pub y_m: f32,
    pub z_m: f32,
    /// Rotation in glTF coordinates, XYZW.
    pub q: [f32; 4],
}
impl Piece {
    pub fn transform(self) -> Mat4 {
        Mat4::from_rotation_translation(
            Quat::from_array(self.q).normalize(),
            vec3(self.x_m, self.z_m, -self.y_m),
        )
    }
}

impl Piece {
    pub fn from_spec(index: usize, p: &ozton_simulator::field::GamePieceSpec) -> Self {
        let [x_m, y_m, z_m] = p.pos_m.map(|v| v as f32);
        let [x, y, z, w] = p.quat_xyzw.map(|v| v as f32);
        Piece {
            index,
            kind_code: p.kind.wire_code(),
            variant: p.variant,
            x_m,
            y_m,
            z_m,
            q: [x, z, -y, w],
        }
    }
}
