//! Bridge compiled game scenes to the host material library.
pub use ozton_game::simulation::games::scene::*;
use ozton_simulator::games::ProjectGame;
mod piece {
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
}
pub use piece::Piece;

#[derive(Default)]
pub struct Layout(pub ProjectGame);
impl std::ops::Deref for Layout {
    type Target = dyn Scene;
    fn deref(&self) -> &Self::Target {
        self.0.scene()
    }
}
impl Layout {
    /// Resolve the game-owned fixture coordinates once for all renderers.
    pub fn fixture_transforms(
        &self,
        parts: &[Moving],
        score: Option<&ozton_simulator::ScoreRecord>,
    ) -> Vec<glam::Mat4> {
        if parts.is_empty() {
            return Vec::new();
        }
        self.transforms(parts, score.filter(|s| s.game_id == self.0.id()))
    }

    pub fn finish(
        &self,
        original: &str,
        tint: Option<&str>,
    ) -> Result<crate::materials::Finish, crate::SceneError> {
        crate::materials::library()?.get(self.finish_id(original, tint))
    }
}
