//! Bridge compiled game scenes to the host material library.
pub use ozton_game::simulation::games::scene::*;
use ozton_simulator::games::ProjectGame;
mod piece;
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
    pub fn finish(
        &self,
        original: &str,
        tint: Option<&str>,
    ) -> Result<crate::materials::Finish, crate::SceneError> {
        crate::materials::library()?.get(self.finish_id(original, tint))
    }
}
