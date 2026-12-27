//! Rendering data in glTF coordinates (+X right, +Y up, -Z forward), metres.
use glam::{Mat4, Vec3};

use crate::simulation::field::{GamePieceSpec, MatchMode, ScoreRecord};
pub struct Placement {
    pub root: &'static str,
    pub transform: Mat4,
    pub finish: Option<&'static str>,
    pub tag: Option<[u16; 9]>,
}

pub struct Variant {
    pub kind_code: u8,
    pub variant: u8,
    pub parts: Vec<(&'static str, &'static str)>,
}
pub struct Moving {
    pub part: Placement,
    pub key: String,
}
pub struct Sectors {
    pub material: &'static str,
    pub faces: Vec<(Vec3, &'static str)>,
}
pub trait Scene: Sync + Send {
    fn base_model(&self) -> (&'static str, &'static [u8]);
    fn fixture_model(&self) -> (&'static str, &'static [u8]);
    fn finish_id<'a>(&self, original: &'a str, tint: Option<&'a str>) -> &'a str;
    fn perimeter_transform(&self, width: f32, length: f32) -> Mat4;
    fn base(&self, width: f32, length: f32) -> Vec<Placement>;
    fn fixtures(&self) -> Result<(Vec<Placement>, Vec<Moving>), crate::simulation::GameError>;
    fn transforms(&self, parts: &[Moving], score: Option<&ScoreRecord>) -> Vec<Mat4>;
    fn sectors(&self, _root: &str) -> Option<Sectors> {
        None
    }
    fn variants(&self) -> Vec<Variant>;
    fn initial(&self, mode: MatchMode) -> Vec<GamePieceSpec>;
}
