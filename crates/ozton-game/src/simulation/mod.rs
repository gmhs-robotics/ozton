//! Host simulation. Game definitions own the layout, scoring and referee.
//! A host supplies observations and executes requested physical actions.
mod error;
pub use error::GameError;

pub mod field;
pub mod games;
pub mod surfaces {
    use ozton_rigid_body::materials::ContactMaterial;
    include!(concat!(env!("OUT_DIR"), "/surfaces.rs"));
}

pub use field::{
    CompetitionField, FieldSpec, GamePieceKind, GamePieceSpec, GoalSpec, MatchMode, ToggleSpec,
    ToggleState,
};
pub use ozton_rigid_body::{ColliderShape, materials::ContactMaterial};
