//! Host simulation. Game definitions own the layout, scoring and referee.
//! A host supplies observations and executes requested physical actions.
mod error {
    #[derive(Debug, thiserror::Error)]
    pub enum GameError {
        #[error(transparent)]
        Io(#[from] std::io::Error),
        #[error(transparent)]
        Json(#[from] serde_json::Error),
        #[error(transparent)]
        Yaml(#[from] serde_yaml_ng::Error),
        #[error("{0}")]
        Rule(String),
    }

    impl From<String> for GameError {
        fn from(message: String) -> Self {
            Self::Rule(message)
        }
    }

    impl From<&str> for GameError {
        fn from(message: &str) -> Self {
            Self::Rule(message.into())
        }
    }
}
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
