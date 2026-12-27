use serde::{Deserialize, Serialize};

/// Semantic roles shared by the TOML loader, editor, and GPUI palette.
#[derive(
    Clone,
    Copy,
    Debug,
    PartialEq,
    Eq,
    Hash,
    PartialOrd,
    Ord,
    enum_map::Enum,
    strum::VariantArray,
    strum::EnumMessage,
    Deserialize,
    Serialize,
)]
#[serde(rename_all = "snake_case")]
pub enum ColorKey {
    #[strum(message = "Window background")]
    Bg,
    #[strum(message = "Panel & sidebar")]
    Panel,
    #[strum(message = "Raised control")]
    Raised,
    #[strum(message = "Viewport canvas")]
    Deep,
    #[strum(message = "Border hairline")]
    Border,
    #[strum(message = "Control outline")]
    Outline,
    #[strum(message = "Primary text")]
    Text,
    #[strum(message = "Secondary label")]
    Muted,
    #[strum(message = "Dim hint text")]
    Dim,
    #[strum(message = "Decorative text")]
    Dimmer,
    #[strum(message = "Accent")]
    Accent,
    #[strum(message = "Text on accent")]
    OnAction,
    #[strum(message = "Danger")]
    Danger,
    #[strum(message = "Danger pressed")]
    DangerPressed,
    #[strum(message = "Text on danger")]
    OnDanger,
    #[strum(message = "Yellow")]
    Yellow,
    #[strum(message = "Red")]
    Red,
    #[strum(message = "Blue")]
    Blue,
    #[strum(message = "Green")]
    Green,
    #[strum(message = "Pad A")]
    PadA,
    #[strum(message = "Pad B / Circle")]
    PadB,
    #[strum(message = "Pad X / Cross")]
    PadX,
    #[strum(message = "Pad Y")]
    PadY,
    #[strum(message = "Pad Square")]
    PadSquare,
    #[strum(message = "Pad Triangle")]
    PadTriangle,
}
