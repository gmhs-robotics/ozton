//! Shared by viewport input and the gesture guide in Settings.
use gpui::{Modifiers, MouseButton};
use serde::{Deserialize, Serialize};

#[derive(Default, Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum MousePreset {
    #[default]
    Onshape,
    Blender,
    Fusion,
    SolidWorks,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Motion {
    Orbit,
    Pan,
    Zoom,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Chord {
    Right,
    CtrlRight,
    Middle,
    CtrlMiddle,
    ShiftMiddle,
}

impl MousePreset {
    pub const OPTIONS: [(Self, &'static str); 4] = [
        (Self::Onshape, "Onshape"),
        (Self::Blender, "Blender"),
        (Self::Fusion, "Fusion"),
        (Self::SolidWorks, "SOLIDWORKS"),
    ];

    pub fn bindings(self) -> &'static [(Motion, Chord)] {
        use Chord::*;
        use Motion::*;
        match self {
            Self::Onshape => &[(Orbit, Right), (Pan, Middle), (Pan, CtrlRight)],
            Self::Blender => &[(Orbit, Middle), (Pan, ShiftMiddle), (Zoom, CtrlMiddle)],
            Self::Fusion => &[(Orbit, ShiftMiddle), (Pan, Middle)],
            Self::SolidWorks => &[(Orbit, Middle), (Pan, CtrlMiddle), (Zoom, ShiftMiddle)],
        }
    }

    pub fn motion(self, button: MouseButton, mods: Modifiers) -> Option<Motion> {
        use Chord::*;
        let chord = match button {
            MouseButton::Right if mods.control => CtrlRight,
            MouseButton::Right => Right,
            MouseButton::Middle if self == Self::Onshape => Middle,
            MouseButton::Middle if mods.shift && mods.control => return None,
            MouseButton::Middle if mods.control => CtrlMiddle,
            MouseButton::Middle if mods.shift => ShiftMiddle,
            MouseButton::Middle => Middle,
            _ => return None,
        };
        self.bindings()
            .iter()
            .find_map(|&(motion, binding)| (chord == binding).then_some(motion))
    }
}

#[cfg(test)]
mod tests {
    use super::{Modifiers, Motion::*, MouseButton::*, MousePreset::*};
    use crate::app::preferences::Preferences;

    #[test]
    fn viewport_presets_reserve_left_click_and_keep_the_right_click_menu() {
        let plain = Modifiers::default();
        let shift = Modifiers {
            shift: true,
            ..plain
        };
        let ctrl = Modifiers {
            control: true,
            ..plain
        };
        for preset in [Onshape, Blender, Fusion, SolidWorks] {
            for mods in [plain, shift, ctrl] {
                assert_eq!(preset.motion(Left, mods), None);
                if preset != Onshape {
                    assert_eq!(preset.motion(Right, mods), None);
                }
            }
        }
        assert_eq!(Onshape.motion(Right, plain), Some(Orbit));
        assert_eq!(Onshape.motion(Right, ctrl), Some(Pan));
        for (preset, motions) in [
            (Onshape, [Some(Pan), Some(Pan), Some(Pan)]),
            (Blender, [Some(Orbit), Some(Pan), Some(Zoom)]),
            (Fusion, [Some(Pan), Some(Orbit), None]),
            (SolidWorks, [Some(Orbit), Some(Zoom), Some(Pan)]),
        ] {
            assert_eq!(
                [plain, shift, ctrl].map(|m| preset.motion(Middle, m)),
                motions
            );
        }
    }

    #[test]
    fn existing_settings_keep_onshape_and_restore_resets_both_options() {
        let mut prefs: Preferences = serde_json::from_str("{}").unwrap();
        assert_eq!(prefs.mouse_preset, Onshape);
        assert!(!prefs.reverse_wheel_zoom);
        prefs.mouse_preset = Fusion;
        prefs.reverse_wheel_zoom = true;
        let mut saved: Preferences =
            serde_json::from_value(serde_json::to_value(prefs).unwrap()).unwrap();
        assert_eq!(saved.mouse_preset, Fusion);
        assert!(saved.reverse_wheel_zoom && saved.has_custom_device_defaults());
        saved.restore_device_defaults();
        assert_eq!(saved.mouse_preset, Onshape);
        assert!(!saved.reverse_wheel_zoom);
    }
}
