//! Hub bindings only. The simulator reads the device independently.
use ozton_sim_core::protocol::btn;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum Layout {
    #[default]
    Auto,
    Xbox,
    PlayStation,
    Vex,
    Nintendo,
    Deck,
}

impl Layout {
    pub const OPTIONS: [(Self, &'static str); 6] = [
        (Self::Auto, "Auto"),
        (Self::Xbox, "Xbox"),
        (Self::PlayStation, "PlayStation"),
        (Self::Vex, "VEX V5"),
        (Self::Nintendo, "Switch"),
        (Self::Deck, "Steam Deck"),
    ];

    pub fn detect(vendor: Option<u16>, name: &str) -> Self {
        match vendor {
            Some(0x2888) => Self::Vex,
            Some(0x054c) => Self::PlayStation,
            Some(0x057e) => Self::Nintendo,
            _ => {
                let name = name.to_ascii_lowercase();
                if name.contains("v5 game pad") || name.contains("vex") {
                    Self::Vex
                } else if ["dualsense", "dualshock", "playstation", "ps4", "ps5"]
                    .iter()
                    .any(|id| name.contains(id))
                {
                    Self::PlayStation
                } else if name.contains("nintendo") || name.contains("switch pro") {
                    Self::Nintendo
                } else if name.contains("steam deck") {
                    Self::Deck
                } else {
                    Self::Xbox
                }
            }
        }
    }
}

/// Each position names its default Hub action. A binding is a permutation so
/// remapping never strands the user without Select or Back.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum PadButton {
    South,
    East,
    West,
    North,
    LeftBumper,
    RightBumper,
    LeftTrigger,
    RightTrigger,
}

impl PadButton {
    pub const ALL: [Self; 8] = [
        Self::South,
        Self::East,
        Self::West,
        Self::North,
        Self::LeftBumper,
        Self::RightBumper,
        Self::LeftTrigger,
        Self::RightTrigger,
    ];

    pub fn mask(self) -> u16 {
        [
            btn::A,
            btn::B,
            btn::X,
            btn::Y,
            btn::L1,
            btn::R1,
            btn::L2,
            btn::R2,
        ][self as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(transparent)]
pub(crate) struct Bindings([PadButton; 8]);

impl Default for Bindings {
    fn default() -> Self {
        Self(PadButton::ALL)
    }
}

impl Bindings {
    pub fn button(self, action: PadButton) -> PadButton {
        self.0[action as usize]
    }

    pub fn swap(&mut self, action: PadButton, button: PadButton) {
        if let Some(other) = self.0.iter().position(|&b| b == button) {
            self.0.swap(action as usize, other);
        }
    }

    pub fn translate(self, buttons: u16) -> u16 {
        let mut mapped = buttons & (btn::UP | btn::DOWN | btn::LEFT | btn::RIGHT);
        for action in PadButton::ALL {
            if buttons & self.button(action).mask() != 0 {
                mapped |= action.mask();
            }
        }
        mapped
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct ControllerSettings {
    pub layout: Layout,
    #[serde(deserialize_with = "read_bindings")]
    pub bindings: Bindings,
    pub hide_hints: bool,
}

fn read_bindings<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Bindings, D::Error> {
    let bindings = Bindings::deserialize(d)?;
    Ok(if PadButton::ALL.iter().all(|b| bindings.0.contains(b)) {
        bindings
    } else {
        Bindings::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_prompts_use_usb_identity_then_name() {
        assert_eq!(Layout::detect(Some(0x2888), "Game Pad"), Layout::Vex);
        assert_eq!(
            Layout::detect(Some(0x054c), "Wireless Controller"),
            Layout::PlayStation
        );
        assert_eq!(Layout::detect(None, "DualSense"), Layout::PlayStation);
        assert_eq!(Layout::detect(None, "Steam Deck"), Layout::Deck);
        assert_eq!(Layout::detect(Some(0x057e), ""), Layout::Nintendo);
        assert_eq!(Layout::detect(None, "XInput"), Layout::Xbox);
    }

    #[test]
    fn every_swap_preserves_actions_and_direction_chords() {
        for first in PadButton::ALL {
            for second in PadButton::ALL {
                let mut bindings = Bindings::default();
                bindings.swap(first, second);
                for action in PadButton::ALL {
                    let held = bindings.button(action).mask() | btn::LEFT;
                    assert_eq!(bindings.translate(held), action.mask() | btn::LEFT);
                }
                assert_eq!(bindings.button(first), second);
                assert_eq!(bindings.button(second), first);
            }
        }
    }

    #[test]
    fn layouts_and_bindings_round_trip_without_changing_old_defaults() {
        let mut prefs: ControllerSettings = serde_json::from_str("{}").unwrap();
        assert_eq!(prefs, ControllerSettings::default());
        prefs.layout = Layout::PlayStation;
        prefs.bindings.swap(PadButton::East, PadButton::South);
        let json = serde_json::to_string(&prefs).unwrap();
        assert_eq!(
            serde_json::from_str::<ControllerSettings>(&json).unwrap(),
            prefs
        );
        let duplicate = json.replace("South", "East");
        let repaired: ControllerSettings = serde_json::from_str(&duplicate).unwrap();
        assert_eq!(repaired.bindings, Bindings::default());
    }
}
