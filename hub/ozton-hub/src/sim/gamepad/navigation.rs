//! Hub device selection is independent of firmware slot assignment.
use super::{buttons, read, supported, Button, ControllerInput, GamepadId, Gamepads};

impl Gamepads {
    pub(super) fn available(&self, id: GamepadId) -> bool {
        self.device(id).is_some_and(|pad| supported(&pad))
    }

    pub fn prefer(&mut self, id: Option<GamepadId>) {
        self.preferred = id.filter(|&id| self.available(id));
    }

    pub fn navigator(&self, assigned: Option<GamepadId>) -> Option<GamepadId> {
        self.preferred
            .filter(|&id| self.available(id))
            .or(assigned)
            .or_else(|| {
                self.backend
                    .as_ref()?
                    .as_ref()
                    .ok()?
                    .gamepads()
                    .find(|(_, pad)| supported(pad))
                    .map(|(id, _)| id)
            })
    }

    pub fn navigation_choices(&self) -> Vec<(Option<GamepadId>, String, bool)> {
        let mut options = vec![(None, "Automatic".into(), self.preferred.is_none())];
        if let Some(Ok(pads)) = &self.backend {
            options.extend(
                pads.gamepads()
                    .filter(|(_, pad)| supported(pad))
                    .map(|(id, pad)| {
                        (
                            Some(id),
                            format!("{} ({})", pad.name(), usize::from(id) + 1),
                            self.preferred == Some(id),
                        )
                    }),
            );
        }
        options
    }

    pub fn navigation_label(&self, active: Option<GamepadId>) -> String {
        let Some(id) = active else {
            return "No gamepad connected".into();
        };
        let Some(pad) = self.device(id) else {
            return "Disconnected".into();
        };
        let mode = match self.preferred {
            None => "Automatic · ",
            Some(preferred) if preferred != id => "Fallback · ",
            _ => "",
        };
        format!("{mode}{} ({})", pad.name(), usize::from(id) + 1)
    }

    /// Preserve taps that start and end between render frames. Only the
    /// navigation layer consumes these edges. Driving reads live levels.
    pub fn sample(&self, id: GamepadId) -> Option<(ControllerInput, u16, [bool; 3])> {
        let pad = self.device(id)?;
        let tapped = |key| self.pressed.contains(&(id, key));
        let extra = [Button::LeftThumb, Button::RightThumb, Button::Select]
            .map(|key| pad.is_pressed(key) || tapped(key));
        Some((read(pad), buttons(tapped), extra))
    }
}
