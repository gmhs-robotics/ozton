//! Shared playback keybindings for docked, split, and detached replay panes.
use super::*;

const SEEK_STEP_S: f64 = 5.0;
const SEEK_FINE_STEP_S: f64 = 1.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum ReplayCommand {
    TogglePlay,
    SeekBy(f64),
    StepSample { forward: bool },
    StepSpeed { faster: bool },
    JumpStart,
    JumpEnd,
}

pub(super) fn replay_command(key: &Keystroke, is_held: bool) -> Option<ReplayCommand> {
    let m = key.modifiers;
    if m.control || m.platform || m.alt {
        return None;
    }
    match (key.key.as_str(), m.shift) {
        ("space" | "k", false) if !is_held => Some(ReplayCommand::TogglePlay),
        ("j", false) => Some(ReplayCommand::SeekBy(-SEEK_STEP_S)),
        ("j", true) => Some(ReplayCommand::SeekBy(-SEEK_FINE_STEP_S)),
        ("l", false) => Some(ReplayCommand::SeekBy(SEEK_STEP_S)),
        ("l", true) => Some(ReplayCommand::SeekBy(SEEK_FINE_STEP_S)),
        (",", false) => Some(ReplayCommand::StepSample { forward: false }),
        (".", false) => Some(ReplayCommand::StepSample { forward: true }),
        ("[", false) if !is_held => Some(ReplayCommand::StepSpeed { faster: false }),
        ("]", false) if !is_held => Some(ReplayCommand::StepSpeed { faster: true }),
        ("0", false) if !is_held => Some(ReplayCommand::JumpStart),
        ("end", false) if !is_held => Some(ReplayCommand::JumpEnd),
        _ => None,
    }
}

impl Hub {
    pub(in crate::desktop_shell) fn handle_replay_key(
        &mut self,
        id: u64,
        event: &KeyDownEvent,
        cx: &mut Context<Self>,
    ) -> bool {
        if self.model.modal_open() {
            return false;
        }
        let Some(command) = replay_command(&event.keystroke, event.is_held) else {
            return false;
        };
        let Some(tab) = self.model.field.tab_mut(id) else {
            return false;
        };
        if !matches!(tab.source, Source::Replay { .. }) {
            return false;
        }
        let Some(Data::Telemetry(data)) = &tab.data else {
            return false;
        };
        let Some(session) = data.session.as_deref() else {
            return false;
        };
        let duration = session.duration;
        match command {
            ReplayCommand::TogglePlay => tab.replay.transport(duration),
            ReplayCommand::SeekBy(delta) => tab.replay.seek_by(delta, duration),
            ReplayCommand::StepSample { forward } => tab.replay.step_sample(forward, session),
            ReplayCommand::StepSpeed { faster } => tab.replay.step_speed(faster),
            ReplayCommand::JumpStart => tab.replay.jump_to(0.0, duration),
            ReplayCommand::JumpEnd => tab.replay.jump_to(duration, duration),
        }
        if let Some(view) = self.views.get_mut(&id) {
            view.dirty = true;
        }
        cx.notify();
        true
    }
}

#[cfg(test)]
mod tests {
    use gpui::{Keystroke, Modifiers};

    use super::{replay_command, ReplayCommand, SEEK_FINE_STEP_S, SEEK_STEP_S};

    fn stroke(key: &str, shift: bool, control: bool, alt: bool) -> Keystroke {
        Keystroke {
            modifiers: Modifiers {
                control,
                alt,
                shift,
                platform: false,
                function: false,
            },
            key: key.to_owned(),
            key_char: None,
        }
    }

    #[test]
    fn maps_common_replay_shortcuts_and_ignores_conflicts() {
        assert_eq!(
            replay_command(&stroke("space", false, false, false), false),
            Some(ReplayCommand::TogglePlay)
        );
        assert_eq!(
            replay_command(&stroke("space", false, false, false), true),
            None
        );
        assert_eq!(
            replay_command(&stroke("k", false, false, false), false),
            Some(ReplayCommand::TogglePlay)
        );
        assert_eq!(
            replay_command(&stroke("k", false, true, false), false),
            None
        );
        assert_eq!(
            replay_command(&stroke(",", false, true, false), false),
            None
        );
        assert_eq!(
            replay_command(&stroke("j", false, false, false), true),
            Some(ReplayCommand::SeekBy(-SEEK_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("j", true, false, false), false),
            Some(ReplayCommand::SeekBy(-SEEK_FINE_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("l", false, false, false), false),
            Some(ReplayCommand::SeekBy(SEEK_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("l", true, false, false), false),
            Some(ReplayCommand::SeekBy(SEEK_FINE_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke(",", false, false, false), true),
            Some(ReplayCommand::StepSample { forward: false })
        );
        assert_eq!(
            replay_command(&stroke(".", false, false, false), true),
            Some(ReplayCommand::StepSample { forward: true })
        );
        assert_eq!(
            replay_command(&stroke("[", false, false, false), false),
            Some(ReplayCommand::StepSpeed { faster: false })
        );
        assert_eq!(
            replay_command(&stroke("]", false, false, false), false),
            Some(ReplayCommand::StepSpeed { faster: true })
        );
        assert_eq!(
            replay_command(&stroke("0", false, false, false), false),
            Some(ReplayCommand::JumpStart)
        );
        assert_eq!(
            replay_command(&stroke("end", false, false, false), false),
            Some(ReplayCommand::JumpEnd)
        );
        assert_eq!(
            replay_command(&stroke("space", false, false, true), false),
            None
        );
    }
}
