//! Shared playback keybindings for docked, split, and detached replay panes.
use super::*;
use crate::{
    app::keybindings::{Keybindings, ShortcutAction},
    shell::commands::ReplayCommand,
};

const SEEK_STEP_S: f64 = 5.0;
const SEEK_FINE_STEP_S: f64 = 1.0;

pub(super) fn replay_command(
    key: &Keystroke,
    is_held: bool,
    kb: &Keybindings,
) -> Option<ReplayCommand> {
    if !is_held && kb.matches(ShortcutAction::PlayPause, key) {
        return Some(ReplayCommand::TogglePlay);
    }

    let seek_back = kb.get(ShortcutAction::SeekBack);
    if seek_back.matches(key) {
        return Some(ReplayCommand::SeekBy(-SEEK_STEP_S));
    }
    if !seek_back.shift && seek_back.with_shift().matches(key) {
        return Some(ReplayCommand::SeekBy(-SEEK_FINE_STEP_S));
    }

    let seek_forward = kb.get(ShortcutAction::SeekForward);
    if seek_forward.matches(key) {
        return Some(ReplayCommand::SeekBy(SEEK_STEP_S));
    }
    if !seek_forward.shift && seek_forward.with_shift().matches(key) {
        return Some(ReplayCommand::SeekBy(SEEK_FINE_STEP_S));
    }

    if kb.matches(ShortcutAction::StepPrev, key) {
        return Some(ReplayCommand::StepSample { forward: false });
    }
    if kb.matches(ShortcutAction::StepNext, key) {
        return Some(ReplayCommand::StepSample { forward: true });
    }
    if !is_held && kb.matches(ShortcutAction::SpeedSlower, key) {
        return Some(ReplayCommand::StepSpeed { faster: false });
    }
    if !is_held && kb.matches(ShortcutAction::SpeedFaster, key) {
        return Some(ReplayCommand::StepSpeed { faster: true });
    }
    if !is_held && kb.matches(ShortcutAction::JumpStart, key) {
        return Some(ReplayCommand::JumpStart);
    }
    if !is_held && kb.matches(ShortcutAction::JumpEnd, key) {
        return Some(ReplayCommand::JumpEnd);
    }

    // Preserve J/K/L shuttle alias when PlayPause is still on its default binding.
    if !is_held
        && kb.is_default(ShortcutAction::PlayPause)
        && !key.modifiers.modified()
        && key.key.eq_ignore_ascii_case("k")
    {
        return Some(ReplayCommand::TogglePlay);
    }

    None
}

impl Hub {
    pub(in crate::shell) fn handle_replay_key(
        &mut self,
        id: u64,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        if self.model.modal_open() {
            return false;
        }
        let Some(command) = replay_command(
            &event.keystroke,
            event.is_held,
            &self.model.prefs.keybindings,
        ) else {
            return false;
        };
        self.dispatch(Command::Replay(id, command), window, cx)
    }
}

#[cfg(test)]
mod tests {
    use gpui::{Keystroke, Modifiers};

    use super::{replay_command, ReplayCommand, SEEK_FINE_STEP_S, SEEK_STEP_S};
    use crate::app::keybindings::{KeyCombo, Keybindings, ShortcutAction};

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
        let kb = Keybindings::default();
        assert_eq!(
            replay_command(&stroke("space", false, false, false), false, &kb),
            Some(ReplayCommand::TogglePlay)
        );
        assert_eq!(
            replay_command(&stroke("space", false, false, false), true, &kb),
            None
        );
        assert_eq!(
            replay_command(&stroke("k", false, false, false), false, &kb),
            Some(ReplayCommand::TogglePlay)
        );
        assert_eq!(
            replay_command(&stroke("k", false, true, false), false, &kb),
            None
        );
        assert_eq!(
            replay_command(&stroke(",", false, true, false), false, &kb),
            None
        );
        assert_eq!(
            replay_command(&stroke("j", false, false, false), true, &kb),
            Some(ReplayCommand::SeekBy(-SEEK_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("j", true, false, false), false, &kb),
            Some(ReplayCommand::SeekBy(-SEEK_FINE_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("l", false, false, false), false, &kb),
            Some(ReplayCommand::SeekBy(SEEK_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("l", true, false, false), false, &kb),
            Some(ReplayCommand::SeekBy(SEEK_FINE_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke(",", false, false, false), true, &kb),
            Some(ReplayCommand::StepSample { forward: false })
        );
        assert_eq!(
            replay_command(&stroke(".", false, false, false), true, &kb),
            Some(ReplayCommand::StepSample { forward: true })
        );
        assert_eq!(
            replay_command(&stroke("[", false, false, false), false, &kb),
            Some(ReplayCommand::StepSpeed { faster: false })
        );
        assert_eq!(
            replay_command(&stroke("]", false, false, false), false, &kb),
            Some(ReplayCommand::StepSpeed { faster: true })
        );
        assert_eq!(
            replay_command(&stroke("0", false, false, false), false, &kb),
            Some(ReplayCommand::JumpStart)
        );
        assert_eq!(
            replay_command(&stroke("end", false, false, false), false, &kb),
            Some(ReplayCommand::JumpEnd)
        );
        assert_eq!(
            replay_command(&stroke("space", false, false, true), false, &kb),
            None
        );
    }

    #[test]
    fn honors_custom_replay_keybindings() {
        let mut kb = Keybindings::default();
        kb.set(ShortcutAction::PlayPause, KeyCombo::parse("P").unwrap());
        kb.set(ShortcutAction::SeekBack, KeyCombo::parse("A").unwrap());

        assert_eq!(
            replay_command(&stroke("p", false, false, false), false, &kb),
            Some(ReplayCommand::TogglePlay)
        );
        assert_eq!(
            replay_command(&stroke("space", false, false, false), false, &kb),
            None
        );
        assert_eq!(
            replay_command(&stroke("a", false, false, false), false, &kb),
            Some(ReplayCommand::SeekBy(-SEEK_STEP_S))
        );
        assert_eq!(
            replay_command(&stroke("a", true, false, false), false, &kb),
            Some(ReplayCommand::SeekBy(-SEEK_FINE_STEP_S))
        );
    }
}
