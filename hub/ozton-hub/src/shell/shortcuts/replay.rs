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
