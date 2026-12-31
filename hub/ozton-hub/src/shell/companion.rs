use super::{
    commands::{Command, ReplayCommand},
    *,
};
use crate::{
    companion::Control,
    workspaces::field::{Data, Source},
};

impl Hub {
    pub(super) fn poll_phone(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        while let Some(pending) = self.model.field.listener().and_then(|l| l.next_control()) {
            if pending.reply.is_closed() {
                continue;
            }
            let accepted =
                !self.model.modal_open() && self.phone_replay(pending.command, window, cx);
            let _ = pending.reply.send(accepted);
        }
    }

    fn phone_replay(
        &mut self,
        action: Control,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        let id = match action {
            Control::Play { session }
            | Control::Pause { session }
            | Control::Seek { session, .. }
            | Control::Step { session, .. } => session,
            Control::Cancel { .. } => return false,
        };
        let Some(tab) = self.model.field.session_views().find_map(|(session, tab)| {
            (session == id && matches!(tab.source, Source::Replay { .. })).then_some(tab)
        }) else {
            return false;
        };
        let id = tab.id;
        let Some(Data::Telemetry(data)) = &tab.data else {
            return false;
        };
        let Some(recording) = data.session.as_ref() else {
            return false;
        };
        let command = match action {
            Control::Play { .. } if tab.replay.is_playing() => return true,
            Control::Pause { .. } if !tab.replay.is_playing() => return true,
            Control::Play { .. } | Control::Pause { .. } => {
                Command::Replay(id, ReplayCommand::TogglePlay)
            }
            Control::Step { forward, .. } => {
                Command::Replay(id, ReplayCommand::StepSample { forward })
            }
            Control::Seek { seconds, .. } if (0.0..=recording.duration).contains(&seconds) => {
                Command::SeekField(Some(id), seconds)
            }
            _ => return false,
        };
        self.dispatch(command, window, cx)
    }
}
