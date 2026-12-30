//! Local field control shares the Controller's single serial port with USER_READ.
use std::time::{Duration, Instant};

use ozton_log::{CompetitionMode as Mode, CompetitionStatus, Packet, Value};
use ozton_simulator::competition::{MatchClock, MatchStage, MatchTiming};
use vex_v5_serial::{
    protocol::cdc2::controller::{
        CompetitionControlPacket, CompetitionControlPayload, CompetitionControlReplyPacket,
        MatchMode,
    },
    Connection,
};

use super::STALE_AFTER;
use crate::workspaces::field::competition::Action;

const COMMAND_TIMEOUT: Duration = Duration::from_millis(250);

fn packet(mode: Mode, seconds: u32) -> CompetitionControlPacket {
    CompetitionControlPacket::new(CompetitionControlPayload {
        match_mode: match mode {
            Mode::Disabled => MatchMode::Disabled,
            Mode::Autonomous => MatchMode::Auto,
            Mode::DriverControl => MatchMode::Driver,
        },
        match_time: seconds,
    })
}

pub(super) async fn send(
    serial: &mut impl Connection,
    mode: Mode,
    seconds: u32,
) -> Result<(), String> {
    // A mode change must never be replayed by a transport retry.
    tokio::time::timeout(COMMAND_TIMEOUT, async {
        serial
            .handshake::<CompetitionControlReplyPacket>(COMMAND_TIMEOUT, 0, packet(mode, seconds))
            .await
            .map_err(|error| error.to_string())?
            .payload
            .map_err(|error| format!("Controller rejected field control ({error})"))
    })
    .await
    .map_err(|_| "Controller did not acknowledge field control".to_owned())?
}

#[derive(Clone, Copy, Default)]
pub(super) struct Report {
    last_packet: Option<Instant>,
    mode: Option<Mode>,
}

impl Report {
    pub fn observe(&mut self, packet: &Packet, now: Instant) {
        if !self.fresh(now) {
            self.mode = None;
        }
        self.last_packet = Some(now);
        // Firmware emits competition status on transitions, not on every frame.
        if packet.kind() != CompetitionStatus::KIND {
            return;
        }
        let has = |key: &str, value: Value| packet.fields().any(|field| field == (key, value));
        if has("source", Value::Text("robot")) {
            self.mode = [Mode::Disabled, Mode::Autonomous, Mode::DriverControl]
                .into_iter()
                .find(|mode| has("mode", Value::Text(mode.name())));
        }
    }

    fn fresh(self, now: Instant) -> bool {
        self.last_packet
            .is_some_and(|last| now.saturating_duration_since(last) < STALE_AFTER)
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct Status {
    pub controller: bool,
    pub reported: Option<Mode>,
    pub accepted: Option<Mode>,
    pub pending: Option<Mode>,
    pub elapsed: Option<Duration>,
    pub uncertain: bool,
    pub clock: Option<MatchClock>,
}

#[derive(Default)]
pub(super) struct Control {
    pub controller: bool,
    pub report: Report,
    run: Option<Run>,
    pending: Option<Action>,
    sending: Option<Mode>,
    accepted: Option<(Mode, Instant)>,
    uncertain: bool,
}

struct Run {
    timing: MatchTiming,
    start: Instant,
    sent: Option<MatchStage>,
}

impl Run {
    fn clock(&self, now: Instant) -> Option<MatchClock> {
        self.timing
            .snapshot(now.saturating_duration_since(self.start).as_millis() as u64)
            .clock
    }
}

impl Control {
    pub fn status(&self, now: Instant) -> Status {
        Status {
            controller: self.controller,
            reported: self.report.mode.filter(|_| self.report.fresh(now)),
            pending: self
                .pending
                .map(|action| match action {
                    Action::Set(mode) => mode,
                    Action::Run(timing) => timing.snapshot(0).mode(),
                })
                .or(self.sending),
            clock: self.run.as_ref().and_then(|run| run.clock(now)),
            accepted: self.accepted.map(|(mode, _)| mode),
            elapsed: self
                .accepted
                .map(|(_, start)| now.saturating_duration_since(start)),
            uncertain: self.uncertain,
        }
    }

    pub fn request(&mut self, action: Action) -> bool {
        if self.controller {
            // A slow read must not build a queue of obsolete mode changes.
            self.pending = Some(action);
            self.run = None;
        }
        self.controller
    }

    pub fn engaged(&self) -> bool {
        self.pending.is_some()
            || self.sending.is_some()
            || self.accepted.is_some()
            || self.uncertain
    }

    pub fn due(&self, now: Instant) -> bool {
        self.pending.is_some()
            || self.run.as_ref().is_some_and(|run| {
                run.clock(now)
                    .is_some_and(|clock| Some(clock.stage) != run.sent)
            })
    }

    pub fn next(&mut self, now: Instant) -> Option<(Mode, u32)> {
        let manual = match self.pending.take() {
            Some(Action::Set(mode)) => Some(mode),
            Some(Action::Run(timing)) => {
                self.run = Some(Run {
                    timing,
                    start: now,
                    sent: None,
                });
                None
            }
            None => None,
        };
        let (mode, seconds) = if let Some(mode) = manual {
            (mode, 0)
        } else {
            let run = self.run.as_mut()?;
            let snapshot = run
                .timing
                .snapshot(now.saturating_duration_since(run.start).as_millis() as u64);
            let clock = snapshot.clock?;
            if Some(clock.stage) == run.sent {
                return None;
            }
            run.sent = Some(clock.stage);
            if clock.stage == MatchStage::Complete {
                self.run = None;
            }
            (
                snapshot.mode(),
                clock.remaining_ms.unwrap_or_default().div_ceil(1000) as u32,
            )
        };
        self.sending = Some(mode);
        self.accepted = None;
        Some((mode, seconds))
    }

    pub fn complete(&mut self, success: bool, now: Instant) {
        // ACKs don't echo the mode. After a timeout a late reply may belong to
        // an earlier request. Keep accepting operator input but don't claim an ACK.
        if !success && self.run.take().is_some() {
            self.pending.get_or_insert(Action::Set(Mode::Disabled));
        }
        self.uncertain |= !success;
        self.accepted = self
            .sending
            .take()
            .filter(|_| !self.uncertain)
            .map(|mode| (mode, now));
    }
}

#[cfg(test)]
mod tests {
    use vex_v5_serial::protocol::Encode;

    use super::*;

    fn controller() -> Control {
        Control {
            controller: true,
            ..Control::default()
        }
    }

    #[test]
    fn any_mode_can_be_first_and_unlimited_never_expires() {
        let now = Instant::now();
        for (mode, byte) in [
            (Mode::DriverControl, 8),
            (Mode::Autonomous, 10),
            (Mode::Disabled, 11),
        ] {
            let mut field = controller();
            assert_eq!(field.next(now), None);
            assert!(field.request(Action::Set(mode)));
            assert_eq!(field.next(now), Some((mode, 0)));
            field.complete(true, now);
            assert_eq!(field.status(now).accepted, Some(mode));
            assert_eq!(field.status(now).reported, None);
            assert!(!field.due(now + Duration::from_secs(86400)));
            let packet = packet(mode, 300);
            let mut bytes = vec![0; packet.size()];
            packet.encode(&mut bytes);
            assert_eq!(&bytes[4..12], &[0x58, 0xc1, 5, byte, 44, 1, 0, 0]);
        }
        let mut brain = Control::default();
        assert!(!brain.request(Action::Set(Mode::DriverControl)));
        assert_eq!(brain.next(now), None);
    }

    #[test]
    fn match_follows_phase_boundaries_once_without_robot_data() {
        let mut field = controller();
        let start = Instant::now();
        let timing = MatchTiming {
            ready_s: 3,
            autonomous_s: 15,
            intermission_s: 2,
            driver_s: 105,
        };
        field.request(Action::Run(timing));
        for (second, mode, duration) in [
            (0, Mode::Disabled, 3),
            (3, Mode::Autonomous, 15),
            (18, Mode::Disabled, 2),
            (20, Mode::DriverControl, 105),
            (125, Mode::Disabled, 0),
        ] {
            let now = start + Duration::from_secs(second);
            assert!(field.due(now));
            assert_eq!(field.next(now), Some((mode, duration)));
            field.complete(true, now);
            assert_eq!(field.next(now + Duration::from_millis(999)), None);
        }
        assert!(field
            .status(start + Duration::from_secs(126))
            .clock
            .is_none());
    }

    #[test]
    fn manual_change_cancels_sequence_and_supersedes_pending_commands() {
        let mut field = controller();
        let now = Instant::now();
        field.request(Action::Run(MatchTiming::default()));
        field.next(now);
        field.request(Action::Set(Mode::DriverControl));
        field.request(Action::Set(Mode::Disabled));
        field.complete(true, now);
        assert_eq!(field.next(now), Some((Mode::Disabled, 0)));
        field.complete(true, now);
        assert!(!field.due(now + Duration::from_secs(5)));
    }

    #[test]
    fn failed_transition_cancels_future_enables_and_late_ack_is_not_confirmation() {
        let mut field = controller();
        let start = Instant::now();
        field.request(Action::Run(MatchTiming::default()));
        field.next(start);
        field.complete(false, start);
        assert_eq!(field.next(start), Some((Mode::Disabled, 0)));
        field.complete(true, start);
        assert!(field.status(start).uncertain);
        assert_eq!(field.status(start).accepted, None);
        assert_eq!(field.next(start + Duration::from_secs(5)), None);
        assert!(field.request(Action::Set(Mode::DriverControl)));
    }
}
