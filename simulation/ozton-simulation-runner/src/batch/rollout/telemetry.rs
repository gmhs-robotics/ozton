use ozton_analysis::route::History;

use super::*;

// Keep recording physics for settling after a terminal event. This interval
// belongs to observation, never to the callback deadline.
const SETTLING_US: u64 = 250_000;

// Detailed contacts and concurrent jobs can take several real seconds per
// simulated second. Only an advancing physics clock proves the child is alive.
struct ClockWatch {
    latest_us: Option<u64>,
    advanced: Instant,
}

impl ClockWatch {
    fn observe(&mut self, time_us: u64, now: Instant) {
        if self.latest_us.is_none_or(|previous| time_us > previous) {
            self.latest_us = Some(time_us);
            self.advanced = now;
        }
    }

    fn stalled(&self, now: Instant) -> bool {
        now.duration_since(self.advanced) >= Duration::from_secs(15)
    }
}

#[test]
fn slow_physics_keeps_running_but_a_frozen_clock_times_out() {
    let start = Instant::now();
    let mut clock = ClockWatch {
        latest_us: None,
        advanced: start,
    };
    assert!(clock.stalled(start + Duration::from_secs(15)));
    for second in 0..=8 {
        let now = start + Duration::from_secs(second * 4);
        assert!(!clock.stalled(now));
        clock.observe(second * 1_000_000, now);
    }
    clock.observe(8_000_000, start + Duration::from_secs(40));
    clock.observe(7_000_000, start + Duration::from_secs(46));
    assert!(clock.stalled(start + Duration::from_secs(47)));
}

#[derive(Default)]
pub(super) struct Capture {
    pub truth: Vec<TruthSnapshot>,
    pub latest_score: Option<ScoreRecord>,
    pub expects_route: bool,
    pub completed_event: Option<String>,
    pub execution_s: Option<f64>,
    pub stopped_event: Option<String>,
    pub selected: bool,
    pub draft_ready: bool,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn receive(
    req: &SingleRolloutRequest<'_>,
    stream: &mut ozton_simulator::local_socket::UnixStream,
    mut output: ozton_simulator::launch::Output,
    mut receiver: Decoder,
    rows: &mut Vec<log::Row>,
    log_writer: &mut Option<log::RecordingFile>,
    monitor: Option<&jobs::live::Monitor<'_>>,
    mode: RunMode,
    draft_start: Option<ozton_simulator::launch::Start>,
    start: Instant,
    duration: Duration,
) -> std::io::Result<Capture> {
    let cancelled = || monitor.is_some_and(|m| m.cancel.is_cancelled());
    let mut frames = FrameDecoder::with_capacity(16_384);
    let mut tmp = [0u8; 16_384];
    let mut truth = Vec::<TruthSnapshot>::with_capacity(2048);
    let mut latest_score: Option<ScoreRecord> = None;
    let mut history = History::default();
    let bound = monitor.is_some_and(|m| m.binding.is_some());
    let mut stopped_event: Option<String> = None;
    let mut finish_us = None;
    use crate::recording::{SceneDecoder, SceneFrame};
    let mut scene = SceneDecoder::default();
    let mut capture_result = Ok(());
    let mut sampler = jobs::live::Sampler::default();
    let mut draft_ready = false;

    let mut clock = ClockWatch {
        latest_us: None,
        advanced: start,
    };
    let horizon_us = duration.as_micros();

    'capture: loop {
        if cancelled() {
            let quit_frame = encode_frame(CMD_QUIT, &[]);
            let _ = stream.write_all(&quit_frame);
            break;
        }

        if clock.stalled(Instant::now()) {
            stopped_event.get_or_insert_with(|| {
                "Simulation clock stalled for 15 seconds on the host".to_owned()
            });
            break;
        }
        match stream.read(&mut tmp) {
            Ok(0) => {
                capture_result = capture_result.and(frames.finish());
                break;
            }
            Ok(n) => frames.push(&tmp[..n]),
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => {
                capture_result = capture_result.and(Err(e));
                break;
            }
        }

        while let Some((kind, body)) = frames.next_telemetry()? {
            match kind {
                ozton_simulator::protocol::MSG_BEHAVIOR_DRAFT_READY if body.is_empty() => {
                    draft_ready = true;
                }
                ozton_simulator::protocol::MSG_LIVE_SCENE => {
                    if let Some(m) = monitor
                        && let Some(scene) = ozton_simulator::protocol::LiveScene::decode(body)
                    {
                        (m.sample)(scene.truth, Some(std::sync::Arc::new(scene)));
                    }
                }
                MSG_OZLOG | ozton_simulator::protocol::MSG_STDOUT => {
                    let mut consume = |bytes: &[u8]| {
                        receiver.push(bytes);
                        for packet in receiver.by_ref() {
                            let bytes = packet.bytes();
                            if let Some(w) = log_writer.as_mut()
                                && capture_result.is_ok()
                            {
                                capture_result = w.append(bytes);
                            }
                            let row = log::Row::from_packet(&packet, rows.len() + 1);
                            let terminal = history
                                .observe(rows.len(), &row)
                                .filter(|run| !bound || run.label == req.route)
                                .and_then(|run| run.terminal);
                            let stop = match terminal {
                                Some(RouteEvent::Failed) => true,
                                Some(RouteEvent::Aborted | RouteEvent::Unknown) => {
                                    matches!(mode, RunMode::Autonomous)
                                }
                                _ => false,
                            };
                            let fault = (row.kind == "EVENT")
                                .then(|| row.label("message").or_else(|| row.label("text")))
                                .flatten()
                                .filter(|text| {
                                    text.starts_with("Fault ")
                                        || text.starts_with("Control fault (")
                                });
                            if let Some(message) = fault {
                                stopped_event.get_or_insert_with(|| message.to_owned());
                            } else if stop {
                                let message = row
                                    .label("reason")
                                    .or_else(|| RouteEvent::read(&row).map(|m| m.raw))
                                    .unwrap_or("Unknown route outcome");
                                stopped_event.get_or_insert_with(|| message.to_owned());
                            }
                            if (stop
                                || fault.is_some()
                                || (terminal == Some(RouteEvent::Completed)
                                    && matches!(mode, RunMode::Autonomous)))
                                && let Some(time_us) = row.timestamp_us
                            {
                                finish_us.get_or_insert(time_us.saturating_add(SETTLING_US));
                            }
                            rows.push(row);
                        }
                    };
                    if kind == MSG_OZLOG {
                        consume(body);
                    } else if let Err(error) = output.read_until(body, consume) {
                        capture_result = capture_result.and(Err(error));
                        break 'capture;
                    }
                }
                _ => {
                    if log_writer.is_none()
                        && !matches!(
                            kind,
                            MSG_TRUTH | MSG_SCORE | ozton_simulator::protocol::MSG_OBSERVATIONS
                        )
                    {
                        continue;
                    }
                    let Some(group) = scene.receive(kind, body)? else {
                        if kind == MSG_SCORE {
                            latest_score = None;
                        }
                        continue;
                    };
                    if let Some(SceneFrame::Truth(snap)) = &group.frame {
                        clock.observe(snap.time_us, Instant::now());
                        // Let the SDK deliver its final events and score at the horizon,
                        // but bound older children that ignore the requested duration.
                        if u128::from(snap.time_us) > horizon_us {
                            break 'capture;
                        }
                        if draft_start.is_some() && !draft_ready {
                            break 'capture;
                        }
                        // End on a fixed simulation timestamp, independent of CPU speed
                        // and the number of frames returned by each socket read.
                        if finish_us.is_some_and(|end| snap.time_us >= end) {
                            let _ = stream.write_all(&encode_frame(CMD_QUIT, &[]));
                            break 'capture;
                        }
                        if let Some(m) = monitor {
                            sampler.tick(*snap, m, stream);
                        }
                        truth.push(*snap);
                    }
                    if let Some(writer) = log_writer.as_mut() {
                        capture_result = capture_result.and_then(|()| writer.append(group.records));
                    }
                    if let Some(SceneFrame::Score(score)) = group.frame {
                        latest_score = Some(score);
                    }
                }
            }
        }
    }

    capture_result?;
    let run = history
        .runs
        .iter()
        .find(|r| r.start.is_some() && (!bound || r.label == req.route));
    Ok(Capture {
        truth,
        latest_score,
        expects_route: history.required || !history.runs.is_empty(),
        completed_event: run
            .filter(|r| r.terminal == Some(RouteEvent::Completed))
            .map(|r| r.outcome(rows).to_owned()),
        execution_s: run.and_then(|r| r.duration_s(rows)),
        stopped_event,
        selected: run.is_some(),
        draft_ready,
    })
}
