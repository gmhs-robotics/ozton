use std::{
    collections::BTreeSet,
    path::{Path, PathBuf},
};

use super::{Data, Source, Workspace};
use crate::app::tasks::StreamPoll;

const MAX_BATCH_FAILURES_SHOWN: usize = 5;

pub(super) struct RecordingOpenBatch {
    total: usize,
    loaded: usize,
    pending: BTreeSet<u64>,
    failures: Vec<String>,
}

pub(crate) fn file_label(path: &Path) -> String {
    path.file_name()
        .unwrap_or(path.as_os_str())
        .to_string_lossy()
        .into_owned()
}

pub(crate) fn partition_recording_paths(paths: &[PathBuf]) -> (Vec<PathBuf>, Vec<String>) {
    let mut accepted = Vec::new();
    let mut rejected = Vec::new();
    for path in paths {
        if path.is_dir() {
            rejected.push(format!(
                "{}: Select a .log file inside this folder",
                file_label(path)
            ));
        } else if path
            .extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("log"))
        {
            accepted.push(path.clone());
        } else {
            rejected.push(format!(
                "{}: Only .log recordings can be opened",
                file_label(path)
            ));
        }
    }
    (accepted, rejected)
}

pub(crate) fn format_batch_summary(
    loaded: usize,
    total: usize,
    failures: &[String],
) -> Result<String, crate::HubError> {
    if failures.is_empty() {
        return Ok(if loaded == 1 {
            "Recording loaded".into()
        } else {
            format!("Opened {loaded} recordings")
        });
    }
    let header = if loaded == 0 {
        format!(
            "Could not open {} recording{}:",
            failures.len(),
            if failures.len() == 1 { "" } else { "s" }
        )
    } else {
        format!(
            "Opened {loaded} of {total} recordings, {} failed:",
            failures.len()
        )
    };
    let mut lines = Vec::with_capacity(failures.len().min(MAX_BATCH_FAILURES_SHOWN) + 2);
    lines.push(header);
    for failure in failures.iter().take(MAX_BATCH_FAILURES_SHOWN) {
        lines.push(format!("• {failure}"));
    }
    if failures.len() > MAX_BATCH_FAILURES_SHOWN {
        lines.push(format!(
            "• …and {} more",
            failures.len() - MAX_BATCH_FAILURES_SHOWN
        ));
    }
    Err(lines.join("\n").into())
}

impl Workspace {
    pub(crate) fn register_recording_batch(
        &mut self,
        total: usize,
        pending: BTreeSet<u64>,
        failures: Vec<String>,
    ) {
        if pending.is_empty() {
            if !failures.is_empty() {
                self.recording_batch_notices
                    .push(format_batch_summary(0, total, &failures));
            }
            return;
        }
        self.recording_batches.push(RecordingOpenBatch {
            total,
            loaded: 0,
            pending,
            failures,
        });
    }

    pub(crate) fn take_recording_batch_notices(&mut self) -> Vec<Result<String, crate::HubError>> {
        std::mem::take(&mut self.recording_batch_notices)
    }

    fn flush_finished_batches(&mut self) {
        let mut index = 0;
        while index < self.recording_batches.len() {
            if self.recording_batches[index].pending.is_empty() {
                let batch = self.recording_batches.remove(index);
                if batch.loaded > 0 || !batch.failures.is_empty() {
                    self.recording_batch_notices.push(format_batch_summary(
                        batch.loaded,
                        batch.total,
                        &batch.failures,
                    ));
                }
            } else {
                index += 1;
            }
        }
    }

    fn batch_tab_loaded(&mut self, id: u64) -> bool {
        let Some(batch) = self
            .recording_batches
            .iter_mut()
            .find(|batch| batch.pending.contains(&id))
        else {
            return false;
        };
        batch.pending.remove(&id);
        batch.loaded += 1;
        self.flush_finished_batches();
        true
    }

    fn batch_tab_failed(&mut self, id: u64, error: String) -> bool {
        let Some(batch) = self
            .recording_batches
            .iter_mut()
            .find(|batch| batch.pending.contains(&id))
        else {
            return false;
        };
        batch.pending.remove(&id);
        batch.failures.push(error);
        self.flush_finished_batches();
        true
    }

    pub(super) fn cancel_batch_tab(&mut self, id: u64) {
        if let Some(batch) = self
            .recording_batches
            .iter_mut()
            .find(|batch| batch.pending.contains(&id))
        {
            batch.pending.remove(&id);
            batch.total = batch.total.saturating_sub(1);
            self.flush_finished_batches();
        }
    }

    pub fn occupied_ports(&self, except: u64) -> Vec<String> {
        self.tabs
            .iter()
            .filter_map(|tab| match &tab.source {
                Source::Usb(live) if tab.id != except => live.active_port().map(str::to_owned),
                _ => None,
            })
            .collect()
    }

    pub fn poll(
        &mut self,
        root: Option<&Path>,
        dt: f64,
        draft: &ozton_simulator::behavior::Library,
    ) -> Vec<Result<&'static str, crate::HubError>> {
        let mut notices = Vec::new();
        if self.companion_project.as_deref() != root {
            self.stop_listener();
            self.hide_pairing_code();
            self.companion_project = root.map(Path::to_path_buf);
            self.checked_pairing = false;
        }
        self.restore_pairing();
        if self.pairing_code.is_some()
            && self
                .listener
                .as_ref()
                .is_some_and(|listener| !listener.inviting())
        {
            self.hide_pairing_code();
        }
        let mut completed = Vec::new();
        let mut mixed = Vec::new();
        let mut loaded_replays = Vec::new();
        let mut failed_replays = Vec::new();

        let mut ports = self.occupied_ports(0);
        match self.draft.as_mut() {
            Some(Source::Usb(live)) => {
                if let Some(result) = live.poll(root, &ports) {
                    notices.push(result);
                }
                if live.connected() {
                    if let Err(error) = self.commit_draft() {
                        notices.push(Err(error));
                    }
                    ports = self.occupied_ports(0);
                }
            }
            Some(Source::Simulation(sim)) => {
                if let Some(result) = sim.poll(root, draft) {
                    notices.push(result);
                }
            }
            _ => {}
        }
        self.publishers = self
            .listener
            .as_ref()
            .map(|listener| listener.cameras())
            .unwrap_or_default();
        let overview = self.active.filter(|&id| self.overview(id));
        let cameras: Vec<_> = self
            .tabs
            .iter()
            .filter(|tab| self.session_id(tab.id) == overview.and_then(|id| self.session_id(id)))
            .filter_map(|tab| {
                if let Source::Camera(view) = &tab.source {
                    Some(view.publisher.clone())
                } else {
                    None
                }
            })
            .collect();
        for tab in &mut self.tabs {
            match &mut tab.source {
                Source::Shared { .. } => continue,
                Source::Usb(live) => {
                    let before = live.active_port().map(str::to_owned);
                    if let Some(result) = live.poll(root, &ports) {
                        notices.push(result);
                    }
                    if !live.active() && self.closing.contains(&tab.id) {
                        completed.push(tab.id);
                    }
                    if let Some(port) = live.active_port() {
                        if before.is_none() {
                            ports.push(port.to_owned());
                        }
                    }
                }
                Source::Simulation(sim) => {
                    if let Some(result) = sim.poll(root, draft) {
                        notices.push(result);
                    }
                    if let Some(result) = sim.take_finished_run() {
                        notices.push(result.map(|()| "Simulation stopped"));
                        if self.closing.contains(&tab.id) {
                            completed.push(tab.id);
                        } else {
                            sim.reset_run();
                            tab.replay.reset_simulation();
                        }
                    }
                }
                Source::Camera(_) => {}
                Source::Replay { run, index, loader } => {
                    if let Some(stream) = loader.as_mut() {
                        match stream.poll() {
                            StreamPoll::None => {}
                            StreamPoll::Failed(error) => {
                                *loader = None;
                                failed_replays.push((tab.id, error));
                            }
                            StreamPoll::Updated {
                                run: next_run,
                                complete,
                            } => {
                                *run = next_run;
                                if *index >= run.sessions.len() {
                                    *index = 0;
                                }
                                let session = run.sessions.get(*index);
                                let has_rows = session.is_some_and(|s| !s.rows.is_empty());
                                let duration = session.map_or(0.0, |s| s.duration);
                                if has_rows {
                                    stream.received_data = true;
                                    if stream.autoplay && duration > 0.0 {
                                        tab.replay.play(duration);
                                        stream.autoplay = false;
                                    }
                                }
                                if complete {
                                    if run.sessions.first().is_some_and(|s| s.input.is_some()) {
                                        mixed.push((tab.id, run.clone()));
                                    }
                                    if stream.autoplay && duration > 0.0 {
                                        tab.replay.play(duration);
                                    }
                                    *loader = None;
                                    loaded_replays.push(tab.id);
                                }
                            }
                        }
                    }
                }
            }
            if let Source::Camera(view) = &mut tab.source {
                view.publishers = if Some(tab.id) == overview && cameras.len() > 1 {
                    cameras.clone()
                } else {
                    Vec::new()
                };
                view.fused_pose =
                    crate::companion::fusion::fuse_cameras(&self.publishers, &view.publishers);
                tab.data = self
                    .publishers
                    .get(&view.publisher)
                    .cloned()
                    .map(|camera| Data::Camera(Box::new(camera)));
            } else {
                tab.data = tab.telemetry().map(Data::Telemetry);
            }
            if Some(tab.id) == overview {
                if let (Source::Replay { run, .. }, Some(Data::Telemetry(data))) =
                    (&tab.source, &mut tab.data)
                {
                    if let Some(timeline) = &run.overview {
                        data.session = Some(timeline.clone());
                        data.report = None;
                    }
                }
            }
            if let Some(Data::Telemetry(data)) = &tab.data {
                if let Some(session) = data.scene_session(tab.replay.follow_live) {
                    tab.replay.advance(session.duration, data.streaming, dt);
                    if tab.replay.is_playing()
                        || Some(tab.id) == self.active
                        || tab.detached
                        || tab.pinned
                    {
                        tab.replay.brain_screen.update(session, tab.replay.t);
                    }
                }
            }
        }
        for (id, run) in mixed {
            self.reopen_inputs(id, run);
        }
        self.update_views(dt);
        self.update_estimates();
        for id in loaded_replays {
            if !self.batch_tab_loaded(id) {
                notices.push(Ok("Recording loaded"));
            }
        }
        for (id, error) in failed_replays {
            let batched = self.batch_tab_failed(id, error.clone());
            self.remove_tab(id);
            if !batched {
                notices.push(Err(error.into()));
            }
        }
        for id in completed {
            self.remove_tab(id);
        }
        self.poll_captures(&mut notices);
        if let Some(root) = root {
            self.auto_record(root, &mut notices);
        }
        notices
    }

    fn restore_pairing(&mut self) {
        use std::time::{Duration, Instant};
        if self.listener.is_some()
            || (self.checked_pairing
                && self
                    .retry_pairing
                    .is_none_or(|retry| Instant::now() < retry))
        {
            return;
        }
        self.checked_pairing = true;
        self.retry_pairing = None;
        match crate::companion::saved_listener() {
            Ok(Some(saved)) => {
                let address = saved.address;
                self.listen_address = address.to_string();
                self.offline_phones = saved.phones;
                if saved.paused {
                    return;
                }
                if let Err(error) = self.start_companion_listener() {
                    self.listener_error = format!("Waiting for {address} · {error}");
                    self.retry_pairing = Some(Instant::now() + Duration::from_secs(10));
                }
            }
            Ok(None) => {}
            Err(error) => self.listener_error = error.to_string(),
        }
    }

    pub(super) fn stop_listener(&mut self) {
        if let Some(listener) = self.listener.take() {
            self.offline_phones = listener.paired_phones().into_keys().collect();
        }
        self.publishers.clear();
    }

    pub fn publish(
        &mut self,
        geometry: &crate::geometry::Geometry,
        scenes: &mut crate::render3d::Scenes,
        effects: crate::render3d::Effects,
        robot_tags: Vec<ozton_analysis::project::RobotTag>,
    ) {
        if let Some(listener) = &self.listener {
            // Live streams sample their viewport independently of the UI thread.
            let now = std::time::Instant::now();
            if self.last_snapshot.is_some_and(|last| {
                now.duration_since(last)
                    < std::time::Duration::from_millis(
                        if self
                            .tabs
                            .iter()
                            .any(|t| t.replay.is_playing() || t.needs_live_frames())
                        {
                            if listener.has_motion_sessions() {
                                16
                            } else {
                                40
                            }
                        } else {
                            100
                        },
                    )
            }) {
                return;
            }
            self.last_snapshot = Some(now);
            let watching = listener.has_recent_status_poll();
            let robot = if watching {
                crate::companion::RobotView::new(geometry, effects, scenes)
            } else {
                None
            };
            listener.publish(robot, self.statuses(watching), robot_tags);
        }
    }

    pub fn companion_sync_status(&self) -> (bool, bool) {
        match &self.listener {
            Some(listener) => (true, listener.has_recent_status_poll()),
            None => (false, false),
        }
    }

    pub fn opened_path(&self, path: &Path) -> bool {
        self.tabs
            .iter()
            .any(|tab| matches!(&tab.source, Source::Replay { run, .. } if run.path == path))
    }

    pub fn close_recordings_at(&mut self, path: &Path) {
        let ids: Vec<_> = self
            .tabs
            .iter()
            .filter_map(|tab| match &tab.source {
                Source::Replay { run, .. } if run.path == path => Some(tab.id),
                _ => None,
            })
            .collect();
        for id in ids {
            self.close(id);
        }
    }

    pub fn reset_project(&mut self) {
        let ids: Vec<_> = self.tabs.iter().map(|tab| tab.id).collect();
        for id in ids {
            self.close(id);
        }
        self.pending_recordings.clear();
        self.recording_batches.clear();
        self.recording_batch_notices.clear();
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::*;
    use crate::App;

    fn write_valid_log(path: &Path, stamp_us: u64) {
        let mut bytes = ozton_log::FILE_HEADER.to_vec();
        let mut packet = Vec::new();
        ozton_log::encode(
            &mut packet,
            "PING",
            Some(Duration::from_micros(stamp_us)),
            [("value", ozton_log::Value::Unsigned(stamp_us))],
        )
        .unwrap();
        bytes.extend_from_slice(&packet);
        std::fs::write(path, bytes).unwrap();
    }

    fn wait_for_replays(app: &mut App) {
        let deadline = Instant::now() + Duration::from_secs(5);
        while app.field.tabs.iter().any(|tab| tab.is_loading()) {
            assert!(Instant::now() < deadline, "timed out waiting for replays");
            app.poll(0.0);
            std::thread::yield_now();
        }
        app.poll(0.0);
    }

    #[test]
    fn partition_recording_paths_accepts_logs_and_rejects_folders_and_other_files() {
        let dir = tempfile::tempdir().unwrap();
        let good_lower = dir.path().join("alpha.log");
        let good_upper = dir.path().join("BETA.LOG");
        let bad_ext = dir.path().join("notes.txt");
        let folder = dir.path().join("nested.log");
        std::fs::write(&good_lower, b"").unwrap();
        std::fs::write(&good_upper, b"").unwrap();
        std::fs::write(&bad_ext, b"").unwrap();
        std::fs::create_dir(&folder).unwrap();

        let (accepted, rejected) =
            partition_recording_paths(&[good_lower.clone(), folder, bad_ext, good_upper.clone()]);
        assert_eq!(accepted, vec![good_lower, good_upper]);
        assert_eq!(rejected.len(), 2);
        assert!(rejected[0].contains("nested.log"));
        assert!(rejected[0].contains("inside this folder"));
        assert!(rejected[1].contains("notes.txt"));
        assert!(rejected[1].contains("Only .log"));
    }

    #[test]
    fn format_batch_summary_reports_success_partial_and_truncation() {
        assert_eq!(format_batch_summary(1, 1, &[]).unwrap(), "Recording loaded");
        assert_eq!(
            format_batch_summary(3, 3, &[]).unwrap(),
            "Opened 3 recordings"
        );
        let partial =
            format_batch_summary(2, 3, &["corrupt.log: No complete records found".into()])
                .unwrap_err()
                .to_string();
        assert!(partial.starts_with("Opened 2 of 3 recordings, 1 failed:"));
        assert!(partial.contains("corrupt.log"));

        let many: Vec<String> = (1..=7).map(|i| format!("bad{i}.log: boom")).collect();
        let all_failed = format_batch_summary(0, 7, &many).unwrap_err().to_string();
        assert!(all_failed.starts_with("Could not open 7 recordings:"));
        assert!(all_failed.contains("bad1.log"));
        assert!(all_failed.contains("bad5.log"));
        assert!(!all_failed.contains("bad6.log"));
        assert!(all_failed.contains("…and 2 more"));
    }

    #[test]
    fn opening_multiple_recordings_creates_independent_sessions_and_preserves_existing_state() {
        let dir = tempfile::tempdir().unwrap();
        let first = dir.path().join("first.log");
        let second = dir.path().join("second.log");
        let third = dir.path().join("third.log");
        write_valid_log(&first, 10_000);
        write_valid_log(&second, 20_000);
        write_valid_log(&third, 30_000);

        let mut app = App::default();
        let live_id = app.field.add(Source::Simulation(Box::default()));
        let live_session = app.field.session_id(live_id).unwrap();

        let opened = app.open_recordings(
            vec![first.clone(), second.clone(), third.clone()],
            Vec::new(),
        );
        assert_eq!(opened, 3);
        assert!(app.page == crate::shell::Page::Field);
        wait_for_replays(&mut app);

        let sessions: Vec<_> = app.field.session_views().collect();
        assert_eq!(sessions.len(), 4);
        assert!(sessions
            .iter()
            .any(|(id, tab)| *id == live_session && tab.id == live_id));

        let mut replay_sessions = BTreeSet::new();
        let mut replay_paths = BTreeSet::new();
        for expected in [&first, &second, &third] {
            let expected = expected.canonicalize().unwrap();
            let (session_id, tab) = sessions
                .iter()
                .find(|(_, tab)| tab.recording_path() == Some(expected.as_path()))
                .expect("recording should remain open in its own session");
            assert_ne!(*session_id, live_session);
            replay_sessions.insert(*session_id);
            replay_paths.insert(tab.recording_path().unwrap().to_path_buf());
        }
        assert_eq!(replay_sessions.len(), 3);
        assert_eq!(replay_paths.len(), 3);
        assert!(app
            .feedback
            .active_toasts()
            .iter()
            .any(|(_, text, kind)| *text == "Opened 3 recordings"
                && *kind == crate::app::feedback::NoticeKind::Success));
        assert!(!app.feedback.has_error());
    }

    #[test]
    fn partial_success_keeps_valid_sessions_and_reports_invalid_and_corrupt_files() {
        let dir = tempfile::tempdir().unwrap();
        let valid = dir.path().join("valid.log");
        let corrupt = dir.path().join("corrupt.log");
        let missing = dir.path().join("missing.log");
        write_valid_log(&valid, 10_000);
        std::fs::write(&corrupt, b"not-an-ozlog").unwrap();

        let mut app = App::default();
        let (accepted, rejected) = partition_recording_paths(&[
            valid.clone(),
            corrupt.clone(),
            missing.clone(),
            dir.path().join("notes.txt"),
        ]);
        let opened = app.open_recordings(accepted, rejected);
        assert_eq!(opened, 3);
        wait_for_replays(&mut app);

        let valid_canon = valid.canonicalize().unwrap();
        assert_eq!(app.field.tabs.len(), 1);
        assert_eq!(
            app.field.tabs[0].recording_path(),
            Some(valid_canon.as_path())
        );
        let error = app
            .feedback
            .last_error()
            .expect("expected partial-success error");
        assert!(
            error.starts_with("Opened 1 of 4 recordings, 3 failed:"),
            "{error}"
        );
        assert!(error.contains("notes.txt"), "{error}");
        assert!(error.contains("corrupt.log"), "{error}");
        assert!(error.contains("missing.log"), "{error}");
    }

    #[test]
    fn single_open_and_all_rejected_preserve_existing_behavior() {
        let dir = tempfile::tempdir().unwrap();
        let single = dir.path().join("single.log");
        write_valid_log(&single, 10_000);

        let mut app = App::default();
        assert_eq!(app.open_recordings(vec![single.clone()], Vec::new()), 1);
        wait_for_replays(&mut app);
        assert_eq!(app.field.tabs.len(), 1);
        assert!(!app.feedback.has_error());

        let mut app = App {
            page: crate::shell::Page::Robot,
            ..Default::default()
        };
        let (accepted, rejected) = partition_recording_paths(&[dir.path().join("readme.md")]);
        assert_eq!(app.open_recordings(accepted, rejected), 0);
        assert!(app.page == crate::shell::Page::Robot);
        let error = app.feedback.last_error().expect("expected rejection error");
        assert!(error.starts_with("Could not open 1 recording:"), "{error}");
        assert!(error.contains("readme.md"), "{error}");
    }

    #[test]
    fn closing_a_loading_batch_tab_cancels_only_that_entry() {
        let mut field = Workspace::default();
        let a = field.add(Source::Replay {
            run: std::sync::Arc::new(crate::app::tasks::Loaded::placeholder("a.log".into())),
            index: 0,
            loader: None,
        });
        let b = field.add(Source::Replay {
            run: std::sync::Arc::new(crate::app::tasks::Loaded::placeholder("b.log".into())),
            index: 0,
            loader: None,
        });
        field.register_recording_batch(2, BTreeSet::from([a, b]), Vec::new());
        field.close(a);
        assert!(field.take_recording_batch_notices().is_empty());
        assert!(field.batch_tab_loaded(b));
        let notices = field.take_recording_batch_notices();
        assert_eq!(notices.len(), 1);
        assert_eq!(notices[0].as_ref().unwrap(), "Recording loaded");
    }

    #[test]
    fn closing_all_loading_batch_tabs_emits_no_notice() {
        let mut field = Workspace::default();
        let a = field.add(Source::Replay {
            run: std::sync::Arc::new(crate::app::tasks::Loaded::placeholder("a.log".into())),
            index: 0,
            loader: None,
        });
        field.register_recording_batch(1, BTreeSet::from([a]), Vec::new());
        field.close(a);
        assert!(field.take_recording_batch_notices().is_empty());
    }
}
