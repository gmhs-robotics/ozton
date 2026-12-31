use std::path::Path;

use super::{Data, Source, Workspace};
use crate::app::tasks::StreamPoll;

impl Workspace {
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
        let mut failed_replays = Vec::new();
        let mut expired_cameras = Vec::new();
        let mut ports = self.occupied_ports(0);
        self.publishers = self
            .listener
            .as_ref()
            .map(|listener| listener.cameras())
            .unwrap_or_default();
        if let Some(result) = self.devices.poll_combined() {
            match result {
                Ok(path) => {
                    self.pending_recordings.push_back(path);
                    notices.push(Ok("Fused multi-iPhone recording saved"));
                }
                Err(error) => notices.push(Err(error)),
            }
        }
        for tab in &mut self.tabs {
            match &mut tab.source {
                Source::Shared { .. } => continue,
                Source::Usb(live) => {
                    let before = live.active_port().map(str::to_owned);
                    if let Some(result) = live.poll(root, &ports) {
                        notices.push(result);
                    }
                    if let Some(path) = live.take_review() {
                        completed.push((tab.id, Ok(path.is_file().then_some(path))));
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
                    if let Some(result) = sim.take_finished_capture() {
                        if std::mem::take(&mut sim.return_to_setup) {
                            sim.reset_run();
                            tab.replay.reset_simulation();
                            notices.push(result.map(|_| "Recording saved"));
                        } else {
                            completed.push((tab.id, result.map(Some)));
                        }
                    }
                }
                Source::Camera(view) => {
                    if let Some(result) = view.capture.poll() {
                        completed.push((tab.id, result));
                    } else if !view.is_combined()
                        && matches!(view.capture, super::camera::Capture::Recording)
                        && !self
                            .publishers
                            .get(&view.publisher)
                            .is_some_and(|camera| camera.active())
                    {
                        expired_cameras.push(tab.id);
                    }
                }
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
                                    notices.push(Ok("Recording loaded"));
                                }
                            }
                        }
                    }
                }
            }
            if let Source::Camera(view) = &mut tab.source {
                if !matches!(view.capture, super::camera::Capture::Saving(_)) {
                    if view.is_combined() {
                        view.fused_pose = crate::companion::fusion::fuse_cameras(
                            &self.publishers,
                            &view.publishers,
                        );
                        let primary = view
                            .publishers
                            .iter()
                            .filter_map(|id| self.publishers.get(id))
                            .find(|cam| cam.active())
                            .cloned()
                            .unwrap_or_default();
                        tab.data = Some(Data::Camera(Box::new(primary)));
                    } else {
                        view.fused_pose = None;
                        let live_preview = !view.publisher.is_empty()
                            && self.publishers.contains_key(&view.publisher);
                        tab.data = (view.capture.started() || live_preview).then(|| {
                            Data::Camera(Box::new(
                                self.publishers
                                    .get(&view.publisher)
                                    .cloned()
                                    .unwrap_or_default(),
                            ))
                        });
                    }
                }
            } else {
                tab.data = tab.telemetry().map(Data::Telemetry);
            }
            if let (Source::Camera(view), Some(Data::Camera(camera))) = (&mut tab.source, &tab.data)
            {
                view.path = camera.recording_path().map(Path::to_owned);
                if view.capture.started() && !view.raw_preview {
                    if let Some(session) = camera.recording_session() {
                        tab.data = Some(Data::Telemetry(super::Telemetry::camera(session)));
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
        for id in expired_cameras {
            self.close(id);
        }
        for (id, error) in failed_replays {
            self.remove_tab(id);
            notices.push(Err(error.into()));
        }
        for (id, result) in completed {
            if let Ok(Some(path)) = &result {
                if self.review_in_place(id, path) {
                    notices.push(Ok("Recording saved"));
                    continue;
                }
            }
            self.remove_tab(id);
            match result {
                Ok(Some(path)) => {
                    self.pending_recordings.push_back(path);
                    notices.push(Ok("Recording saved"));
                }
                Ok(None) => {}
                Err(error) => notices.push(Err(error)),
            }
        }
        self.poll_captures(&mut notices);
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
        self.finish_phone_captures();
        let cameras: Vec<_> = self
            .tabs
            .iter()
            .filter_map(|tab| match &tab.source {
                Source::Camera(view) if view.capture.started() => Some(tab.id),
                _ => None,
            })
            .collect();
        for id in cameras {
            self.close(id);
        }
        if let Some(listener) = self.listener.take() {
            self.offline_phones = listener.paired_phones().into_keys().collect();
        }
        self.publishers.clear();
        self.devices.reset_capture();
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
        let ids: Vec<_> = self
            .tabs
            .iter()
            .filter(|tab| !matches!(tab.source, Source::Camera(_)))
            .map(|tab| tab.id)
            .collect();
        for id in ids {
            self.close(id);
        }
        self.pending_recordings.clear();
    }

    pub fn capture_active(&self, path: &Path) -> bool {
        self.tabs.iter().any(|tab| {
            tab.capture_active(path)
                || matches!(&tab.data, Some(Data::Camera(camera)) if camera.recording_path() == Some(path))
        })
            || self
                .publishers
                .values()
                .any(|camera| camera.recording_path() == Some(path))
    }
}
