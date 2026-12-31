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
                                    notices.push(Ok("Recording loaded"));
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
        for (id, error) in failed_replays {
            self.remove_tab(id);
            notices.push(Err(error.into()));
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
    }

    pub fn capture_active(&self, path: &Path) -> bool {
        self.tabs
            .iter()
            .any(|tab| self.capture_path(tab.id) == Some(path))
    }
}
