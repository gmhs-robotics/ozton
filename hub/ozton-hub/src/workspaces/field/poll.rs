use std::path::Path;

use super::{Data, Source, Workspace};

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

    pub fn poll(&mut self, root: Option<&Path>, dt: f64) -> Vec<Result<&'static str, String>> {
        let mut notices = Vec::new();
        if self.companion_project.as_deref() != root {
            self.stop_listener();
            self.pairing_code = None;
            self.companion_project = root.map(Path::to_path_buf);
        }
        let mut completed = Vec::new();
        let mut expired_cameras = Vec::new();
        let mut ports = self.occupied_ports(0);
        self.publishers = self
            .listener
            .as_ref()
            .map(|listener| listener.cameras())
            .unwrap_or_default();
        for tab in &mut self.tabs {
            match &mut tab.source {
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
                    if let Some(result) = sim.poll(root) {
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
                    } else if matches!(view.capture, super::camera::Capture::Recording)
                        && !self
                            .publishers
                            .get(&view.publisher)
                            .is_some_and(|camera| camera.active())
                    {
                        expired_cameras.push(tab.id);
                    }
                }
                Source::Replay { .. } => {}
            }
            match &tab.source {
                Source::Camera(view)
                    if matches!(view.capture, super::camera::Capture::Saving(_)) => {}
                Source::Camera(view) => {
                    tab.data = view.capture.started().then(|| {
                        Data::Camera(Box::new(
                            self.publishers
                                .get(&view.publisher)
                                .cloned()
                                .unwrap_or_default(),
                        ))
                    });
                }
                _ => tab.data = tab.telemetry().map(Data::Telemetry),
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
        for id in expired_cameras {
            self.close(id);
        }
        for (id, result) in completed {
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
        notices
    }

    pub(super) fn stop_listener(&mut self) {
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
        self.listener = None;
        self.publishers.clear();
    }

    pub fn publish(&self, robot_tags: Vec<ozton_analysis::project::RobotTag>) {
        if let Some(listener) = &self.listener {
            listener.publish(self.statuses(), robot_tags);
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

pub(crate) fn capture_name(kind: &str) -> String {
    use std::{
        sync::atomic::{AtomicU64, Ordering},
        time::{SystemTime, UNIX_EPOCH},
    };
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    format!(
        "{kind}-{stamp}-{}-{}.log",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    )
}
