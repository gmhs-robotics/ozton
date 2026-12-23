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
            self.listener = None;
            self.pairing_code = None;
            self.companion_project = root.map(Path::to_path_buf);
        }
        let mut closed = Vec::new();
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
                        self.pending_recordings.push_back(path);
                    }
                    if let Some(port) = live.active_port() {
                        if before.is_none() {
                            ports.push(port.to_owned());
                        }
                    } else if tab.closing {
                        closed.push(tab.id);
                    }
                }
                Source::Simulation(sim) => {
                    if let Some(result) = sim.poll(root) {
                        notices.push(result);
                    }
                }
                _ => {}
            }
            tab.data = if let Source::Camera(view) = &mut tab.source {
                let camera = self
                    .publishers
                    .get(&view.publisher)
                    .cloned()
                    .unwrap_or_default();
                Some(Data::Camera(Box::new(camera)))
            } else {
                tab.telemetry().map(Data::Telemetry)
            };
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
        for id in closed {
            self.close(id);
        }
        notices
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
        self.tabs.iter().any(|tab| tab.capture_active(path))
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
