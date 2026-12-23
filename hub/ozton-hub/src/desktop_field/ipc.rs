use std::path::Path;

use super::{Data, Source};

impl crate::App {
    pub(crate) fn sync_ipc(&mut self) {
        use ozton_workspace::instance::{HubSnapshot, WorkspaceSummary};

        let Some(ipc) = self.ipc.as_ref() else { return };
        let selected = if self.page == crate::desktop_shell::Page::Field {
            self.field.active
        } else {
            self.field.last_replay
        };
        let tab = self.field.tabs.iter().find(|tab| Some(tab.id) == selected);
        let (mut open_log, mut session_index, mut session_count) = (None, 0, 0);
        let (mut live_active, mut live_connected, mut live_capture, mut live_pose) =
            (false, false, None, None);
        let (mut live_rows, mut live_bytes) = (0, 0);
        let mut cursor_s = 0.0;
        let mut active_session = None;
        if let Some(tab) = tab {
            cursor_s = tab.replay.t;
            if let Some(Data::Telemetry(data)) = &tab.data {
                active_session = data.session.clone();
                session_count = usize::from(active_session.is_some());
            }
            match &tab.source {
                Source::Usb(live) => {
                    live_active = live.active();
                    live_connected = live.connected();
                    live_capture = live.capture_path().map(Path::to_path_buf);
                    open_log = live_capture.clone();
                    live_pose = live.pose();
                    (live_rows, live_bytes) = live
                        .view()
                        .as_ref()
                        .map_or((0, 0), |view| (view.rows, view.bytes));
                }
                Source::Replay { run, index } => {
                    open_log = Some(run.path.clone());
                    session_index = *index;
                    session_count = run.sessions.len();
                }
                Source::Simulation(sim) => open_log = sim.capture_path().map(Path::to_path_buf),
                Source::Camera(camera) => {
                    open_log = self
                        .field
                        .publishers
                        .get(&camera.publisher)
                        .and_then(|camera| camera.recording_path())
                        .map(Path::to_path_buf);
                }
            }
        }
        let duration_s = active_session
            .as_ref()
            .map_or(0.0, |session| session.duration);
        let row_count = active_session.as_ref().map_or(0, |s| s.rows.len());
        let sig = format!(
            "{:?}|{:?}|{:?}|{}|{}|{}|{}|{}|{}|{:?}|{}|{}|{}",
            self.manifest,
            selected,
            open_log,
            self.page.label(),
            session_index,
            session_count,
            (cursor_s * 20.0).round(),
            duration_s,
            live_connected,
            live_pose,
            row_count,
            live_active,
            live_bytes,
        );
        if self.ipc_sig == sig {
            return;
        }
        self.ipc_sig = sig;
        ipc.update(HubSnapshot {
            summary: WorkspaceSummary {
                project_dir: self.root().map(Path::to_path_buf),
                project_name: self.project.as_ref().map(|p| p.name.clone()),
                active_page: self.page.label().to_owned(),
                open_log,
                session_index,
                session_count,
                cursor_s,
                duration_s,
                live_active,
                live_connected,
                live_capture,
                live_pose,
                live_rows,
                live_bytes,
            },
            active_session,
        });
    }
}
