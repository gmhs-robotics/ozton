use std::path::Path;

use super::{Data, Source};

impl crate::App {
    pub(crate) fn sync_ipc(&mut self) {
        use ozton_workspace::instance::{HubSnapshot, WorkspaceSummary};

        let Some(ipc) = self.ipc.as_ref() else { return };
        let selected = if self.page == crate::shell::Page::Field {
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
            let owner = self
                .field
                .tabs
                .iter()
                .find(|t| t.input == tab.input && !matches!(t.source, Source::Shared { .. }))
                .unwrap_or(tab);
            match &owner.source {
                Source::Shared { .. } => {}
                Source::Usb(live) => {
                    live_active = live.active();
                    live_connected = live.connected();
                    live_capture = self.field.capture_path(owner.id).map(Path::to_path_buf);
                    open_log = live_capture.clone();
                    live_pose = live.pose();
                    (live_rows, live_bytes) = live
                        .view()
                        .as_ref()
                        .map_or((0, 0), |view| (view.rows, view.bytes));
                }
                Source::Replay { run, index, .. } => {
                    open_log = Some(run.path.clone());
                    session_index = *index;
                    session_count = run.sessions.len();
                }
                _ => {
                    open_log = self.field.capture_path(owner.id).map(Path::to_path_buf);
                    live_active = owner.connected();
                    live_connected = live_active;
                    live_capture = open_log.clone();
                    if let Some(Data::Camera(camera)) = &owner.data {
                        active_session = camera.history();
                    }
                }
            }
        }
        let duration_s = active_session
            .as_ref()
            .map_or(0.0, |session| session.duration);
        use serde_json::json;
        let field = &self.field;
        let sessions:Vec<_>=field.session_views().map(|(id,primary)|{
            let inputs:Vec<_>=field.tabs.iter().filter(|source|field.session_id(source.id)==Some(id)).filter_map(|source|{
                let provider=source.source.provider()?;
                Some(json!({"id":source.id,"title":source.title(),"kind":provider.label,"recordable":provider.claims.recordable,
                  "connected":source.connected(),"field_control":source.source.has_field_control(),
                  "remote_field_control":source.source.remote_control(),"robot":provider.claims.robot}))
            }).collect();
            let estimate=primary.replay.estimate.borrow();
            let recording=field.recording_status(primary.id);
            json!({"id":id,"sources":inputs,"layout":primary.replay.field_layout(),"layout_locked":field.layout_locked(id),
                "field_objects_observed":field.supplies_field_objects(id),"estimate_physics":estimate.enabled,"physics_status":estimate.issue,
                "field_control":!field.live_targets(primary.id).is_empty(),
                "recording":recording.is_some_and(|(_,on,_)|on),"recording_status":recording.map(|(status,_,_)|status.label()),
                "can_record":recording.is_some_and(|(_,_,ready)|ready) && self.project.is_some(),
                "log":primary.recording_path().or_else(||field.capture_path(primary.id))})
        }).collect();
        let active = field.active.and_then(|view| field.session_id(view));
        let phones = field
            .publishers()
            .iter()
            .filter_map(|(name, camera)| camera.active().then_some(name))
            .collect::<Vec<_>>();
        let devices = if let Some(Source::Usb(live)) = &field.draft {
            live.devices()
        } else {
            Vec::new()
        };
        let fit = &self.calibration.fit;
        let field = json!({"sessions":sessions,"active_session":active,"active_source":field.active.filter(|view|!field.overview(*view)),
            "publishers":phones,"usb_devices":devices,"calibration":{"busy":self.calibration.job.is_some(),"sessions":fit.sessions,"issues":fit.issues,
                "report":fit.report.as_ref().map(|report|json!({"sections":report.sections,"profile":report.profile}))}});
        ipc.update(HubSnapshot {
            summary: WorkspaceSummary {
                field,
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
