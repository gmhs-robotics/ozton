use super::*;
#[derive(Default)]
pub(crate) struct Keys {
    pub active: bool,
    pub typing: bool,
    pub modifiers: Modifiers,
    pub(super) pressed: HashSet<String>,
}
impl Keys {
    pub fn key_down(&self, key: &str) -> bool {
        self.pressed.contains(key)
    }
}

impl Hub {
    pub(super) fn release_pad(&mut self, _: &MouseUpEvent, _: &mut Window, cx: &mut Context<Self>) {
        for v in self.views.values_mut() {
            v.drag = None;
            v.cube_drag = None;
        }
        if self.fields.held.take().is_some() {
            cx.notify();
        }
    }
    pub(super) fn key(&mut self, e: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        let k = &e.keystroke;
        let m = &mut self.model;
        if k.key == "escape" {
            self.menu = None;
            m.command = None;
            m.show_new = false;
            self.focus.focus(window, cx);
        }
        if !self.focus.is_focused(window) || m.modal_open() {
            return;
        }
        self.keys.pressed.insert(k.key.clone());
        self.keys.modifiers = k.modifiers;
        if !e.is_held {
            match (k.modifiers.control || k.modifiers.platform, k.key.as_str()) {
                (false, "f1") | (true, "p" | "k") => m.open_quick_actions(),
                (true, "o") if !m.recordings.busy() => m.open_recording(),
                (true, "q" | "w") => m.request_close(),
                (false, "f5") if m.project.is_some() => m.run_recording(),
                (true, "b") if k.modifiers.shift && m.build_blocked().is_none() => m.start_build(),
                (true, "u")
                    if k.modifiers.shift
                        && m.page == Page::Deploy
                        && m.pipeline_blocked().is_none() =>
                {
                    m.start_upload()
                }
                (true, "r")
                    if k.modifiers.shift
                        && m.page == Page::Deploy
                        && m.pipeline_blocked().is_none() =>
                {
                    m.start_run()
                }
                (false, "home") => {
                    let id = if m.page == Page::Robot {
                        0
                    } else {
                        m.field.active.unwrap_or(0)
                    };
                    if let Some(r) = m.replay(id) {
                        r.reset_camera();
                    }
                    if let Some(v) = self.views.get_mut(&id) {
                        v.dirty = true;
                    }
                }
                (false, "space") if m.page == Page::Field => {
                    if let Some(tab) = m.field.active.and_then(|id| m.field.tab_mut(id)) {
                        if let (Source::Replay { .. }, Some(Data::Telemetry(data))) =
                            (&tab.source, &tab.data)
                        {
                            if let Some(s) = &data.session {
                                tab.replay.transport(s.duration);
                            }
                        }
                    }
                }
                (true, "s") if m.dirty => {
                    m.save();
                }
                (true, "`") => m.terminal.toggle(),
                _ => {}
            }
        }
        cx.notify();
    }
}
