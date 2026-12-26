use std::sync::Arc;

use gpui::Context;

use super::{
    console_model::{build_console_entries, ConsoleEntry},
    profiler_model::{detect_auton_faults, extract_profile_rows, AutonFault, ProfileStageRow},
    trace_model::{extract_trace, TraceAnalysis},
    TechInspectorWindow,
};
use crate::log::Session;

pub(super) struct SessionAnalysis {
    tab: Option<u64>,
    pub(super) session: Arc<Session>,
    pub(super) trace: TraceAnalysis,
    pub(super) profile: Vec<ProfileStageRow>,
    pub(super) faults: Vec<AutonFault>,
    pub(super) console: Arc<Vec<ConsoleEntry>>,
}

impl SessionAnalysis {
    fn compute(tab: Option<u64>, session: Arc<Session>) -> Self {
        Self {
            tab,
            trace: extract_trace(&session),
            profile: extract_profile_rows(&session),
            faults: detect_auton_faults(&session),
            console: Arc::new(build_console_entries(&session)),
            session,
        }
    }
}

#[derive(Default)]
pub(super) struct AnalysisCache {
    completed: Option<Arc<SessionAnalysis>>,
    running: bool,
}

impl AnalysisCache {
    pub(super) fn poll(
        &mut self,
        tab: Option<u64>,
        session: &Arc<Session>,
        cx: &mut Context<TechInspectorWindow>,
    ) -> Option<Arc<SessionAnalysis>> {
        let current = self.completed.as_ref().filter(|result| result.tab == tab);
        let unchanged = current.is_some_and(|result| Arc::ptr_eq(&result.session, session));
        if !unchanged && !self.running {
            self.running = true;
            let session = Arc::clone(session);
            let work = cx
                .background_executor()
                .spawn(async move { SessionAnalysis::compute(tab, session) });
            cx.spawn(async move |view, cx| {
                let result = work.await;
                let _ = view.update(cx, |view, cx| {
                    view.analysis.running = false;
                    view.analysis.completed = Some(Arc::new(result));
                    cx.notify();
                });
            })
            .detach();
        }
        current.cloned()
    }
}
