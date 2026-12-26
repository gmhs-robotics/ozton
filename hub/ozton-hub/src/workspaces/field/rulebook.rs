//! A finding is a snapshot. Neither live scoring nor a seek should change the
//! explanation under the reader while the manual is loading.
mod manual;
mod panel;

use gpui::{prelude::*, *};
use ozton_sim_core::field::judging::{Decision, Finding};

use crate::{
    shell::{Hub, Page},
    theme::{ui_px, Palette},
    ui::{self as controls, icons::icon, Form},
    App as Model,
};

#[derive(Default)]
pub(crate) struct Reader {
    selected: Option<(u64, String, Finding)>,
    loading: bool,
    book: Option<Result<manual::Book, String>>,
}

impl Reader {
    pub(crate) fn scroll_key(&self) -> SharedString {
        self.selected
            .as_ref()
            .map(|(tab, _, f)| format!("rule-{tab}-{}-{}", f.rule, f.time_s).into())
            .unwrap_or_default()
    }

    pub(crate) fn close(&mut self) {
        self.selected = None;
    }

    pub(crate) fn visible(&mut self, model: &Model) -> bool {
        let Some((id, ..)) = &self.selected else {
            return false;
        };
        let active = if *id == 0 {
            model.page == Page::Robot
                && model.robot_ui.section == crate::workspaces::robot::RobotSection::Inspection
        } else {
            model.page == Page::Field
                && model.field.active == Some(*id)
                && model.field.inspector_tab == 0
                && !model.field.comparing_poses()
        };
        if !active {
            self.close();
        }
        active
    }

    fn fetch(&mut self, cx: &mut Context<Hub>) {
        if self.loading || matches!(self.book, Some(Ok(_))) {
            return;
        }
        self.loading = true;
        self.book = None;
        let work = cx.background_executor().spawn(async { manual::load() });
        cx.spawn(async move |hub, cx| {
            let book = work.await;
            let _ = hub.update(cx, |hub, cx| {
                hub.rules.loading = false;
                hub.rules.book = Some(book);
                cx.notify();
            });
        })
        .detach();
    }
}

impl Hub {
    pub(crate) fn open_rule(
        &mut self,
        id: u64,
        edition: String,
        finding: Finding,
        cx: &mut Context<Self>,
    ) {
        if id != 0 {
            self.model.page = Page::Field;
            self.model.field.focus(id);
            self.model.field.select_inspector(0);
        } else {
            self.model.field.inspector_open = Some(true);
        }
        if edition == manual::EDITION {
            self.rules.fetch(cx);
        }
        self.rules.selected = Some((id, edition, finding));
        cx.notify();
    }
}

pub(crate) fn decision_color(decision: Decision, p: Palette) -> Rgba {
    match decision {
        Decision::Info => p.accent,
        Decision::Pass => p.green,
        Decision::Review => p.yellow,
        Decision::Fail | Decision::Violation => p.red,
    }
}

pub(crate) fn inspection_edition(game: &str) -> &'static str {
    if game == "override" {
        manual::EDITION
    } else {
        "Robot inspection"
    }
}

impl Form<'_, '_> {
    pub(crate) fn inspection_link(&mut self, game: &str, finding: &Finding, index: usize) {
        self.finding_link(0, inspection_edition(game), finding, index);
    }

    pub(crate) fn finding_link(
        &mut self,
        tab: u64,
        edition: &str,
        finding: &Finding,
        index: usize,
    ) {
        let finding = finding.clone();
        let edition = edition.to_owned();
        let p = self.p;
        self.push(
            controls::Button::Quiet
                .render(("finding", index), true, p)
                .text_color(decision_color(finding.decision, p))
                .child(format!("{}   {:?}", finding.rule, finding.decision))
                .child(icon("right", p.muted))
                .on_click(self.cx.listener(move |hub, _, _, cx| {
                    hub.open_rule(tab, edition.clone(), finding.clone(), cx)
                })),
        );
    }
}
