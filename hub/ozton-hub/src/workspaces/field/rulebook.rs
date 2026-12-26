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

pub(crate) fn finding_title(finding: &Finding) -> String {
    format!("{} · {:?}", finding.rule, finding.decision)
}

impl Form<'_, '_> {
    pub(crate) fn finding_header(&mut self, finding: &Finding) {
        let color = decision_color(finding.decision, self.p);
        self.push(
            div()
                .min_w_0()
                .flex()
                .items_center()
                .justify_start()
                .py_0p5()
                .text_size(ui_px(13.))
                .line_height(ui_px(18.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(color)
                .child(div().min_w_0().truncate().child(finding_title(finding))),
        );
    }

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
        let color = decision_color(finding.decision, p);
        let label = finding_title(&finding);
        let row = controls::interactive(div().id(("finding", index)), p)
            .role(Role::Button)
            .min_w_0()
            .flex()
            .items_center()
            .justify_between()
            .gap_2()
            .mx(ui_px(-6.))
            .px(ui_px(6.))
            .py_0p5()
            .rounded_sm()
            .text_size(ui_px(13.))
            .line_height(ui_px(18.))
            .font_weight(FontWeight::SEMIBOLD)
            .text_color(color)
            .hover(move |s| s.bg(p.raised))
            .active(move |s| s.bg(p.raised.blend(p.text.opacity(0.08))))
            .child(div().min_w_0().truncate().child(label))
            .child(controls::icon_sized("right", p.dim, 14.))
            .on_click(self.cx.listener(move |hub, _, _, cx| {
                hub.open_rule(tab, edition.clone(), finding.clone(), cx)
            }));
        self.push(row);
    }
}

#[cfg(test)]
mod tests {
    use ozton_sim_core::field::judging::{Decision, Finding, Phase};

    use super::finding_title;

    #[test]
    fn finding_titles_use_consistent_dot_separator() {
        let make = |rule: &str, decision: Decision| Finding {
            rule: rule.to_owned(),
            decision,
            message: String::new(),
            time_s: 0.0,
            phase: Phase::default(),
            mark: None,
        };
        assert_eq!(finding_title(&make("R3", Decision::Pass)), "R3 · Pass");
        assert_eq!(
            finding_title(&make("R11", Decision::Review)),
            "R11 · Review"
        );
        assert_eq!(finding_title(&make("R2", Decision::Fail)), "R2 · Fail");
    }
}
