//! A finding is a snapshot. Neither live scoring nor a seek should change the
//! explanation under the reader while the manual is loading.
mod manual;

use gpui::{prelude::*, *};
use ozton_simulator::field::judging::{Decision, Finding};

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
    book: Option<Result<manual::Book, crate::HubError>>,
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
                && model.field.visible_inspector_tab() == 0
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

impl Reader {
    pub(crate) fn panel(&self, p: Palette, cx: &Context<Hub>) -> Div {
        let Some((_, edition, finding)) = &self.selected else {
            return div();
        };
        let parent = manual::parent(&finding.rule);
        let color = decision_color(finding.decision, p);
        let mut body = div()
            .flex()
            .flex_col()
            .gap_2()
            .w_full()
            .text_size(ui_px(13.))
            .line_height(ui_px(20.))
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .child(
                        div()
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(color)
                            .child(finding.rule.clone()),
                    )
                    .child(
                        div()
                            .text_color(p.muted)
                            .child(format!("{:?}   {:.2} s", finding.decision, finding.time_s)),
                    ),
            )
            .child(div().child(finding.message.clone()))
            .child(
                div()
                    .border_t_1()
                    .border_color(p.border)
                    .pt_2()
                    .text_color(p.muted)
                    .child(edition.clone()),
            );
        if edition != manual::EDITION {
            return body.child("Rule text is unavailable for this edition.");
        }
        let rule = match &self.book {
            Some(Ok(book)) => book.get(parent),
            Some(Err(error)) => {
                return body.child(error.to_string()).child(
                    controls::Button::Secondary
                        .component("retry-rule", true, p)
                        .child("Retry")
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.rules.fetch(cx);
                            cx.notify();
                        })),
                );
            }
            None => return body.child("Loading official manual…"),
        };
        let Some(rule) = rule else {
            return body.child("This rule has no manual entry.");
        };
        let page = rule.page;
        body = body.child(
            controls::Button::Secondary
                .component("read-pdf", true, p)
                .child(format!("Open {parent} in PDF"))
                .child(icon("external-link", p.muted))
                .on_click(move |_, _, cx| cx.open_url(&format!("{}#page={page}", manual::URL))),
        );
        let clause = finding
            .rule
            .strip_prefix(parent)
            .filter(|s| !s.is_empty())
            .map(|s| format!("{s}. "));
        for (index, paragraph) in rule.paragraphs.iter().enumerate() {
            let relevant = clause
                .as_ref()
                .is_some_and(|prefix| paragraph.starts_with(prefix));
            body = body.child(
                div()
                    .flex_none()
                    .w_full()
                    .when(relevant, |el| {
                        el.border_l_2()
                            .border_color(color)
                            .pl_2()
                            .bg(p.panel.blend(color.opacity(0.08)))
                    })
                    .child(if index == 0 {
                        format!("<{parent}> {paragraph}")
                    } else {
                        paragraph.clone()
                    }),
            );
        }
        body
    }
}
