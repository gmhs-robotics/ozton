use super::*;

impl Reader {
    pub(in crate::desktop_shell) fn panel(&self, p: Palette, cx: &Context<Hub>) -> Div {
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
                return body.child(error.clone()).child(
                    controls::Button::Secondary
                        .render("retry-rule", true, p)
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
                .render("read-pdf", true, p)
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
