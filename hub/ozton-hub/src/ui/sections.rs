use gpui::{prelude::*, *};

use crate::theme::{ui_px, Palette};

#[derive(IntoElement)]
pub(crate) struct SectionBlock {
    title: SharedString,
    description: Option<SharedString>,
    rows: Vec<AnyElement>,
    p: Palette,
}

impl SectionBlock {
    pub(crate) fn new(title: impl Into<SharedString>, p: Palette) -> Self {
        Self {
            title: title.into(),
            description: None,
            rows: Vec::new(),
            p,
        }
    }

    pub(crate) fn description(mut self, desc: impl Into<SharedString>) -> Self {
        self.description = Some(desc.into());
        self
    }

    pub(crate) fn rows(mut self, rows: impl IntoIterator<Item = impl IntoElement>) -> Self {
        self.rows
            .extend(rows.into_iter().map(IntoElement::into_any_element));
        self
    }

    pub(crate) fn into_div(self) -> Div {
        let p = self.p;
        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_1()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(
                        div()
                            .text_size(ui_px(15.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child(self.title),
                    )
                    .when_some(self.description, |el, desc| {
                        el.child(div().text_size(ui_px(12.)).text_color(p.dim).child(desc))
                    }),
            )
            .children(self.rows.into_iter().enumerate().map(|(index, row)| {
                div()
                    .w_full()
                    .when(index > 0, |el| el.border_t_1().border_color(p.border))
                    .child(row)
            }))
    }
}

impl RenderOnce for SectionBlock {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

/// Horizontal setting row with title, optional description, search highlight accent, and right-aligned control.
#[derive(IntoElement)]
pub(crate) struct SettingRow {
    title: SharedString,
    description: SharedString,
    highlighted: bool,
    control: AnyElement,
    p: Palette,
}

impl SettingRow {
    pub(crate) fn new(
        title: impl Into<SharedString>,
        description: impl Into<SharedString>,
        control: impl IntoElement,
        p: Palette,
    ) -> Self {
        Self {
            title: title.into(),
            description: description.into(),
            highlighted: false,
            control: control.into_any_element(),
            p,
        }
    }

    pub(crate) fn highlighted(mut self, highlighted: bool) -> Self {
        self.highlighted = highlighted;
        self
    }

    pub(crate) fn into_div(self) -> Div {
        let p = self.p;
        div()
            .flex()
            .flex_wrap()
            .items_center()
            .justify_between()
            .gap_x_4()
            .gap_y_2()
            .py_2()
            .when(self.highlighted, |el| {
                el.bg(p.raised)
                    .border_l(px(3.))
                    .border_color(p.accent)
                    .px_2()
            })
            .child(
                div()
                    .flex_1()
                    .flex_basis(ui_px(160.))
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(
                        div()
                            .text_size(ui_px(13.5))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(p.text)
                            .child(self.title),
                    )
                    .when(!self.description.is_empty(), |el| {
                        el.child(
                            div()
                                .text_size(ui_px(12.))
                                .text_color(p.dim)
                                .child(self.description),
                        )
                    }),
            )
            .child(
                div()
                    .flex_none()
                    .max_w_full()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(self.control),
            )
    }
}

impl RenderOnce for SettingRow {
    fn render(self, _window: &mut Window, _cx: &mut App) -> impl IntoElement {
        self.into_div()
    }
}

/// Convenience helper matching the existing Settings `section_block` signature.
pub(crate) fn section_block(
    title: impl Into<String>,
    description: Option<&'static str>,
    rows: Vec<AnyElement>,
    p: Palette,
) -> Div {
    let mut block = SectionBlock::new(title.into(), p).rows(rows);
    if let Some(desc) = description {
        block = block.description(desc);
    }
    block.into_div()
}

/// Convenience helper matching the existing Settings `setting_row` signature.
pub(crate) fn setting_row(
    title: impl Into<String>,
    description: impl Into<String>,
    highlighted: bool,
    control: impl IntoElement,
    p: Palette,
) -> Div {
    SettingRow::new(title.into(), description.into(), control, p)
        .highlighted(highlighted)
        .into_div()
}
