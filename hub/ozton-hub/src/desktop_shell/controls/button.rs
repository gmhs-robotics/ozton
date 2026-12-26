use super::*;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Button {
    Primary,
    Secondary,
    Quiet,
    Selected,
    Destructive,
}

#[derive(Debug, PartialEq)]
struct Colors {
    fill: Rgba,
    label: Rgba,
    border: Rgba,
}

impl Button {
    fn colors(self, p: Palette, enabled: bool) -> Colors {
        let clear = rgba(0);
        let (fill, label, border) = match self {
            Self::Quiet => (clear, if enabled { p.muted } else { p.dim }, clear),
            _ if !enabled => (p.panel, p.muted, p.border),
            Self::Primary => (p.accent, p.on_action, p.accent),
            Self::Secondary => (p.raised, p.text, p.border),
            Self::Selected => (p.panel.blend(p.accent.opacity(0.12)), p.text, p.accent),
            Self::Destructive => (p.danger, p.on_danger, p.danger),
        };
        Colors {
            fill,
            label,
            border,
        }
    }

    pub(crate) fn render(
        self,
        id: impl Into<ElementId>,
        enabled: bool,
        p: Palette,
    ) -> Stateful<Div> {
        let Colors {
            fill,
            label,
            border,
        } = self.colors(p, enabled);
        let prominent = matches!(self, Self::Primary | Self::Destructive);
        let blend = if prominent { rgb(0x121317) } else { label };
        div()
            .id(id)
            .role(Role::Button)
            .flex()
            .flex_none()
            .items_center()
            .justify_center()
            .gap_1p5()
            .min_h(ui_px(32.))
            .px_2()
            .rounded_md()
            .border_1()
            .border_color(border)
            .bg(fill)
            .text_size(ui_px(13.))
            .line_height(ui_px(18.))
            .font_weight(if prominent {
                FontWeight::SEMIBOLD
            } else {
                FontWeight::MEDIUM
            })
            .text_color(label)
            .when(!enabled && self != Self::Quiet, |el| el.border_dashed())
            .when(enabled, |el| {
                interactive(el, p)
                    .when(prominent, |el| {
                        el.focus_visible(move |s| {
                            s.shadow(vec![BoxShadow::new(px(0.), px(0.), label.into())
                                .spread_radius(px(2.))
                                .inset()])
                        })
                    })
                    .hover(move |s| match self {
                        Self::Quiet => s.bg(p.raised).text_color(p.text),
                        Self::Secondary => s
                            .bg(fill.blend(blend.opacity(0.08)))
                            .border_color(p.outline),
                        _ => s.bg(fill.blend(blend.opacity(0.08))),
                    })
                    .active(move |s| {
                        s.bg(match self {
                            Self::Quiet => p.raised.blend(p.text.opacity(0.08)),
                            Self::Destructive => p.danger_pressed,
                            _ => fill.blend(blend.opacity(0.14)),
                        })
                    })
            })
    }
}

#[cfg(test)]
mod tests {
    use super::Button;
    use crate::theme::{colors::contrast_ratio, Accent, ThemeCatalog, OZTON_THEME_ID};

    #[test]
    fn actions_keep_readable_labels_and_disabled_buttons_lose_emphasis() {
        let mut catalog = ThemeCatalog::default();
        for light in [true, false] {
            for (accent, _) in Accent::ALL {
                let (_, colors) =
                    catalog.resolve(OZTON_THEME_ID, light, accent, &Default::default());
                let p = colors.to_palette(light);
                let disabled = Button::Secondary.colors(p, false);
                for kind in [
                    Button::Primary,
                    Button::Secondary,
                    Button::Selected,
                    Button::Destructive,
                ] {
                    assert_eq!(kind.colors(p, false), disabled);
                    let colors = kind.colors(p, true);
                    for c in [&colors, &disabled] {
                        let ratio = contrast_ratio(u32::from(c.label) >> 8, u32::from(c.fill) >> 8);
                        assert!(ratio >= 4.5, "contrast {ratio} for {c:?}");
                    }
                }
                assert_ne!(
                    Button::Primary.colors(p, true),
                    Button::Selected.colors(p, true)
                );
            }
        }
    }
}
