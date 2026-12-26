use gpui_component::button::Button;

use super::*;
impl Hub {
    pub(super) fn scene_tools(
        &mut self,
        id: u64,
        compact: bool,
        tool_space: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let route_tab = self.model.field.tabs.iter().any(|tab| {
            tab.id == id && tab.has_route_history() && !matches!(tab.source, Source::Simulation(_))
        });
        let Some(replay) = self.model.replay(id) else {
            return div();
        };
        let controls = replay
            .effect_controls()
            .map(|(glyph, label, active)| (glyph, label, *active));
        let mut tools = div()
            .flex()
            .items_center()
            .rounded_md()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .occlude();
        if id != 0 {
            tools = tools.child(super::popup_menus::popup_button(
                Button::new(("field-view", id))
                    .label("View")
                    .child(icon("down", p.dim)),
                Anchor::TopRight,
                move |hub| {
                    let mut items = hub.field_view_items(id);
                    if compact {
                        items.push(context_menu::MenuItem::Separator);
                        items.extend(controls.map(|(glyph, label, active)| {
                            context_menu::toggle(label, active, move |hub, _, _| {
                                hub.toggle_effect(id, glyph)
                            })
                        }));
                    }
                    items
                },
                p,
                cx,
            ));
        }
        let (glyph, tip) = if replay.orthographic {
            ("ortho", "Switch to perspective")
        } else {
            ("perspective", "Switch to orthographic")
        };
        tools = tools.child(
            navigator::button(("projection", id), glyph, "", p, cx, move |hub| {
                hub.camera(id, |r, _, _| r.orthographic ^= true)
            })
            .tooltip(move |w, cx| gpui_component::tooltip::Tooltip::new(tip).build(w, cx)),
        );
        if route_tab {
            // Keep the label when only View, projection and export are visible.
            let label = if tool_space >= 260. {
                "Export to Blender"
            } else {
                ""
            };
            tools = tools.child(
                navigator::button(("blender", id), "export", label, p, cx, move |hub| {
                    hub.model.export_blender(id);
                })
                .tooltip(|w, cx| {
                    gpui_component::tooltip::Tooltip::new(
                        "Export to Blender · Save this route as an animated GLB",
                    )
                    .build(w, cx)
                }),
            );
        }
        if compact && id != 0 {
            return tools;
        }
        for (glyph, label, active) in controls.into_iter().chain((id == 0).then_some((
            "field",
            "Show field",
            self.model.preview_field,
        ))) {
            let colors = if active {
                Palette {
                    muted: p.accent,
                    ..p
                }
            } else {
                p
            };
            tools = tools.child(
                navigator::button((glyph, id), glyph, "", colors, cx, move |hub| {
                    hub.toggle_effect(id, glyph);
                })
                .when(active, |el| el.bg(p.raised))
                .tooltip(move |w, cx| gpui_component::tooltip::Tooltip::new(label).build(w, cx)),
            );
        }
        tools
    }

    fn toggle_effect(&mut self, id: u64, glyph: &str) {
        if glyph == "field" {
            self.model.preview_field ^= true;
        } else if let Some(r) = self.model.replay(id) {
            if let Some((_, _, flag)) = r
                .effect_controls()
                .into_iter()
                .find(|(name, ..)| *name == glyph)
            {
                *flag ^= true;
            }
        }
        if let Some(view) = self.views.get_mut(&id) {
            view.dirty = true;
        }
    }
}
