//! Floating top-right 3D viewport View menu paired with the View Cube.

use gpui::{prelude::*, *};
use gpui_component::button::Button;

use crate::{
    shell::{popup_menus, Hub},
    theme::Palette,
    ui::icons::icon,
};

impl Hub {
    pub(crate) fn scene_tools(
        &mut self,
        id: u64,
        _compact: bool,
        _tool_space: f32,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        if self.model.replay(id).is_none() {
            return div();
        }
        div()
            .flex()
            .items_center()
            .rounded_md()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .occlude()
            .child(popup_menus::popup_button(
                Button::new(("field-view", id))
                    .label("View")
                    .child(icon("down", p.dim)),
                Anchor::TopRight,
                move |hub| hub.viewport_view_dropdown_items(id),
                p,
                cx,
            ))
    }
}
