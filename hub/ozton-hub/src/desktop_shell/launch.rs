use super::{navigator::button, *};
use crate::{
    desktop_shell::controls::{self, Button},
    theme::ui_px,
};
impl Hub {
    pub(super) fn launch(&self, p: Palette, w: &Window, cx: &Context<Self>) -> Div {
        let mut recent = div().flex().flex_col().flex_1().min_w_0().gap_2().child(
            div()
                .text_size(ui_px(11.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.dim)
                .child("Recent projects"),
        );
        for (i, path) in self.model.prefs.recent.iter().cloned().enumerate() {
            let folder = path.parent().unwrap_or(&path);
            let name = folder
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned();
            recent = recent.child(
                div()
                    .id(("recent", i))
                    .map(|el| controls::interactive(el, p))
                    .flex()
                    .items_center()
                    .gap_3()
                    .px_2()
                    .py_2()
                    .rounded_md()
                    .hover(move |el| el.bg(p.raised))
                    .child(icon("folder", p.dim))
                    .child(
                        div()
                            .min_w_0()
                            .flex_1()
                            .child(div().truncate().child(name))
                            .child(
                                div()
                                    .text_size(ui_px(12.))
                                    .text_color(p.dim)
                                    .truncate()
                                    .child(folder.display().to_string()),
                            ),
                    )
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.open_project(path.clone());
                        cx.notify();
                    })),
            );
        }
        if self.model.prefs.recent.is_empty() {
            recent = recent.child(div().text_color(p.dim).child("No recent projects"));
        }
        let actions = div()
            .flex()
            .flex_col()
            .gap_2()
            .w(ui_px(226.))
            .child(
                Button::Primary
                    .render("open-project", true, p)
                    .min_h(ui_px(38.))
                    .child(icon("folder", p.on_action))
                    .child("Open project…")
                    .on_click(cx.listener(|h, _, _, cx| {
                        h.model.pick_project();
                        cx.notify();
                    })),
            )
            .child(
                Button::Secondary
                    .render("new-project", true, p)
                    .min_h(ui_px(38.))
                    .child(icon("plus", p.muted))
                    .child("New project…")
                    .on_click(cx.listener(|h, _, _, cx| {
                        h.model.new_project();
                        cx.notify();
                    })),
            )
            .child(
                button("open-log", "record", "Open recording…", p, cx, |h| {
                    h.model.open_recording()
                })
                .h(ui_px(38.)),
            );
        div()
            .relative()
            .flex()
            .flex_1()
            .min_h_0()
            .overflow_hidden()
            .items_center()
            .justify_center()
            .child(
                div()
                    .id("launcher-content")
                    .w(ui_px(720.))
                    .max_w_full()
                    .max_h_full()
                    .overflow_y_scroll()
                    .py_12()
                    .px_6()
                    .child(brand(p.is_light, 32.).mb_8())
                    .child(
                        div()
                            .flex()
                            .gap_6()
                            .when(
                                w.viewport_size().width < ui_px(570.).to_pixels(w.rem_size()),
                                |el| el.flex_col(),
                            )
                            .child(actions)
                            .child(recent),
                    ),
            )
            .child(
                Button::Quiet
                    .render("launch-settings-btn", true, p)
                    .absolute()
                    .left_3()
                    .bottom_3()
                    .size(ui_px(32.))
                    .px_0()
                    .tooltip(|w, cx| {
                        gpui_component::tooltip::Tooltip::new("Settings (Ctrl+,)").build(w, cx)
                    })
                    .child(icon("gear", p.muted))
                    .on_click(cx.listener(|hub, _, w, cx| {
                        hub.toggle_settings(w, cx);
                        cx.notify();
                    })),
            )
            .children(self.launch_titlebar(p, w, cx))
    }

    /// Minimal transparent top drag strip with integrated window buttons for the launch screen.
    fn launch_titlebar(&self, p: Palette, w: &Window, cx: &Context<Self>) -> Option<Div> {
        let controls = self.window_controls_layout(w, cx);
        let inset = super::titlebar::native_controls_inset(w);
        let left =
            self.render_window_controls("launch-controls-left", &controls.left, true, p, w, cx);
        let right =
            self.render_window_controls("launch-controls-right", &controls.right, false, p, w, cx);
        if left.is_none() && right.is_none() && inset == px(0.) {
            return None;
        }
        let mut strip = div()
            .absolute()
            .top_0()
            .left_0()
            .right_0()
            .h(ui_px(40.))
            .pl(inset)
            .flex()
            .items_center();
        if let Some(left) = left {
            strip = strip.child(left);
        }
        strip = strip.child(
            self.titlebar_drag_region("launch-titlebar-drag", w, cx)
                .flex_1()
                .h_full(),
        );
        if let Some(right) = right {
            strip = strip.child(right);
        }
        Some(strip)
    }
}
