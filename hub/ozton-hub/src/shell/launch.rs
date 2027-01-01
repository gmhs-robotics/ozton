//! Project launcher. The example render never starts a viewport or loads project CAD.
use std::sync::{Arc, LazyLock};

// GPUI Base uses this wrapper to reveal custom controls during focus traversal.
use gpui_base::A11yDisabledExt as _;
use gpui_component::scroll::ScrollableElement as _;

use super::{commands::Command, navigator::button, *};
use crate::{
    app::{commands::Action, keybindings::ShortcutAction},
    theme::ui_px,
    ui::{self, Button},
};

fn drivetrain(width: f32, p: Palette) -> Div {
    static RENDER: LazyLock<Arc<Image>> = LazyLock::new(|| {
        Arc::new(Image::from_bytes(
            ImageFormat::Webp,
            include_bytes!("../../assets/drivetrain.webp").to_vec(),
        ))
    });
    div()
        .flex_none()
        .flex()
        .flex_col()
        .items_center()
        .child(
            img(RENDER.clone())
                .w(ui_px(width))
                .h(ui_px(width * 1140. / 1504.)),
        )
        .child(
            div()
                .text_color(p.muted)
                .text_size(ui_px(12.))
                .child("28002A drivetrain"),
        )
}

impl Hub {
    fn recent_projects(&self, p: Palette, cx: &Context<Self>) -> Div {
        let paths = &self.model.prefs.recent;
        let list = div()
            .overflow_y_scrollbar()
            .id("recent-projects")
            .min_h_0()
            .when(paths.is_empty(), |el| {
                el.child(
                    div()
                        .py_3()
                        .text_color(p.muted)
                        .text_size(ui_px(13.))
                        .child("Projects you open will appear here."),
                )
            })
            .children(paths.iter().enumerate().map(|(i, path)| {
                let path = path.clone();
                let folder = path.parent().unwrap_or(&path);
                let name = folder
                    .file_name()
                    .unwrap_or_default()
                    .to_string_lossy()
                    .into_owned();
                let location = folder.display().to_string();
                div()
                    .id(("recent", i))
                    .role(Role::Button)
                    .map(|el| ui::interactive(el, p))
                    .flex()
                    .items_center()
                    .gap_3()
                    .px_2()
                    .py_2()
                    .rounded_md()
                    .hover(move |el| el.bg(p.raised))
                    .child(icon("folder", p.muted))
                    .child(
                        div()
                            .min_w_0()
                            .flex_1()
                            .child(div().truncate().font_weight(FontWeight::MEDIUM).child(name))
                            .child(
                                div()
                                    .text_size(ui_px(12.))
                                    .text_color(p.muted)
                                    .truncate()
                                    .child(location.clone()),
                            ),
                    )
                    .tooltip(move |w, cx| {
                        gpui_component::tooltip::Tooltip::new(location.clone()).build(w, cx)
                    })
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(Command::OpenRecentProject(path.clone()), window, cx);
                    }))
                    .a11y_disabled(false)
            }));
        div()
            .flex()
            .flex_col()
            .min_h_0()
            .child(
                div()
                    .text_size(ui_px(13.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .pb_2()
                    .mb_1()
                    .border_b_1()
                    .border_color(p.border)
                    .child("Recent projects"),
            )
            .child(list)
    }

    fn launch_actions(&self, p: Palette, cx: &Context<Self>) -> Div {
        div()
            .flex()
            .flex_none()
            .flex_wrap()
            .items_center()
            .gap_2()
            .child(
                Button::Primary
                    .component("open-project", true, p)
                    .accessibility_label("Open project…")
                    .h(ui_px(36.))
                    .px_3()
                    .child(icon("folder", p.on_action))
                    .child("Open project…")
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(Command::Action(Action::Open), window, cx);
                    })),
            )
            .child(
                Button::Secondary
                    .component("new-project", true, p)
                    .accessibility_label("New project…")
                    .h(ui_px(36.))
                    .px_3()
                    .child(icon("plus", p.text))
                    .child("New project…")
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(Command::Action(Action::New), window, cx);
                    })),
            )
            .child(
                button(
                    "clone-repo",
                    "github",
                    "Clone from GitHub…",
                    p,
                    cx,
                    Command::CloneGitHub,
                )
                .h(ui_px(40.)),
            )
            .child(
                button(
                    "open-log",
                    "record",
                    "Open recordings…",
                    p,
                    cx,
                    Command::Action(Action::OpenRecording),
                )
                .h(ui_px(36.)),
            )
    }

    pub(super) fn launch(&self, p: Palette, w: &Window, cx: &Context<Self>) -> Div {
        let scale = self.model.prefs.ui_scale();
        let width = f32::from(w.viewport_size().width) / scale;
        let height = f32::from(w.viewport_size().height) / scale;
        let short = height < 540.;
        let show_robot = width >= 900. && height >= 440.;
        let panel_width = (width - 48.).clamp(0., 454.);
        let content_height = (height - if height < 360. { 80. } else { 100. }).clamp(0., 520.);
        let preview_width = (width - panel_width - 104.)
            .min(620.)
            .min((content_height - 22.) * 1504. / 1140.);
        let actions = div()
            .flex()
            .flex_col()
            .flex_none()
            .w(ui_px(panel_width))
            .max_h_full()
            .when_else(short, |el| el.gap_3(), |el| el.gap_7())
            .child(brand(p.is_light, if short { 32. } else { 40. }))
            .child(self.launch_actions(p, cx))
            .child(self.recent_projects(p, cx));
        div()
            .relative()
            .flex()
            .flex_1()
            .min_h_0()
            .min_w_0()
            .overflow_hidden()
            .items_center()
            .justify_center()
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_center()
                    .max_w_full()
                    .gap(ui_px((width * 0.055).min(76.)))
                    .h(ui_px(content_height))
                    .max_h_full()
                    .child(actions)
                    .when(show_robot, |el| el.child(drivetrain(preview_width, p))),
            )
            .child(
                Button::Quiet
                    .component("launch-settings-btn", true, p)
                    .absolute()
                    .left_3()
                    .bottom_1()
                    .h(ui_px(32.))
                    .px_2()
                    .accessibility_label("Settings")
                    .tooltip(ui::shortcut_hint(
                        "Settings",
                        self.model
                            .prefs
                            .keybindings
                            .display_for(ShortcutAction::OpenSettings),
                    ))
                    .child(icon("gear", p.muted))
                    .child("Settings")
                    .when(!self.settings.open, |el| {
                        el.children(self.navigation_prompts(p).map(|g| g.menu()))
                    })
                    .on_click(cx.listener(|hub, _, w, cx| {
                        hub.dispatch(Command::ToggleSettings, w, cx);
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
                .min_w_0()
                .h_full(),
        );
        if let Some(right) = right {
            strip = strip.child(right);
        }
        Some(strip)
    }
}
