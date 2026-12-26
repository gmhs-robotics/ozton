//! Integrated client-side window buttons.
use gpui::{
    div, svg, App, Context, Corners, Decorations, Div, InteractiveElement, MouseButton,
    ParentElement, Pixels, Role, Stateful, StatefulInteractiveElement, Styled, Window,
    WindowButton, WindowButtonLayout, WindowControlArea,
};
use smallvec::SmallVec;

use super::Hub;
use crate::theme::{ui_px, Palette};

const MINIMIZE_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 12 12" fill="none" stroke="black" stroke-width="1.15" stroke-linecap="round"><path d="M1.5 6h9"/></svg>"#;
const MAXIMIZE_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 12 12" fill="none" stroke="black" stroke-width="1.15" stroke-linejoin="round"><rect x="1.75" y="1.75" width="8.5" height="8.5" rx="1"/></svg>"#;
const RESTORE_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 12 12" fill="none" stroke="black" stroke-width="1.1" stroke-linecap="round" stroke-linejoin="round"><path d="M4 3.5V2.25a.75.75 0 0 1 .75-.75h5a.75.75 0 0 1 .75.75v5a.75.75 0 0 1-.75.75H8.5"/><rect x="1.5" y="3.5" width="7" height="7" rx="0.75"/></svg>"#;
const CLOSE_SVG: &[u8] = br#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 12 12" fill="none" stroke="black" stroke-width="1.15" stroke-linecap="round"><path d="M2 2l8 8M10 2l-8 8"/></svg>"#;

pub(super) struct ControlsLayout {
    pub(super) left: SmallVec<[WindowButton; gpui::MAX_BUTTONS_PER_SIDE]>,
    pub(super) right: SmallVec<[WindowButton; gpui::MAX_BUTTONS_PER_SIDE]>,
}

fn show_custom_controls(decorations: Decorations, is_linux: bool, is_macos: bool) -> bool {
    if is_macos {
        return false;
    }
    if is_linux {
        return matches!(decorations, Decorations::Client { .. });
    }
    true
}

fn filter_supported_buttons(
    buttons: [Option<WindowButton>; gpui::MAX_BUTTONS_PER_SIDE],
    supported: gpui::WindowControls,
) -> SmallVec<[WindowButton; gpui::MAX_BUTTONS_PER_SIDE]> {
    buttons
        .into_iter()
        .flatten()
        .filter(|button| match button {
            WindowButton::Minimize => supported.minimize,
            WindowButton::Maximize => supported.maximize,
            WindowButton::Close => true,
        })
        .collect()
}

fn button_corner_radii(
    index: usize,
    count: usize,
    group_radii: Corners<Pixels>,
) -> Corners<Pixels> {
    Corners {
        top_left: if index == 0 {
            group_radii.top_left
        } else {
            gpui::px(0.)
        },
        top_right: if index + 1 == count {
            group_radii.top_right
        } else {
            gpui::px(0.)
        },
        ..Default::default()
    }
}

fn platform_button_layout(_cx: &App) -> WindowButtonLayout {
    #[cfg(target_os = "linux")]
    {
        _cx.button_layout()
            .unwrap_or_else(WindowButtonLayout::linux_default)
    }
    #[cfg(not(target_os = "linux"))]
    {
        WindowButtonLayout {
            left: [None; gpui::MAX_BUTTONS_PER_SIDE],
            right: [
                Some(WindowButton::Minimize),
                Some(WindowButton::Maximize),
                Some(WindowButton::Close),
            ],
        }
    }
}

fn control_glyph(
    button: WindowButton,
    maximized: bool,
) -> (&'static str, &'static str, &'static [u8]) {
    match button {
        WindowButton::Minimize => ("window-minimize", "Minimize", MINIMIZE_SVG),
        WindowButton::Maximize if maximized => ("window-restore", "Restore", RESTORE_SVG),
        WindowButton::Maximize => ("window-maximize", "Maximize", MAXIMIZE_SVG),
        WindowButton::Close => ("window-close", "Close", CLOSE_SVG),
    }
}

fn control_area(button: WindowButton) -> WindowControlArea {
    match button {
        WindowButton::Minimize => WindowControlArea::Min,
        WindowButton::Maximize => WindowControlArea::Max,
        WindowButton::Close => WindowControlArea::Close,
    }
}

impl Hub {
    pub(super) fn window_controls_layout(&self, w: &Window, cx: &App) -> ControlsLayout {
        let is_linux = cfg!(target_os = "linux");
        let is_macos = cfg!(target_os = "macos");
        if !show_custom_controls(w.window_decorations(), is_linux, is_macos) {
            return ControlsLayout {
                left: SmallVec::new(),
                right: SmallVec::new(),
            };
        }
        let layout = platform_button_layout(cx);
        let supported = w.window_controls();
        ControlsLayout {
            left: filter_supported_buttons(layout.left, supported),
            right: filter_supported_buttons(layout.right, supported),
        }
    }

    pub(super) fn render_window_controls(
        &self,
        id: &'static str,
        buttons: &[WindowButton],
        edge_left: bool,
        p: Palette,
        w: &Window,
        cx: &Context<Self>,
    ) -> Option<Stateful<Div>> {
        if buttons.is_empty() {
            return None;
        }
        let is_linux = cfg!(target_os = "linux");
        let is_windows = cfg!(target_os = "windows");
        let maximized = w.is_maximized();
        let radii = gpui_component::window_corner_radii(w, cx);
        let group_radii = if edge_left {
            Corners {
                top_left: radii.top_left,
                ..Default::default()
            }
        } else {
            Corners {
                top_right: radii.top_right,
                ..Default::default()
            }
        };
        let count = buttons.len();
        let mut row = div().id(id).flex().flex_none().items_stretch().h_full();
        for (index, &button) in buttons.iter().enumerate() {
            let (btn_id, label, glyph) = control_glyph(button, maximized);
            let corner = button_corner_radii(index, count, group_radii);
            let is_close = button == WindowButton::Close;
            let hover_bg = if is_close { p.danger } else { p.raised };
            let active_bg = if is_close { p.danger_pressed } else { p.raised };
            let hover_fg = if is_close { p.on_danger } else { p.text };

            let mut item = div()
                .id(btn_id)
                .role(Role::Button)
                .aria_label(label)
                .flex()
                .flex_none()
                .items_center()
                .justify_center()
                .w(ui_px(40.))
                .h_full()
                .rounded_tl(corner.top_left)
                .rounded_tr(corner.top_right)
                .text_color(p.muted)
                .hover(move |s| s.bg(hover_bg).text_color(hover_fg))
                .active(move |s| s.bg(active_bg).text_color(hover_fg))
                .child(svg().data(glyph).size(ui_px(12.)).flex_none());

            if is_windows {
                item = item.window_control_area(control_area(button));
            }
            if is_linux {
                item = item
                    .on_mouse_down(MouseButton::Left, |_, window, cx| {
                        window.prevent_default();
                        cx.stop_propagation();
                    })
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        cx.stop_propagation();
                        match button {
                            WindowButton::Minimize => window.minimize_window(),
                            WindowButton::Maximize => window.zoom_window(),
                            WindowButton::Close => {
                                hub.request_window_close(cx);
                            }
                        }
                    }));
            }
            row = row.child(item);
        }
        Some(row.debug_selector(move || id.to_owned()))
    }
}

#[cfg(test)]
mod tests;
