//! Integrated client-side window buttons.
use gpui::{
    div, svg, App, Context, Corners, Decorations, Div, InteractiveElement, MouseButton,
    ParentElement, Pixels, Role, SharedString, Stateful, StatefulInteractiveElement, Styled,
    Window, WindowButton, WindowButtonLayout, WindowControlArea,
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
) -> (&'static str, &'static str, &'static str, &'static [u8]) {
    match button {
        WindowButton::Minimize => (
            "window-minimize",
            "window-minimize-glyph",
            "Minimize",
            MINIMIZE_SVG,
        ),
        WindowButton::Maximize if maximized => (
            "window-restore",
            "window-restore-glyph",
            "Restore",
            RESTORE_SVG,
        ),
        WindowButton::Maximize => (
            "window-maximize",
            "window-maximize-glyph",
            "Maximize",
            MAXIMIZE_SVG,
        ),
        WindowButton::Close => ("window-close", "window-close-glyph", "Close", CLOSE_SVG),
    }
}

fn control_area(button: WindowButton) -> WindowControlArea {
    match button {
        WindowButton::Minimize => WindowControlArea::Min,
        WindowButton::Maximize => WindowControlArea::Max,
        WindowButton::Close => WindowControlArea::Close,
    }
}

fn control_glyph_element(
    glyph_id: &'static str,
    group_name: SharedString,
    glyph: &'static [u8],
    p: Palette,
    hover_fg: gpui::Rgba,
) -> Stateful<gpui::Svg> {
    // `gpui::Svg` only paints when `style.text.color` is set directly on the SVG element;
    // it does not inherit `window.text_style().color` from parent divs.
    svg()
        .data(glyph)
        .id(glyph_id)
        .size(ui_px(12.))
        .flex_none()
        .text_color(p.muted)
        .group_hover(group_name.clone(), move |s| s.text_color(hover_fg))
        .group_active(group_name, move |s| s.text_color(hover_fg))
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
            let (btn_id, glyph_id, label, glyph) = control_glyph(button, maximized);
            let group_name = SharedString::from(btn_id);
            let corner = button_corner_radii(index, count, group_radii);
            let is_close = button == WindowButton::Close;
            let hover_bg = if is_close { p.danger } else { p.raised };
            let active_bg = if is_close { p.danger_pressed } else { p.border };
            let hover_fg = if is_close { p.on_danger } else { p.text };
            let glyph_el = control_glyph_element(glyph_id, group_name.clone(), glyph, p, hover_fg);

            let mut item = div()
                .id(btn_id)
                .group(group_name)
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
                .hover(move |s| s.bg(hover_bg))
                .active(move |s| s.bg(active_bg))
                .child(glyph_el);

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
mod tests {
    use gpui::{px, Hsla, Tiling};

    use super::*;

    #[test]
    fn custom_controls_respect_platform_and_decoration_mode() {
        let client = Decorations::Client {
            tiling: Tiling::default(),
        };
        assert!(!show_custom_controls(Decorations::Server, true, false));
        assert!(show_custom_controls(client, true, false));
        assert!(!show_custom_controls(client, false, true));
        assert!(!show_custom_controls(Decorations::Server, false, true));
        assert!(show_custom_controls(Decorations::Server, false, false));
    }

    #[test]
    fn filters_buttons_by_compositor_capabilities_preserving_close() {
        let layout = [
            Some(WindowButton::Minimize),
            Some(WindowButton::Maximize),
            Some(WindowButton::Close),
        ];
        let tiling_caps = gpui::WindowControls {
            fullscreen: true,
            maximize: false,
            minimize: false,
            window_menu: false,
        };
        assert_eq!(
            filter_supported_buttons(layout, tiling_caps).as_slice(),
            &[WindowButton::Close]
        );
        let full_caps = gpui::WindowControls::default();
        assert_eq!(
            filter_supported_buttons(layout, full_caps).as_slice(),
            &[
                WindowButton::Minimize,
                WindowButton::Maximize,
                WindowButton::Close
            ]
        );
    }

    #[test]
    fn rounds_only_outermost_button_corner() {
        let group = Corners {
            top_left: px(10.),
            top_right: px(10.),
            bottom_left: px(0.),
            bottom_right: px(0.),
        };
        let first = button_corner_radii(0, 3, group);
        let middle = button_corner_radii(1, 3, group);
        let last = button_corner_radii(2, 3, group);
        assert_eq!(first.top_left, px(10.));
        assert_eq!(first.top_right, px(0.));
        assert_eq!(middle.top_left, px(0.));
        assert_eq!(middle.top_right, px(0.));
        assert_eq!(last.top_left, px(0.));
        assert_eq!(last.top_right, px(10.));
    }

    #[test]
    fn window_control_glyphs_set_explicit_svg_text_color() {
        let palette = crate::theme::ThemeColors::fallback(false).to_palette(false);
        let expected: Hsla = palette.muted.into();
        for button in [
            WindowButton::Minimize,
            WindowButton::Maximize,
            WindowButton::Close,
        ] {
            let (btn_id, glyph_id, _, glyph) = control_glyph(button, false);
            let hover_fg = if button == WindowButton::Close {
                palette.on_danger
            } else {
                palette.text
            };
            let mut glyph_el = control_glyph_element(
                glyph_id,
                SharedString::from(btn_id),
                glyph,
                palette,
                hover_fg,
            );
            assert_eq!(
                glyph_el.style().text.color,
                Some(expected),
                "{btn_id} SVG must carry an explicit text_color so GPUI paints it"
            );
        }
    }
}
