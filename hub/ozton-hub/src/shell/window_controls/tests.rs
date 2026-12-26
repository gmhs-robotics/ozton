use gpui::{px, Tiling};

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
