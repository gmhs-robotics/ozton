//! Main window frame options and titlebar gestures.
use gpui::{
    div, point, Context, Decorations, Div, InteractiveElement, MouseButton, Pixels, Stateful,
    TitlebarOptions, Window, WindowControlArea, WindowDecorations, WindowOptions,
};
use gpui_component::InteractiveElementExt as _;

use super::Hub;

pub(super) fn native_controls_inset(window: &Window) -> Pixels {
    gpui::px(if cfg!(target_os = "macos") && !window.is_fullscreen() {
        76.
    } else {
        0.
    })
}

pub(super) struct TitlebarState {
    should_move: bool,
    #[cfg(target_os = "linux")]
    _button_layout_sub: gpui::Subscription,
}

impl TitlebarState {
    pub(super) fn new(_window: &mut Window, _cx: &mut Context<Hub>) -> Self {
        Self {
            should_move: false,
            #[cfg(target_os = "linux")]
            _button_layout_sub: _cx.observe_button_layout_changed(_window, |_, _, cx| {
                cx.notify();
            }),
        }
    }
}

/// Request client-side decorations for the Hub's main window.
pub(super) fn main_window_options() -> WindowOptions {
    WindowOptions {
        titlebar: Some(TitlebarOptions {
            title: None,
            appears_transparent: true,
            traffic_light_position: Some(point(gpui::px(14.), gpui::px(18.))),
        }),
        app_owns_titlebar_drag: true,
        window_decorations: Some(WindowDecorations::Client),
        ..Default::default()
    }
}

impl Hub {
    /// Interactive drag, double-click zoom, and right-click system menu region.
    pub(super) fn titlebar_drag_region(
        &self,
        id: &'static str,
        w: &Window,
        cx: &Context<Self>,
    ) -> Stateful<Div> {
        let is_linux = cfg!(target_os = "linux");
        let is_macos = cfg!(target_os = "macos");
        let el = div().id(id);
        if is_linux && matches!(w.window_decorations(), Decorations::Server) {
            return el;
        }
        let supported = w.window_controls();
        let el = el
            .window_control_area(WindowControlArea::Drag)
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|hub, _, window, _| {
                    hub.titlebar.should_move = !window.default_prevented();
                }),
            )
            .on_mouse_down_out(cx.listener(|hub, _, _, _| {
                hub.titlebar.should_move = false;
            }))
            .on_mouse_up(
                MouseButton::Left,
                cx.listener(|hub, _, _, _| {
                    hub.titlebar.should_move = false;
                }),
            )
            .on_mouse_up_out(
                MouseButton::Left,
                cx.listener(|hub, _, _, _| {
                    hub.titlebar.should_move = false;
                }),
            )
            .on_mouse_move(
                cx.listener(|hub, event: &gpui::MouseMoveEvent, window, cx| {
                    if event.pressed_button != Some(MouseButton::Left) {
                        hub.titlebar.should_move = false;
                        return;
                    }
                    if hub.titlebar.should_move {
                        hub.titlebar.should_move = false;
                        cx.stop_active_drag(window);
                        window.start_window_move();
                    }
                }),
            );
        let el = if is_linux && supported.maximize {
            el.on_double_click(|_, window, _| window.zoom_window())
        } else if is_macos {
            el.on_double_click(|_, window, _| window.titlebar_double_click())
        } else {
            el
        };
        if is_linux && supported.window_menu {
            el.on_mouse_down(MouseButton::Right, |event, window, cx| {
                cx.stop_propagation();
                window.show_window_menu(event.position);
            })
        } else {
            el
        }
    }
}
