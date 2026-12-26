//! Rendering for the Behaviors in-canvas contextual right-click menu,
//! styled to match [`crate::ui::context_menu`] with `KbdGroup` shortcut badges.

use glam::Vec2;
use gpui::{prelude::*, *};

use super::{CanvasEntry, Hub, Palette};
use crate::{
    app::keybindings::Keybindings,
    shell::commands::{BehaviorCommand, Command},
    theme::{ui_font, ui_px},
    ui::{icons::icon_sized, kbd::KbdGroup},
    workspaces::behaviors::cards,
};

pub(super) fn render_menu(
    entries: Vec<CanvasEntry>,
    at: Vec2,
    canvas_size: Vec2,
    p: Palette,
    keybindings: &Keybindings,
    cx: &Context<Hub>,
) -> Stateful<Div> {
    let menu_w = 248.0_f32.min((canvas_size.x - 16.).max(180.));
    let est_h = entries
        .iter()
        .fold(10.0_f32, |acc, item| acc + item.estimated_height())
        .min((canvas_size.y - 16.).max(80.));
    let (x, y) = clamp_menu_position(
        (at.x, at.y),
        (menu_w, est_h),
        (canvas_size.x, canvas_size.y),
        8.,
    );

    let mut list = div()
        .id("node-menu")
        .role(Role::Menu)
        .absolute()
        .top(px(y))
        .left(px(x))
        .occlude()
        .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
        .on_mouse_down(MouseButton::Right, |_, _, cx| cx.stop_propagation())
        .on_scroll(|_, _, cx| cx.stop_propagation())
        .w(px(menu_w))
        .max_h(px(est_h))
        .overflow_y_scroll()
        .py_1()
        .rounded_lg()
        .border_1()
        .border_color(p.border)
        .bg(p.raised)
        .shadow_lg()
        .font_family(ui_font())
        .text_size(ui_px(12.))
        .flex()
        .flex_col();

    for (idx, entry) in entries.into_iter().enumerate() {
        list = list.child(render_entry(idx, entry, p, keybindings, cx));
    }
    list
}

fn render_entry(
    idx: usize,
    entry: CanvasEntry,
    p: Palette,
    keybindings: &Keybindings,
    cx: &Context<Hub>,
) -> AnyElement {
    match entry {
        CanvasEntry::Separator => div()
            .flex_none()
            .h_px()
            .my_1()
            .mx_2()
            .bg(p.border)
            .into_any_element(),
        CanvasEntry::Header { title, shortcut } => div()
            .flex()
            .flex_none()
            .items_center()
            .justify_between()
            .gap_2()
            .px_3()
            .pt_1()
            .pb_0p5()
            .text_size(ui_px(10.))
            .font_weight(FontWeight::SEMIBOLD)
            .text_color(p.dim)
            .child(div().min_w_0().truncate().child(title))
            .children(
                shortcut.map(|s| KbdGroup::from_shortcut(&keybindings.display_for(s), p).compact()),
            )
            .into_any_element(),
        CanvasEntry::Action {
            label,
            glyph,
            shortcut,
            danger,
            enabled,
            command,
        } => {
            let fg = if !enabled {
                p.dim
            } else if danger {
                p.danger
            } else {
                p.text
            };
            let icon_col = if !enabled {
                p.dim
            } else if danger {
                p.danger
            } else {
                p.muted
            };
            div()
                .id(("behavior-ctx-item", idx))
                .role(Role::MenuItem)
                .flex()
                .flex_none()
                .items_center()
                .justify_between()
                .gap_3()
                .h(ui_px(28.))
                .mx_1()
                .px_2()
                .rounded_md()
                .text_color(fg)
                .when(enabled, |el| {
                    el.cursor_pointer()
                        .hover(move |s| s.bg(p.panel))
                        .on_click(cx.listener(move |h, _, w, cx| {
                            h.focus.focus(w, cx);
                            h.dispatch(Command::Behavior(command.clone()), w, cx);
                        }))
                })
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .min_w_0()
                        .child(
                            div()
                                .w(ui_px(16.))
                                .flex()
                                .flex_none()
                                .items_center()
                                .justify_center()
                                .children(glyph.map(|g| icon_sized(g, icon_col, 14.))),
                        )
                        .child(div().truncate().child(label)),
                )
                .children(
                    shortcut
                        .map(|s| KbdGroup::from_shortcut(&keybindings.display_for(s), p).compact()),
                )
                .into_any_element()
        }
        CanvasEntry::Submenu(cat) => div()
            .id(("behavior-cat", idx))
            .role(Role::MenuItem)
            .flex()
            .flex_none()
            .items_center()
            .justify_between()
            .gap_2()
            .h(ui_px(28.))
            .mx_1()
            .px_2()
            .rounded_md()
            .cursor_pointer()
            .text_color(p.text)
            .hover(move |s| s.bg(p.panel))
            .child(div().truncate().child(cat))
            .child(icon_sized("right", p.dim, 13.))
            .on_click(cx.listener(move |h, _, _, cx| {
                if let Some(m) = &mut h.model.behaviors.view.menu {
                    m.category = Some(cat);
                    m.context = false;
                }
                cx.notify();
            }))
            .into_any_element(),
        CanvasEntry::Back(cat) => div()
            .id("behavior-cat-back")
            .role(Role::MenuItem)
            .flex()
            .flex_none()
            .items_center()
            .gap_2()
            .h(ui_px(28.))
            .mx_1()
            .px_2()
            .rounded_md()
            .cursor_pointer()
            .font_weight(FontWeight::MEDIUM)
            .text_color(p.accent)
            .hover(move |s| s.bg(p.panel))
            .child(icon_sized("back", p.accent, 13.))
            .child(div().truncate().child(cat))
            .on_click(cx.listener(|h, _, _, cx| {
                if let Some(m) = &mut h.model.behaviors.view.menu {
                    m.category = None;
                }
                cx.notify();
            }))
            .into_any_element(),
        CanvasEntry::AddNode { title, op } => {
            let dot = cards::tint(&op, p);
            div()
                .id(("behavior-add-node", idx))
                .role(Role::MenuItem)
                .flex()
                .flex_none()
                .items_center()
                .justify_between()
                .gap_2()
                .h(ui_px(28.))
                .mx_1()
                .px_2()
                .rounded_md()
                .cursor_pointer()
                .text_color(p.text)
                .hover(move |s| s.bg(p.panel))
                .child(div().truncate().child(title))
                .child(div().size(px(8.)).rounded_full().flex_none().bg(dot))
                .on_click(cx.listener(move |h, _, w, cx| {
                    h.focus.focus(w, cx);
                    h.dispatch(
                        Command::Behavior(BehaviorCommand::InsertNode(title, op.clone())),
                        w,
                        cx,
                    );
                }))
                .into_any_element()
        }
    }
}
/// Clamp a popup origin `(x, y)` so the menu stays inside the viewport with `margin` padding.
fn clamp_menu_position(
    pos: (f32, f32),
    menu_size: (f32, f32),
    viewport: (f32, f32),
    margin: f32,
) -> (f32, f32) {
    let available_w = (viewport.0 - 2.0 * margin).max(0.0);
    let available_h = (viewport.1 - 2.0 * margin).max(0.0);
    let clamped_w = menu_size.0.min(available_w);
    let clamped_h = menu_size.1.min(available_h);
    let max_x = (viewport.0 - clamped_w - margin).max(margin);
    let max_y = (viewport.1 - clamped_h - margin).max(margin);
    (pos.0.clamp(margin, max_x), pos.1.clamp(margin, max_y))
}

#[cfg(test)]
mod tests {
    use super::clamp_menu_position;

    #[test]
    fn clamps_menu_inside_viewport_edges() {
        assert_eq!(
            clamp_menu_position((100., 120.), (200., 150.), (1200., 800.), 8.),
            (100., 120.)
        );
        // Past bottom-right edge snaps back cleanly with 8px margin.
        assert_eq!(
            clamp_menu_position((1150., 760.), (200., 150.), (1200., 800.), 8.),
            (992., 642.)
        );
        // Negative / out-of-bounds top-left clamps to margin.
        assert_eq!(
            clamp_menu_position((-10., 2.), (200., 150.), (1200., 800.), 8.),
            (8., 8.)
        );
        // Tiny viewport smaller than menu still pins to margin without panicking.
        assert_eq!(
            clamp_menu_position((50., 50.), (240., 400.), (180., 120.), 8.),
            (8., 8.)
        );
    }
}
