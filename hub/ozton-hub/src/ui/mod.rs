//! Reusable, zero-cost GPUI primitives for Ozton Hub.
//!
//! Every primitive uses the builder / `IntoElement` pattern over GPUI `Div` / `Stateful<Div>`
//! with semantic [`crate::theme::Palette`] tokens, consistent keyboard focus rings,
//! and AccessKit roles.

// Primitives in this binary-crate UI kit are exported for incremental adoption across workspaces.
#![allow(dead_code, unused_imports)]

pub(crate) mod button;
pub(crate) mod button_group;
pub(crate) mod card;
pub(crate) mod context_menu;
pub(crate) mod form;
pub(crate) mod icons;
pub(crate) mod kbd;
pub(crate) mod rail;
pub(crate) mod segment;
pub(crate) mod status_bar;
pub(crate) mod switch;
pub(crate) mod tabs;
pub(crate) mod tooltip;

pub(crate) use button::{Button, ButtonBuilder, ButtonSize};
pub(crate) use button_group::ButtonGroup;
pub(crate) use card::{section_block, setting_row, Card, SectionBlock, SettingRow};
pub(crate) use context_menu::{ContextMenu, MenuAction, MenuItem};
pub(crate) use form::Form;
use gpui::{prelude::*, *};
pub(crate) use icons::{brand, icon, icon_sized};
pub(crate) use kbd::{kbd_cap, parse_shortcut, Kbd, KbdGroup};
pub(crate) use rail::{vertical_rail, RailItem};
pub(crate) use segment::{segment, segmented_choices, segments, SegmentedControl};
pub(crate) use status_bar::{status_separator, StatusBar, StatusItem, STATUS_BAR_HEIGHT};
pub(crate) use switch::{checkbox, toggle_switch, Checkbox, Switch};
pub(crate) use tabs::{TabBar, TabItem};
pub(crate) use tooltip::{tooltip, tooltip_with_kbd};

use crate::theme::Palette;

/// Attach pointer cursor, keyboard tab stop, default mouse-down suppression,
/// and an inset accent focus-visible ring to an interactive element.
pub(crate) fn interactive(el: Stateful<Div>, p: Palette) -> Stateful<Div> {
    el.cursor_pointer()
        .tab_index(0)
        .on_any_mouse_down(|_, window, _| window.prevent_default())
        .focus_visible(move |s| {
            s.shadow(vec![BoxShadow::new(px(0.), px(0.), p.accent.into())
                .spread_radius(px(2.))
                .inset()])
        })
}

/// Convert a boolean state into an AccessKit `Toggled` attribute.
pub(crate) fn toggled(active: bool) -> gpui::accesskit::Toggled {
    if active {
        gpui::accesskit::Toggled::True
    } else {
        gpui::accesskit::Toggled::False
    }
}
