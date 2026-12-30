//! Tab 2: Dense Searchable Chrome DevTools Scope Inspector at playhead `t`.

mod mechanisms;
mod ports;
mod pose;

use std::collections::BTreeSet;

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};
use ozton_log::JointUnit;
use ozton_scene::replay::Frame;

use self::{
    mechanisms::{build_battery_competition_section, build_mechanisms_section},
    ports::build_ports_section,
    pose::{build_motion_section, build_pose_section},
};
use super::{
    shared::{filter_chip, with_alpha},
    TechInspectorWindow,
};
use crate::{
    log::{FieldValue, Session},
    scene,
    sim::SimStatus,
    sim_events,
    theme::{self, ui_px, Palette},
    ui::{icons::icon_sized, interactive},
};

const ALL_SECTIONS: [&str; 5] = ["pose", "motion", "ports", "mechanisms", "battery"];

#[derive(Default)]
pub(super) struct StateUiState {
    pub(super) filter_input: Option<Entity<InputState>>,
    pub(super) collapsed: BTreeSet<&'static str>,
    pub(super) show_empty_ports: bool,
}

impl StateUiState {
    pub(super) fn ensure_filter(
        &mut self,
        window: &mut Window,
        cx: &mut Context<TechInspectorWindow>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.filter_input {
            return input.clone();
        }
        let input = cx.new(|cx| {
            InputState::new(window, cx).placeholder("Filter field, port, sensor, joint…")
        });
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        self.filter_input = Some(input.clone());
        input
    }

    pub(super) fn query(&self, cx: &App) -> String {
        self.filter_input
            .as_ref()
            .map(|i| i.read(cx).value().to_string())
            .unwrap_or_default()
    }
}

fn matches_filter(query: &str, haystacks: &[&str]) -> bool {
    if query.is_empty() {
        return true;
    }
    haystacks
        .iter()
        .any(|h| h.to_ascii_lowercase().contains(query))
}

fn scope_row(
    label: impl Into<String>,
    value: impl Into<String>,
    value_color: Rgba,
    p: Palette,
) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_3()
        .h(ui_px(24.))
        .px_2p5()
        .border_b_1()
        .border_color(with_alpha(p.border, 0.45))
        .child(
            div()
                .text_size(ui_px(11.5))
                .text_color(p.muted)
                .truncate()
                .child(label.into()),
        )
        .child(
            div()
                .font_family(theme::mono_font())
                .text_size(ui_px(11.5))
                .text_color(value_color)
                .truncate()
                .child(value.into()),
        )
}

fn scope_section(
    key: &'static str,
    title: &'static str,
    summary: String,
    collapsed: bool,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    body: Vec<AnyElement>,
) -> Div {
    div()
        .flex()
        .flex_col()
        .border_b_1()
        .border_color(p.border)
        .child(
            interactive(div().id(format!("state-sec-{key}")), p)
                .flex()
                .items_center()
                .justify_between()
                .h(ui_px(26.))
                .px_2()
                .bg(p.panel)
                .border_b_1()
                .border_color(if collapsed { rgba(0) } else { p.border })
                .hover(move |s| s.bg(p.raised))
                .on_click(move |_, _, cx| {
                    this_weak
                        .update(cx, |win, cx| {
                            if !win.state_ui.collapsed.remove(key) {
                                win.state_ui.collapsed.insert(key);
                            }
                            cx.notify();
                        })
                        .ok();
                })
                .child(
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .child(icon_sized(
                            if collapsed { "right" } else { "down" },
                            p.dim,
                            12.,
                        ))
                        .child(
                            div()
                                .text_size(ui_px(11.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child(title),
                        ),
                )
                .child(
                    div()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(10.5))
                        .text_color(p.dim)
                        .child(summary),
                ),
        )
        .when(!collapsed, |el| {
            el.child(div().flex().flex_col().children(body))
        })
}

#[allow(clippy::too_many_arguments)]
pub(super) fn render_state_tab(
    frame: Frame<'_>,
    score: Option<&ozton_simulator::ScoreRecord>,
    sim: Option<&SimStatus>,
    preview: Option<Div>,
    state: &mut StateUiState,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    window: &mut Window,
    cx: &mut Context<TechInspectorWindow>,
) -> Div {
    let s = frame.session();
    let t = frame.seconds;
    let filter_input = state.ensure_filter(window, cx);
    let query = filter_input.read(cx).value().trim().to_ascii_lowercase();
    let show_empty_ports = state.show_empty_ports;
    let all_collapsed = ALL_SECTIONS.iter().all(|k| state.collapsed.contains(k));

    let toolbar = div()
        .flex()
        .flex_none()
        .items_center()
        .gap_2()
        .px_2p5()
        .py_1p5()
        .bg(p.panel)
        .border_b_1()
        .border_color(p.border)
        .child(
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .flex_1()
                .max_w(ui_px(280.))
                .h(ui_px(24.))
                .px_2()
                .rounded_sm()
                .bg(p.bg)
                .border_1()
                .border_color(p.border)
                .child(icon_sized("search", p.dim, 12.))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_size(ui_px(11.5))
                        .child(Input::new(&filter_input).appearance(false)),
                ),
        )
        .child({
            let this = this_weak.clone();
            filter_chip(
                "state-empty-ports",
                "All 21 ports",
                show_empty_ports,
                p.accent,
                p,
            )
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.state_ui.show_empty_ports = !win.state_ui.show_empty_ports;
                    cx.notify();
                })
                .ok();
            })
        })
        .child({
            let this = this_weak.clone();
            filter_chip(
                "state-collapse-toggle",
                if all_collapsed {
                    "Expand all"
                } else {
                    "Collapse all"
                },
                false,
                p.accent,
                p,
            )
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    if all_collapsed {
                        win.state_ui.collapsed.clear();
                    } else {
                        win.state_ui.collapsed.extend(ALL_SECTIONS);
                    }
                    cx.notify();
                })
                .ok();
            })
        });

    let mut sections: Vec<AnyElement> = Vec::new();

    // 1. Pose & Localization
    let pose_rows = build_pose_section(s, t, &query, preview, p);
    if !pose_rows.1.is_empty() {
        sections.push(
            scope_section(
                "pose",
                "Pose & Localization",
                pose_rows.0,
                state.collapsed.contains("pose") && query.is_empty(),
                this_weak.clone(),
                p,
                pose_rows.1,
            )
            .into_any_element(),
        );
    }

    // 2. Active Motion Command
    let motion_rows = build_motion_section(s, t, &query, p);
    if !motion_rows.1.is_empty() {
        sections.push(
            scope_section(
                "motion",
                "Active Motion Command",
                motion_rows.0,
                state.collapsed.contains("motion") && query.is_empty(),
                this_weak.clone(),
                p,
                motion_rows.1,
            )
            .into_any_element(),
        );
    }

    // 3. Smart Ports (1-21)
    let ports_rows = build_ports_section(s, t, sim, &query, show_empty_ports, p);
    if !ports_rows.1.is_empty() {
        sections.push(
            scope_section(
                "ports",
                "Smart Ports (1–21)",
                ports_rows.0,
                state.collapsed.contains("ports") && query.is_empty(),
                this_weak.clone(),
                p,
                ports_rows.1,
            )
            .into_any_element(),
        );
    }

    // 4. Mechanisms & Joints
    let mech_rows = build_mechanisms_section(frame, &query, p);
    if !mech_rows.1.is_empty() {
        sections.push(
            scope_section(
                "mechanisms",
                "Mechanisms & Joints",
                mech_rows.0,
                state.collapsed.contains("mechanisms") && query.is_empty(),
                this_weak.clone(),
                p,
                mech_rows.1,
            )
            .into_any_element(),
        );
    }

    // 5. Battery & Robot Mode
    let bat_rows = build_battery_competition_section(s, t, score, &query, p);
    if !bat_rows.1.is_empty() {
        sections.push(
            scope_section(
                "battery",
                "Battery & Robot Mode",
                bat_rows.0,
                state.collapsed.contains("battery") && query.is_empty(),
                this_weak,
                p,
                bat_rows.1,
            )
            .into_any_element(),
        );
    }

    div()
        .flex_1()
        .min_h_0()
        .min_w_0()
        .flex()
        .flex_col()
        .child(toolbar)
        .child(
            div()
                .id("state-scope-scroll")
                .flex_1()
                .min_h_0()
                .overflow_y_scroll()
                .flex()
                .flex_col()
                .children(sections),
        )
}
