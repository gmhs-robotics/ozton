//! Tab 2: Dense Searchable Chrome DevTools Scope Inspector at playhead `t`.

use std::collections::BTreeSet;

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};
use ozton_analysis::mechanism_playback;
use ozton_log::JointUnit;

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
    s: &Session,
    t: f64,
    score: Option<&ozton_sim_core::ScoreRecord>,
    sim: Option<&SimStatus>,
    preview: Option<Div>,
    state: &mut StateUiState,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    window: &mut Window,
    cx: &mut Context<TechInspectorWindow>,
) -> Div {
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
    let mech_rows = build_mechanisms_section(s, t, &query, p);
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

fn build_pose_section(
    s: &Session,
    t: f64,
    query: &str,
    preview: Option<Div>,
    p: Palette,
) -> (String, Vec<AnyElement>) {
    let est = scene::estimate_at(s, t);
    let truth = sim_events::sim_truth_at(s, t);
    let loc = s.latest("LOCALIZATION", t);
    let registered = s.latest("LOCALIZATION_REGISTER", t).is_some();

    let mut kv_rows: Vec<AnyElement> = Vec::new();
    let mut add_kv = |label: &str, val: String, color: Rgba| {
        if matches_filter(query, &["pose", "localization", label, &val]) {
            kv_rows.push(scope_row(label, val, color, p).into_any_element());
        }
    };

    if let Some(e) = est {
        add_kv(
            "Estimate (X, Y, θ)",
            format!("{:+.3}, {:+.3} m · {:+.1}°", e.x, e.y, e.h.to_degrees()),
            p.text,
        );
    }
    if let Some(tr) = &truth {
        add_kv(
            "Truth (X, Y, θ)",
            format!(
                "{:+.3}, {:+.3} m · {:+.1}° (Z {:+.3} m)",
                tr.pose.x,
                tr.pose.y,
                tr.pose.heading.to_degrees(),
                tr.pose.z
            ),
            p.text,
        );
        add_kv(
            "Velocity (Fwd, Lat, ω)",
            format!(
                "{:+.2}, {:+.2} m/s · {:+.1}°/s",
                tr.v_fwd_mps,
                tr.v_right_mps,
                tr.omega_radps.to_degrees()
            ),
            p.text,
        );
    }
    let mut summary = String::new();
    if let (Some(e), Some(tr)) = (est, &truth) {
        let pos_mm = (e.x - tr.pose.x).hypot(e.y - tr.pose.y) * 1000.0;
        let head_deg = ((e.h - tr.pose.heading).to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
        summary = format!("Δ {pos_mm:.1} mm · {head_deg:+.1}°");
        let pos_col = if pos_mm > 75.0 {
            p.red
        } else if pos_mm > 35.0 {
            p.yellow
        } else {
            p.text
        };
        let head_col = if head_deg.abs() > 10.0 {
            p.red
        } else if head_deg.abs() > 4.0 {
            p.yellow
        } else {
            p.text
        };
        add_kv("Position Error", format!("{pos_mm:.1} mm"), pos_col);
        add_kv("Heading Error", format!("{head_deg:+.2}°"), head_col);
    }

    let est_name = loc
        .map(|r| r.text("estimator"))
        .filter(|s| !s.is_empty())
        .unwrap_or("—");
    let reg_str = if registered {
        "registered"
    } else {
        "unregistered"
    };
    add_kv(
        "Estimator / Registration",
        format!("{est_name} · {reg_str}"),
        if registered { p.text } else { p.yellow },
    );

    if let Some(r) = loc {
        add_kv(
            "Trust / Correction",
            format!("{} / {}", r.text("trust"), r.text("correction")),
            p.muted,
        );
    }

    let mut out: Vec<AnyElement> = Vec::new();
    if !kv_rows.is_empty() {
        if let Some(thumb) = preview.filter(|_| query.is_empty()) {
            out.push(
                div()
                    .flex()
                    .items_start()
                    .gap_2()
                    .child(div().flex_1().min_w_0().flex().flex_col().children(kv_rows))
                    .child(
                        div()
                            .p_1p5()
                            .flex_none()
                            .border_l_1()
                            .border_color(with_alpha(p.border, 0.55))
                            .child(thumb),
                    )
                    .into_any_element(),
            );
        } else {
            out.extend(kv_rows);
        }
    }

    // Range Sensors sub-table
    let mut range_rows: Vec<AnyElement> = Vec::new();
    for i in 0..8 {
        let Some(r) = s.latest(&format!("LOCALIZATION_RANGE [index={i}]"), t) else {
            continue;
        };
        let status = r.text("status");
        let dist = r
            .num("distance_m")
            .map_or("—".into(), |v| format!("{v:.3}"));
        let pred = r
            .num("predicted_m")
            .map_or("—".into(), |v| format!("{v:.3}"));
        let resid = r
            .num("residual_m")
            .map_or("—".into(), |v| format!("{:+.1}", v * 1000.0));
        let reason = r.text("reason");
        let label = format!("range[{i}]");
        if !matches_filter(query, &["range", "sensor", &label, status, reason]) {
            continue;
        }
        let st_col = if status == "rejected" {
            p.yellow
        } else {
            p.muted
        };
        range_rows.push(
            div()
                .flex()
                .items_center()
                .h(ui_px(22.))
                .px_2p5()
                .border_b_1()
                .border_color(with_alpha(p.border, 0.4))
                .font_family(theme::mono_font())
                .text_size(ui_px(10.5))
                .child(div().w(ui_px(64.)).text_color(p.text).child(label))
                .child(
                    div()
                        .w(ui_px(76.))
                        .text_color(st_col)
                        .child(status.to_owned()),
                )
                .child(
                    div()
                        .w(ui_px(68.))
                        .text_color(p.text)
                        .child(format!("{dist} m")),
                )
                .child(
                    div()
                        .w(ui_px(68.))
                        .text_color(p.dim)
                        .child(format!("{pred} m")),
                )
                .child(
                    div()
                        .w(ui_px(72.))
                        .text_color(p.muted)
                        .child(format!("{resid} mm")),
                )
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_color(p.dim)
                        .truncate()
                        .child(reason.to_owned()),
                )
                .into_any_element(),
        );
    }
    if !range_rows.is_empty() {
        out.push(
            div()
                .flex()
                .items_center()
                .h(ui_px(20.))
                .px_2p5()
                .bg(with_alpha(p.raised, 0.5))
                .border_b_1()
                .border_color(p.border)
                .font_family(theme::mono_font())
                .text_size(ui_px(9.5))
                .text_color(p.dim)
                .child(div().w(ui_px(64.)).child("RANGE"))
                .child(div().w(ui_px(76.)).child("STATUS"))
                .child(div().w(ui_px(68.)).child("MEAS"))
                .child(div().w(ui_px(68.)).child("PRED"))
                .child(div().w(ui_px(72.)).child("RESID"))
                .child(div().flex_1().child("REASON"))
                .into_any_element(),
        );
        out.extend(range_rows);
    }

    (summary, out)
}

fn build_motion_section(s: &Session, t: f64, query: &str, p: Palette) -> (String, Vec<AnyElement>) {
    let Some(path_id) = s.active_path_id(t) else {
        if matches_filter(query, &["motion", "path", "idle"]) {
            return (
                "idle".into(),
                vec![scope_row("Active Path", "none at playhead", p.dim, p).into_any_element()],
            );
        }
        return (String::new(), Vec::new());
    };
    let plan = s.latest("PATH_PLAN", t);
    let tick = s
        .latest("PATH_TICK", t)
        .filter(|r| r.unsigned("path_id") == Some(path_id));
    let end = s
        .latest("PATH_END", t)
        .filter(|r| r.unsigned("path_id") == Some(path_id));
    let state_str = match end {
        Some(e) => e.text("state"),
        None => "executing",
    };

    let mut rows: Vec<AnyElement> = Vec::new();
    let mut add = |label: &str, val: String, col: Rgba| {
        if matches_filter(query, &["motion", "path", "wheel", "dt", label, &val]) {
            rows.push(scope_row(label, val, col, p).into_any_element());
        }
    };

    let guidance = plan
        .map(|r| r.text("guidance"))
        .filter(|g| !g.is_empty())
        .unwrap_or("—");
    add(
        "Path ID / Guidance",
        format!("#{path_id} · {guidance} ({state_str})"),
        if state_str == "complete" || state_str == "executing" {
            p.text
        } else {
            p.red
        },
    );

    if let (Some(len), Some(prog)) = (
        plan.and_then(|r| r.num("length_m")),
        tick.and_then(|r| r.num("progress_m")),
    ) {
        let pct = (prog / len.max(1e-4) * 100.0).clamp(0.0, 100.0);
        add(
            "Progress / Length",
            format!("{prog:.3} / {len:.3} m ({pct:.0}%)"),
            p.text,
        );
    }
    if let Some(tk) = tick {
        if let Some(cross_mm) = tk.num("cross_m").map(|v| v * 1000.0) {
            let col = if cross_mm.abs() > 50.0 {
                p.yellow
            } else {
                p.text
            };
            add("Cross-Track Error", format!("{cross_mm:+.1} mm"), col);
        }
        if let Some(err_mm) = tk.num("error_m").map(|v| v * 1000.0) {
            add("Remaining Target Error", format!("{err_mm:.1} mm"), p.text);
        }
        if let Some(h_deg) = tk.num("heading_error_rad").map(f64::to_degrees) {
            let col = if h_deg.abs() > 10.0 { p.yellow } else { p.text };
            add("Heading Error", format!("{h_deg:+.2}°"), col);
        }
        if let (Some(req_l), Some(act_l)) = (tk.num("requested_left_mps"), tk.num("left_mps")) {
            add(
                "Left Wheel (req / cmd)",
                format!("{req_l:+.2} / {act_l:+.2} m/s"),
                p.text,
            );
        }
        if let (Some(req_r), Some(act_r)) = (tk.num("requested_right_mps"), tk.num("right_mps")) {
            add(
                "Right Wheel (req / cmd)",
                format!("{req_r:+.2} / {act_r:+.2} m/s"),
                p.text,
            );
        }
        if let Some(dt_us) = tk.num("dt_us") {
            let col = if dt_us > 15_000.0 {
                p.red
            } else if dt_us > 11_000.0 {
                p.yellow
            } else {
                p.text
            };
            add(
                "Control Loop dt",
                format!("{:.2} ms ({dt_us:.0} us)", dt_us / 1000.0),
                col,
            );
        }
    }

    (format!("#{path_id} · {state_str}"), rows)
}

fn build_ports_section(
    s: &Session,
    t: f64,
    sim: Option<&SimStatus>,
    query: &str,
    show_empty: bool,
    p: Palette,
) -> (String, Vec<AnyElement>) {
    let live_motors = sim.map(|st| &st.hardware.motors);
    let mut active_count = 0usize;
    let mut fault_count = 0usize;
    let mut table_rows: Vec<AnyElement> = Vec::new();

    for port in 1u8..=21 {
        let row = s
            .port_streams
            .get(&port)
            .into_iter()
            .flatten()
            .filter_map(|k| s.latest(k, t))
            .max_by(|a, b| a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0)));
        let live_m = live_motors.as_ref().and_then(|m| m.get(&port));

        if row.is_none() && live_m.is_none() {
            if !show_empty {
                continue;
            }
            let port_str = format!("P{port:02}");
            if !matches_filter(query, &["port", &port_str, "empty"]) {
                continue;
            }
            table_rows.push(port_table_row(
                port_str,
                "—".into(),
                "—".into(),
                p.dimmer,
                "—".into(),
                "—".into(),
                "—".into(),
                p,
            ));
            continue;
        }
        active_count += 1;

        let kind = row.map_or("MOTOR", |r| r.kind.as_str());
        let name = row
            .and_then(|r| r.label("name"))
            .filter(|n| !n.is_empty())
            .unwrap_or("");
        let type_str = if name.is_empty() {
            kind.to_owned()
        } else {
            format!("{kind} ({name})")
        };

        let stale = row.is_some_and(|r| t - r.time.unwrap_or(t) > 1.0);
        let read_err = row.is_some_and(|r| {
            r.value("read_ok") == Some(FieldValue::Bool(false)) || r.num("read_ok") == Some(0.0)
        });
        let temp_c = live_m
            .and_then(|m| m.temperature_c)
            .or_else(|| row.and_then(|r| r.num("temp_c")));
        let current_a = live_m
            .and_then(|m| m.current_a)
            .or_else(|| row.and_then(|r| r.num("current_a")));
        let rpm = live_m
            .and_then(|m| m.rpm)
            .or_else(|| row.and_then(|r| r.num("rpm")));

        let over_temp = live_m.is_some_and(|m| m.over_temp)
            || row.is_some_and(|r| {
                r.num("over_temp") == Some(1.0)
                    || r.value("over_temp") == Some(FieldValue::Bool(true))
            })
            || temp_c.is_some_and(|c| c >= 55.0);
        let current_limited = live_m.is_some_and(|m| m.current_limited)
            || row.is_some_and(|r| {
                r.num("current_limited") == Some(1.0)
                    || r.value("current_limited") == Some(FieldValue::Bool(true))
            });

        let (status_str, status_col) = if read_err {
            fault_count += 1;
            ("ERR", p.red)
        } else if over_temp {
            fault_count += 1;
            ("HOT", p.red)
        } else if current_limited {
            fault_count += 1;
            ("LIMIT", p.yellow)
        } else if stale {
            fault_count += 1;
            ("STALE", p.yellow)
        } else {
            ("OK", p.dim)
        };

        let val_str = if let Some(rpm) = rpm {
            format!("{rpm:+.0} rpm")
        } else if let Some(r) = row {
            if let Some(d) = r.num("distance_mm") {
                format!("{d:.0} mm")
            } else if let Some(d) = r.num("distance_m") {
                format!("{d:.3} m")
            } else if let Some(yaw) = r.num("yaw_rad") {
                format!("{:+.1}°", yaw.to_degrees())
            } else if let Some(deg) = r.num("position_deg") {
                format!("{deg:+.1}°")
            } else {
                "—".into()
            }
        } else {
            "—".into()
        };
        let cur_str = current_a.map_or("—".into(), |a| format!("{a:.2} A"));
        let tmp_str = temp_c.map_or("—".into(), |c| format!("{c:.0}°C"));

        let port_str = format!("P{port:02}");
        if !matches_filter(
            query,
            &["port", "smart", &port_str, &type_str, status_str, &val_str],
        ) {
            continue;
        }

        table_rows.push(port_table_row(
            port_str,
            type_str,
            status_str.into(),
            status_col,
            val_str,
            cur_str,
            tmp_str,
            p,
        ));
    }

    if table_rows.is_empty() {
        return (String::new(), Vec::new());
    }

    let mut out = vec![div()
        .flex()
        .items_center()
        .h(ui_px(20.))
        .px_2p5()
        .bg(with_alpha(p.raised, 0.5))
        .border_b_1()
        .border_color(p.border)
        .font_family(theme::mono_font())
        .text_size(ui_px(9.5))
        .text_color(p.dim)
        .child(div().w(ui_px(44.)).child("PORT"))
        .child(div().flex_1().min_w_0().child("TYPE"))
        .child(div().w(ui_px(54.)).child("STATUS"))
        .child(div().w(ui_px(88.)).child("VAL / RPM"))
        .child(div().w(ui_px(64.)).child("CURRENT"))
        .child(div().w(ui_px(52.)).child("TEMP"))
        .into_any_element()];
    out.extend(table_rows);

    let summary = if fault_count > 0 {
        format!("{active_count} active · {fault_count} fault")
    } else {
        format!("{active_count} active")
    };
    (summary, out)
}

#[allow(clippy::too_many_arguments)]
fn port_table_row(
    port: String,
    kind: String,
    status: String,
    status_col: Rgba,
    val: String,
    current: String,
    temp: String,
    p: Palette,
) -> AnyElement {
    let hot = status == "HOT";
    let faulted = matches!(status.as_str(), "ERR" | "HOT" | "LIMIT" | "STALE");
    div()
        .flex()
        .items_center()
        .h(ui_px(23.))
        .px_2p5()
        .border_b_1()
        .border_color(with_alpha(p.border, 0.45))
        .bg(if faulted {
            with_alpha(status_col, 0.08)
        } else {
            rgba(0)
        })
        .font_family(theme::mono_font())
        .text_size(ui_px(11.))
        .child(div().w(ui_px(44.)).text_color(p.text).child(port))
        .child(
            div()
                .flex_1()
                .min_w_0()
                .pr_2()
                .text_color(p.muted)
                .truncate()
                .child(kind),
        )
        .child(
            div()
                .w(ui_px(54.))
                .font_weight(if faulted {
                    FontWeight::BOLD
                } else {
                    FontWeight::NORMAL
                })
                .text_color(status_col)
                .child(status),
        )
        .child(div().w(ui_px(88.)).text_color(p.text).child(val))
        .child(div().w(ui_px(64.)).text_color(p.muted).child(current))
        .child(
            div()
                .w(ui_px(52.))
                .text_color(if hot { p.red } else { p.muted })
                .child(temp),
        )
        .into_any_element()
}

fn build_mechanisms_section(
    s: &Session,
    t: f64,
    query: &str,
    p: Palette,
) -> (String, Vec<AnyElement>) {
    let mut rows: Vec<AnyElement> = Vec::new();
    for sample in mechanism_playback::at(s, t) {
        let (scale, unit) = match sample.unit {
            JointUnit::Metres => (1000.0, "mm"),
            JointUnit::Radians => (180.0 / std::f64::consts::PI, "°"),
        };
        let pos = format!("{:+.1} {unit}", sample.position * scale);
        let vel = sample
            .velocity
            .map_or_else(|| "—".into(), |v| format!("{:+.1} {unit}/s", v * scale));
        let src = sample.source.label();
        if !matches_filter(query, &["mechanism", "joint", &sample.name, src]) {
            continue;
        }
        rows.push(
            div()
                .flex()
                .items_center()
                .h(ui_px(23.))
                .px_2p5()
                .border_b_1()
                .border_color(with_alpha(p.border, 0.45))
                .font_family(theme::mono_font())
                .text_size(ui_px(11.))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_color(p.text)
                        .truncate()
                        .child(sample.name.to_owned()),
                )
                .child(div().w(ui_px(92.)).text_color(p.text).child(pos))
                .child(div().w(ui_px(100.)).text_color(p.muted).child(vel))
                .child(div().w(ui_px(76.)).text_color(p.dim).child(src))
                .into_any_element(),
        );
    }
    if rows.is_empty() {
        return (String::new(), Vec::new());
    }
    let count = rows.len();
    let mut out = vec![div()
        .flex()
        .items_center()
        .h(ui_px(20.))
        .px_2p5()
        .bg(with_alpha(p.raised, 0.5))
        .border_b_1()
        .border_color(p.border)
        .font_family(theme::mono_font())
        .text_size(ui_px(9.5))
        .text_color(p.dim)
        .child(div().flex_1().child("JOINT"))
        .child(div().w(ui_px(92.)).child("POSITION"))
        .child(div().w(ui_px(100.)).child("VELOCITY"))
        .child(div().w(ui_px(76.)).child("SOURCE"))
        .into_any_element()];
    out.extend(rows);
    (format!("{count} joints"), out)
}

fn build_battery_competition_section(
    s: &Session,
    t: f64,
    score: Option<&ozton_sim_core::ScoreRecord>,
    query: &str,
    p: Palette,
) -> (String, Vec<AnyElement>) {
    let mut rows: Vec<AnyElement> = Vec::new();
    let mut add = |label: &str, val: String, col: Rgba| {
        if matches_filter(
            query,
            &["battery", "competition", "mode", "score", label, &val],
        ) {
            rows.push(scope_row(label, val, col, p).into_any_element());
        }
    };

    let mut summary = String::new();
    if let Some(bat) = s.latest("BATTERY", t) {
        if let Some(v) = bat.num("volts") {
            let col = if v < 11.5 {
                p.red
            } else if v < 12.2 {
                p.yellow
            } else {
                p.text
            };
            add("Battery Voltage", format!("{v:.2} V"), col);
            summary = format!("{v:.2} V");
        }
        if let Some(a) = bat.num("current_a") {
            add("Battery Current", format!("{a:.2} A"), p.text);
        }
        if let Some(cap) = bat.num("capacity") {
            let pct = cap * 100.0;
            let col = if pct < 20.0 {
                p.red
            } else if pct < 40.0 {
                p.yellow
            } else {
                p.text
            };
            add("Battery Capacity", format!("{pct:.0}%"), col);
            if !summary.is_empty() {
                summary.push_str(&format!(" · {pct:.0}%"));
            }
        }
    }

    if let Some(comp) = s.latest(s.competition_stream(), t) {
        let mode = comp.text("mode");
        if !mode.is_empty() {
            add("Competition Mode", mode.to_owned(), p.text);
        }
    }

    if let Some(sc) = score {
        let is_skills = matches!(
            sc.mode,
            ozton_sim_core::MatchMode::CodingSkills | ozton_sim_core::MatchMode::DriverSkills
        );
        let val = if is_skills {
            format!("Skills {}", sc.skills_score)
        } else {
            format!("Red {} · Blue {}", sc.red_score, sc.blue_score)
        };
        add("Match Score", val, p.text);
    }

    if let Some(tr) = sim_events::sim_truth_at(s, t) {
        let slip_col = if tr.slip_left_mps.abs() > 0.35 || tr.slip_right_mps.abs() > 0.35 {
            p.yellow
        } else {
            p.muted
        };
        add(
            "Wheel Slip (L / R)",
            format!("{:+.2} / {:+.2} m/s", tr.slip_left_mps, tr.slip_right_mps),
            slip_col,
        );
        if tr.colliding {
            add("Physical Contact", "colliding".into(), p.yellow);
        }
    }

    (summary, rows)
}
