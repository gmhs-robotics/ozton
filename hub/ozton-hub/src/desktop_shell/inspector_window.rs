//! Pop-out technical Robot Inspector window for full state visualization.
use ozton_analysis::{analysis, mechanism_playback};
use ozton_log::JointUnit;

use super::*;
use crate::{log::FieldValue, scene, theme};

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum InspectorTab {
    #[default]
    Overview,
    Hardware,
    Motion,
    Log,
}

impl InspectorTab {
    const ALL: [(Self, &'static str); 4] = [
        (Self::Overview, "Overview"),
        (Self::Hardware, "Hardware"),
        (Self::Motion, "Motion"),
        (Self::Log, "Log"),
    ];
}

struct TechInspectorWindow {
    owner: WeakEntity<Hub>,
    tab: InspectorTab,
}

fn kv_row(label: impl Into<String>, value: impl Into<String>, p: Palette, color: Rgba) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_3()
        .py_1()
        .border_b_1()
        .border_color(p.border)
        .child(div().text_size(px(12.)).text_color(p.dim).child(label.into()))
        .child(
            div()
                .font_family(theme::mono_font())
                .text_size(px(12.))
                .text_color(color)
                .child(value.into()),
        )
}

fn card(title: &'static str, p: Palette, body: Vec<AnyElement>) -> Div {
    div()
        .flex()
        .flex_col()
        .rounded_lg()
        .border_1()
        .border_color(p.border)
        .bg(p.panel)
        .overflow_hidden()
        .child(
            div()
                .px_3()
                .py_2()
                .border_b_1()
                .border_color(p.border)
                .text_size(px(11.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.accent)
                .child(title),
        )
        .child(div().flex().flex_col().px_3().py_2().gap_1().children(body))
}

impl Render for TechInspectorWindow {
    fn render(&mut self, w: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let active_tab = self.tab;
        let this_weak = cx.weak_entity();
        self.owner
            .update(cx, |hub, _cx| {
                let p = Palette::new(hub.model.prefs.light, hub.model.prefs.accent);
                let current_id = hub.model.field.active;
                let tab = current_id.and_then(|id| hub.model.field.tabs.iter().find(|t| t.id == id));
                let title = tab.map_or("No active session".to_owned(), |t| t.title());
                let t = tab.map_or(0.0, |t| t.replay.t);
                let session = tab.and_then(|t| match &t.data {
                    Some(Data::Telemetry(d)) => d.session.clone(),
                    _ => None,
                });
                let sim = tab.and_then(|t| match &t.source {
                    Source::Simulation(s) => Some(s.as_ref()),
                    _ => None,
                });

                let mut tab_bar = div()
                    .flex()
                    .items_center()
                    .gap_1()
                    .px_3()
                    .h(px(38.))
                    .bg(p.panel)
                    .border_b_1()
                    .border_color(p.border);
                for (id, label) in InspectorTab::ALL {
                    let selected = id == active_tab;
                    tab_bar = tab_bar.child(
                        div()
                            .id(("insp-tab", id as usize))
                            .px_2p5()
                            .py_1()
                            .rounded_md()
                            .cursor_pointer()
                            .text_size(px(12.))
                            .font_weight(if selected {
                                FontWeight::SEMIBOLD
                            } else {
                                FontWeight::MEDIUM
                            })
                            .bg(if selected { p.raised } else { rgba(0x00000000) })
                            .text_color(if selected { p.accent } else { p.muted })
                            .hover(move |s| s.bg(p.raised).text_color(p.text))
                            .child(label)
                            .on_click({
                                let this_weak = this_weak.clone();
                                move |_, _, cx| {
                                    this_weak
                                        .update(cx, |this, cx| {
                                            this.tab = id;
                                            cx.notify();
                                        })
                                        .ok();
                                }
                            }),
                    );
                }

                let mut sections: Vec<AnyElement> = Vec::new();
                if let Some(s) = &session {
                    match active_tab {
                        InspectorTab::Overview => {
                            let est = scene::estimate_at(s, t).map(|pos| (pos.x, pos.y, pos.h));
                            let truth = crate::sim_events::sim_truth_at(s, t);
                            let mut pose_rows: Vec<AnyElement> = Vec::new();
                            if let Some(tr) = &truth {
                                pose_rows.push(
                                    kv_row(
                                        "True X / Y (m)",
                                        format!("{:+.3}, {:+.3}", tr.pose.x, tr.pose.y),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                );
                                pose_rows.push(
                                    kv_row(
                                        "True X / Y (in)",
                                        format!(
                                            "{:+.1}, {:+.1}",
                                            tr.pose.x * 39.3701,
                                            tr.pose.y * 39.3701
                                        ),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                );
                                pose_rows.push(
                                    kv_row(
                                        "True Z (m)",
                                        format!("{:+.3}", tr.pose.z),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                );
                                pose_rows.push(
                                    kv_row(
                                        "Heading",
                                        format!("{:+.2}°", tr.pose.heading.to_degrees()),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                );
                                pose_rows.push(
                                    kv_row(
                                        "Pitch / Roll",
                                        format!(
                                            "{:+.1}° / {:+.1}°",
                                            tr.pose.pitch.to_degrees(),
                                            tr.pose.roll.to_degrees()
                                        ),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                );
                            }
                            if let Some((ex, ey, eh)) = est {
                                pose_rows.push(
                                    kv_row(
                                        "Est. X / Y (m)",
                                        format!("{ex:+.3}, {ey:+.3}"),
                                        p,
                                        p.accent,
                                    )
                                    .into_any_element(),
                                );
                                pose_rows.push(
                                    kv_row(
                                        "Est. Heading",
                                        format!("{:+.2}°", eh.to_degrees()),
                                        p,
                                        p.accent,
                                    )
                                    .into_any_element(),
                                );
                                if let Some(tr) = &truth {
                                    let mm = (ex - tr.pose.x).hypot(ey - tr.pose.y) * 1000.0;
                                    let deg = ((eh - tr.pose.heading).to_degrees() + 180.0)
                                        .rem_euclid(360.0)
                                        - 180.0;
                                    pose_rows.push(
                                        kv_row(
                                            "Loc Error",
                                            format!("{mm:.1} mm · {deg:+.2}°"),
                                            p,
                                            if mm > 50.0 { p.yellow } else { p.green },
                                        )
                                        .into_any_element(),
                                    );
                                }
                            }
                            if pose_rows.is_empty() {
                                pose_rows.push(
                                    div()
                                        .text_size(px(12.))
                                        .text_color(p.dim)
                                        .child("No pose sample at current time")
                                        .into_any_element(),
                                );
                            }
                            sections.push(card("POSE & LOCALIZATION", p, pose_rows).into_any_element());

                            if let Some(tr) = &truth {
                                let slipping =
                                    tr.slip_left_mps.abs() > 0.08 || tr.slip_right_mps.abs() > 0.08;
                                sections.push(
                                    card(
                                        "MOTION & CONTACT",
                                        p,
                                        vec![
                                            kv_row(
                                                "Velocity (fwd / lat)",
                                                format!(
                                                    "{:+.2} / {:+.2} m/s",
                                                    tr.v_fwd_mps, tr.v_right_mps
                                                ),
                                                p,
                                                p.text,
                                            )
                                            .into_any_element(),
                                            kv_row(
                                                "Angular Vel",
                                                format!("{:+.1}°/s", tr.omega_radps.to_degrees()),
                                                p,
                                                p.text,
                                            )
                                            .into_any_element(),
                                            kv_row(
                                                "Wheel Slip (L / R)",
                                                format!(
                                                    "{:+.2} / {:+.2} m/s",
                                                    tr.slip_left_mps, tr.slip_right_mps
                                                ),
                                                p,
                                                if slipping { p.yellow } else { p.text },
                                            )
                                            .into_any_element(),
                                            kv_row(
                                                "Contact",
                                                if tr.colliding { "YES" } else { "No" },
                                                p,
                                                if tr.colliding { p.yellow } else { p.dim },
                                            )
                                            .into_any_element(),
                                        ],
                                    )
                                    .into_any_element(),
                                );
                            }

                            if let Some(sc) = crate::sim_events::sim_score_at(s, t) {
                                let mut rows = vec![
                                    kv_row(
                                        "Red / Blue",
                                        format!("{} / {}", sc.red_score, sc.blue_score),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                    kv_row(
                                        "Skills",
                                        sc.skills_score.to_string(),
                                        p,
                                        p.accent,
                                    )
                                    .into_any_element(),
                                    kv_row(
                                        "Placed Pins / Cups",
                                        format!("{} / {}", sc.placed_pins, sc.placed_cups),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                    kv_row(
                                        "Midfield R / B",
                                        format!(
                                            "{} / {}",
                                            sc.red_midfield_robots, sc.blue_midfield_robots
                                        ),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element(),
                                ];
                                if let Some(pieces) = crate::sim_events::sim_pieces_at(s, t) {
                                    rows.push(
                                        kv_row(
                                            "Active Field Pieces",
                                            pieces.len().to_string(),
                                            p,
                                            p.text,
                                        )
                                        .into_any_element(),
                                    );
                                }
                                sections.push(card("MATCH & SCORE", p, rows).into_any_element());
                            }

                            let mut sys_rows = vec![
                                kv_row("Cursor", format!("{t:.3} s"), p, p.accent)
                                    .into_any_element(),
                                kv_row(
                                    "Field Registered",
                                    if s.latest("LOCALIZATION_REGISTER", t).is_some() {
                                        "Yes"
                                    } else {
                                        "No"
                                    },
                                    p,
                                    if s.latest("LOCALIZATION_REGISTER", t).is_some() {
                                        p.green
                                    } else {
                                        p.yellow
                                    },
                                )
                                .into_any_element(),
                            ];
                            if let Some(row) = s.latest("BATTERY", t) {
                                if let (Some(v), Some(a), Some(c)) = (
                                    row.num("volts"),
                                    row.num("current_a"),
                                    row.num("capacity"),
                                ) {
                                    sys_rows.push(
                                        kv_row(
                                            "Battery",
                                            format!("{v:.2} V · {a:.1} A · {:.0}%", c * 100.0),
                                            p,
                                            p.text,
                                        )
                                        .into_any_element(),
                                    );
                                }
                            }
                            if let Some(sim) = sim {
                                if let Some(view) = sim.view() {
                                    sys_rows.push(
                                        kv_row(
                                            "Log Buffer",
                                            format!(
                                                "{} records · {:.1} KiB",
                                                view.rows,
                                                view.bytes as f64 / 1024.0
                                            ),
                                            p,
                                            p.muted,
                                        )
                                        .into_any_element(),
                                    );
                                }
                                if let Some(st) = sim.status().and_then(|st| st.stats) {
                                    sys_rows.push(
                                        kv_row(
                                            "Host Process",
                                            if st.memory_rss_kib != 0 {
                                                format!(
                                                    "CPU {:.0}% · {:.1} MiB · {:.2}×",
                                                    st.cpu_usage_pct,
                                                    st.memory_rss_kib as f64 / 1024.0,
                                                    st.realtime_ratio
                                                )
                                            } else {
                                                format!("{:.2}× realtime", st.realtime_ratio)
                                            },
                                            p,
                                            p.muted,
                                        )
                                        .into_any_element(),
                                    );
                                }
                            }
                            sections.push(card("SYSTEM & SESSION", p, sys_rows).into_any_element());
                        }
                        InspectorTab::Hardware => {
                            let mut port_cells = Vec::new();
                            for port in 1u8..=21 {
                                let row = s
                                    .port_streams
                                    .get(&port)
                                    .into_iter()
                                    .flatten()
                                    .filter_map(|k| s.latest(k, t))
                                    .max_by(|a, b| {
                                        a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0))
                                    });
                                let color = match row {
                                    Some(r) if t - r.time.unwrap_or(t) > 1.0 => p.dim,
                                    Some(r)
                                        if r.value("read_ok") == Some(FieldValue::Bool(false)) =>
                                    {
                                        p.red
                                    }
                                    Some(r) if r.kind == "MOTOR" => p.blue,
                                    Some(_) => p.green,
                                    None => p.dimmer,
                                };
                                port_cells.push(
                                    div()
                                        .w(px(46.))
                                        .h(px(28.))
                                        .flex()
                                        .items_center()
                                        .justify_center()
                                        .rounded_sm()
                                        .border_1()
                                        .border_color(p.border)
                                        .bg(p.bg)
                                        .font_family(theme::mono_font())
                                        .text_size(px(11.))
                                        .text_color(color)
                                        .child(format!("{port:02}"))
                                        .into_any_element(),
                                );
                            }
                            sections.push(
                                card(
                                    "SMART PORTS (1–21)",
                                    p,
                                    vec![div()
                                        .flex()
                                        .flex_wrap()
                                        .gap_1()
                                        .children(port_cells)
                                        .into_any_element()],
                            )
                            .into_any_element(),
                            );

                            let joints: Vec<AnyElement> = mechanism_playback::at(s, t)
                                .map(|sample| {
                                    let (scale, unit) = match sample.unit {
                                        JointUnit::Metres => (1000.0, "mm"),
                                        JointUnit::Radians => (180.0 / std::f64::consts::PI, "°"),
                                    };
                                    let vel = sample.velocity.map_or_else(
                                        || "—".to_owned(),
                                        |v| format!("{:+.1} {unit}/s", v * scale),
                                    );
                                    kv_row(
                                        format!("{} ({})", sample.name, sample.source.label()),
                                        format!("{:+.1} {unit} · {vel}", sample.position * scale),
                                        p,
                                        p.text,
                                    )
                                    .into_any_element()
                                })
                                .collect();
                            if !joints.is_empty() {
                                sections.push(card("MECHANISMS", p, joints).into_any_element());
                            }

                            if let Some(st) = sim.and_then(|sim| sim.status()) {
                                if !st.hardware.motors.is_empty() {
                                    let mrows = st
                                        .hardware
                                        .motors
                                        .iter()
                                        .map(|(port, r)| {
                                            let temp = r
                                                .temperature_c
                                                .map_or("—".into(), |v| format!("{v:.1}°C"));
                                            let amp = r
                                                .current_a
                                                .map_or("—".into(), |v| format!("{v:.1}A"));
                                            let rpm = if r.current_limited {
                                                "LIMIT".into()
                                            } else {
                                                r.rpm.map_or("—".into(), |v| format!("{v:.0} rpm"))
                                            };
                                            kv_row(
                                                format!("Port {port:02}"),
                                                format!("{temp} · {amp} · {rpm}"),
                                                p,
                                                if r.over_temp || r.current_limited {
                                                    p.yellow
                                                } else {
                                                    p.text
                                                },
                                            )
                                            .into_any_element()
                                        })
                                        .collect();
                                    sections.push(card("LIVE MOTORS", p, mrows).into_any_element());
                                }
                            }

                            let ranges: Vec<AnyElement> = (0..4)
                                .filter_map(|i| {
                                    let r = s.latest(&format!("LOCALIZATION_RANGE [index={i}]"), t)?;
                                    Some(
                                        kv_row(
                                            format!("Range {i}"),
                                            format!(
                                                "{} m · {}",
                                                r.display("distance_m"),
                                                r.text("status")
                                            ),
                                            p,
                                            p.text,
                                        )
                                        .into_any_element(),
                                    )
                                })
                                .collect();
                            if !ranges.is_empty() {
                                sections.push(card("RANGE SENSORS", p, ranges).into_any_element());
                            }
                        }
                        InspectorTab::Motion => {
                            if let Some(path_id) = s.active_path_id(t) {
                                let tick = s
                                    .latest("PATH_TICK", t)
                                    .filter(|r| r.num("path_id") == Some(path_id as f64));
                                let end = s
                                    .latest("PATH_END", t)
                                    .filter(|r| r.num("path_id") == Some(path_id as f64));
                                let mut rows = vec![kv_row(
                                    "Path ID",
                                    path_id.to_string(),
                                    p,
                                    p.accent,
                                )
                                .into_any_element()];
                                if let Some(end) = end {
                                    rows.push(
                                        kv_row(
                                            "Status",
                                            format!("{} {}", end.text("state"), end.text("reason")),
                                            p,
                                            if end.text("state") == "complete" {
                                                p.green
                                            } else {
                                                p.red
                                            },
                                        )
                                        .into_any_element(),
                                    );
                                }
                                if let Some(tick) = tick {
                                    for (label, key, scale, unit) in [
                                        ("Cross-track", "cross_m", 1000.0, "mm"),
                                        ("Pos Error", "error_m", 1000.0, "mm"),
                                        (
                                            "Heading Error",
                                            "heading_error_rad",
                                            180.0 / std::f64::consts::PI,
                                            "°",
                                        ),
                                        ("Forward Vel", "forward_mps", 1.0, "m/s"),
                                        ("Left Cmd", "requested_left_mps", 1.0, "m/s"),
                                        ("Right Cmd", "requested_right_mps", 1.0, "m/s"),
                                        ("Loop dt", "dt_us", 0.001, "ms"),
                                    ] {
                                        if let Some(v) = tick.num(key) {
                                            rows.push(
                                                kv_row(
                                                    label,
                                                    format!("{:.2} {unit}", v * scale),
                                                    p,
                                                    p.text,
                                                )
                                                .into_any_element(),
                                            );
                                        }
                                    }
                                }
                                sections.push(card("ACTIVE PATH", p, rows).into_any_element());
                            } else {
                                sections.push(
                                    div()
                                        .p_4()
                                        .rounded_lg()
                                        .border_1()
                                        .border_color(p.border)
                                        .bg(p.panel)
                                        .text_size(px(12.))
                                        .text_color(p.dim)
                                        .child("No active PATH_PLAN record at this timestamp.")
                                        .into_any_element(),
                                );
                            }
                        }
                        InspectorTab::Log => {
                            let events: Vec<AnyElement> = s
                                .event_indices
                                .iter()
                                .rev()
                                .take(40)
                                .map(|&idx| {
                                    let r = &s.rows[idx];
                                    let ts = r.time.unwrap_or(0.0);
                                    let title = analysis::event_title(r);
                                    let owner = self.owner.clone();
                                    div()
                                        .id(("ev-jump", idx))
                                        .flex()
                                        .items_center()
                                        .gap_2()
                                        .px_2()
                                        .py_1()
                                        .rounded_sm()
                                        .cursor_pointer()
                                        .hover(move |s| s.bg(p.raised))
                                        .child(
                                            div()
                                                .font_family(theme::mono_font())
                                                .text_size(px(11.))
                                                .text_color(p.accent)
                                                .child(format!("{ts:6.2}s")),
                                        )
                                        .child(
                                            div()
                                                .text_size(px(12.))
                                                .truncate()
                                                .child(title),
                                        )
                                        .on_click(move |_, _, cx| {
                                            owner
                                                .update(cx, |hub, cx| {
                                                    if let Some(id) = current_id {
                                                        if let Some(tab) = hub.model.field.tab_mut(id) {
                                                            tab.replay.seek(ts);
                                                        }
                                                    }
                                                    cx.notify();
                                                })
                                                .ok();
                                        })
                                        .into_any_element()
                                })
                                .collect();
                            sections.push(
                                card(
                                    "RECENT EVENTS (CLICK TO SEEK)",
                                    p,
                                    if events.is_empty() {
                                        vec![div()
                                            .text_size(px(12.))
                                            .text_color(p.dim)
                                            .child("No events recorded")
                                            .into_any_element()]
                                    } else {
                                        events
                                    },
                                )
                                .into_any_element(),
                            );
                        }
                    }
                } else {
                    sections.push(
                        div()
                            .p_4()
                            .rounded_lg()
                            .border_1()
                            .border_color(p.border)
                            .bg(p.panel)
                            .text_size(px(12.))
                            .text_color(p.dim)
                            .child("Start a simulation or open a recording to inspect robot telemetry.")
                            .into_any_element(),
                    );
                }

                div()
                    .size_full()
                    .flex()
                    .flex_col()
                    .bg(p.bg)
                    .text_color(p.text)
                    .font_family(theme::ui_font())
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .px_3()
                            .h(px(40.))
                            .bg(p.panel)
                            .border_b_1()
                            .border_color(p.border)
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .text_size(px(13.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .child(icon("info", p.accent))
                                    .child("Robot Inspector"),
                            )
                            .child(
                                div()
                                    .text_size(px(11.))
                                    .text_color(p.dim)
                                    .truncate()
                                    .child(title),
                            ),
                    )
                    .child(tab_bar)
                    .child(
                        div()
                            .id("tech-insp-scroll")
                            .flex_1()
                            .min_h_0()
                            .overflow_y_scroll()
                            .p_3()
                            .flex()
                            .flex_col()
                            .gap_3()
                            .children(sections),
                    )
            })
            .unwrap_or_else(|_| {
                w.remove_window();
                div()
            })
    }
}

impl Hub {
    pub(super) fn open_tech_inspector(&mut self, cx: &mut Context<Self>) {
        if self.inspector_window_open {
            return;
        }
        self.inspector_window_open = true;
        let owner = cx.weak_entity();
        let bounds = Bounds::centered(None, size(px(460.), px(680.)), cx);
        let open = cx.open_window(
            WindowOptions {
                window_bounds: Some(WindowBounds::Windowed(bounds)),
                window_min_size: Some(size(px(340.), px(420.))),
                ..Default::default()
            },
            move |window, cx| {
                window.set_window_title("Robot Inspector");
                let weak = owner.clone();
                window.on_window_should_close(cx, move |_, cx| {
                    weak.update(cx, |hub, cx| {
                        hub.inspector_window_open = false;
                        cx.notify();
                    })
                    .ok();
                    true
                });
                cx.new(|cx| {
                    if let Some(parent) = owner.upgrade() {
                        cx.observe(&parent, |_, _, cx| cx.notify()).detach();
                    }
                    TechInspectorWindow {
                        owner,
                        tab: InspectorTab::Overview,
                    }
                })
            },
        );
        cx.spawn(async move |weak, cx| {
            if let Err(error) = open.await {
                weak.update(cx, |hub, cx| {
                    hub.inspector_window_open = false;
                    hub.model.fail(error);
                    cx.notify();
                })
                .ok();
            }
        })
        .detach();
    }
}
