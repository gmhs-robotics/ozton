//! Rich visual tab content for the pop-out Robot Inspector window.
use gpui::{prelude::*, *};
use ozton_analysis::{analysis, mechanism_playback};
use ozton_log::JointUnit;

use super::{
    badge, card,
    charts::{
        area_chart, event_color, gauge_bar, loc_error_series, mini_sparkline, path_tick_series,
        session_series, timeline_strip, truth_series, with_alpha, xy_map_plot, ChartSeries,
    },
    kpi_tile, kv_row,
};
use crate::{
    desktop_sim::Sim,
    log::{FieldValue, Session},
    scene, sim_events,
    theme::{self, ui_px, Palette},
};

pub(super) fn overview_tab(
    s: &Session,
    t: f64,
    score: Option<&ozton_sim_core::ScoreRecord>,
    sim: Option<&Sim>,
    p: Palette,
) -> Vec<AnyElement> {
    let mut sections: Vec<AnyElement> = Vec::new();
    let est = scene::estimate_at(s, t).map(|pos| (pos.x, pos.y, pos.h));
    let truth = sim_events::sim_truth_at(s, t);
    let bat = s.latest("BATTERY", t).and_then(|r| {
        Some((
            r.num("volts")?,
            r.num("current_a")?,
            r.num("capacity")? * 100.0,
        ))
    });

    // --- KPI Hero Grid (2 × 2) ---
    let speed_series = truth_series(s, |r| {
        let vx = r.num("vx_mps").unwrap_or(0.0);
        let vy = r.num("vy_mps").unwrap_or(0.0);
        Some(vx.hypot(vy))
    });
    let speed_val = truth.as_ref().map_or("—".to_owned(), |tr| {
        format!("{:.2}", tr.v_fwd_mps.hypot(tr.v_right_mps))
    });
    let heading_val = truth
        .as_ref()
        .map(|tr| tr.pose.heading.to_degrees())
        .or_else(|| est.map(|(_, _, h)| h.to_degrees()))
        .map_or("—".to_owned(), |deg| format!("{deg:+.1}"));
    let attitude_sub = truth.as_ref().map_or_else(
        || "Planar estimate".to_owned(),
        |tr| {
            format!(
                "P {:+.1}° · R {:+.1}°",
                tr.pose.pitch.to_degrees(),
                tr.pose.roll.to_degrees()
            )
        },
    );

    let err_series = loc_error_series(s);
    let (err_val, err_color, err_sub) = match (&truth, est) {
        (Some(tr), Some((ex, ey, eh))) => {
            let mm = (ex - tr.pose.x).hypot(ey - tr.pose.y) * 1000.0;
            let deg = ((eh - tr.pose.heading).to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
            (
                format!("{mm:.1}"),
                if mm > 50.0 { p.yellow } else { p.green },
                format!("ΔH {deg:+.2}°"),
            )
        }
        _ => ("—".to_owned(), p.dim, "No truth vs est".to_owned()),
    };

    let (bat_val, bat_sub, bat_frac, bat_col) = if let Some((v, a, c)) = bat {
        let col = if c < 25.0 {
            p.red
        } else if c < 50.0 {
            p.yellow
        } else {
            p.green
        };
        (
            format!("{v:.2}"),
            format!("{a:.1} A · {c:.0}% charge"),
            (c / 100.0) as f32,
            col,
        )
    } else {
        (
            "—".to_owned(),
            "No battery telemetry".to_owned(),
            0.0,
            p.dimmer,
        )
    };

    sections.push(
        div()
            .flex()
            .flex_col()
            .gap_2()
            .child(
                div()
                    .flex()
                    .gap_2()
                    .child(kpi_tile(
                        "SPEED",
                        speed_val,
                        "m/s",
                        p.accent,
                        truth
                            .as_ref()
                            .map(|tr| format!("ω {:+.0}°/s", tr.omega_radps.to_degrees())),
                        Some(mini_sparkline(speed_series, p.accent, Some(t), p)),
                        p,
                    ))
                    .child(kpi_tile(
                        "HEADING",
                        heading_val,
                        "deg",
                        rgb(0x26E6D9),
                        Some(attitude_sub),
                        None,
                        p,
                    )),
            )
            .child(
                div()
                    .flex()
                    .gap_2()
                    .child(kpi_tile(
                        "LOC ERROR",
                        err_val,
                        "mm",
                        err_color,
                        Some(err_sub),
                        Some(mini_sparkline(err_series, err_color, Some(t), p)),
                        p,
                    ))
                    .child(kpi_tile(
                        "BATTERY",
                        bat_val,
                        "V",
                        bat_col,
                        Some(bat_sub),
                        Some(
                            div()
                                .pt_2()
                                .child(gauge_bar(bat_frac, bat_col, p.raised, 6.0)),
                        ),
                        p,
                    )),
            )
            .into_any_element(),
    );

    // --- 2D Trajectory Mini-Map + Pose Card ---
    let mut truth_trail = Vec::new();
    if let Some(indices) = s.streams.get(sim_events::SIM_POSE_STREAM) {
        let step = (indices.len() / 160).max(1);
        for &idx in indices.iter().step_by(step) {
            if let Some(row) = s.rows.get(idx) {
                if row.time.is_some_and(|ts| ts <= t) {
                    if let Some(pose) = row.robot_pose() {
                        truth_trail.push([pose.x_m as f32, pose.y_m as f32]);
                    }
                }
            }
        }
    }
    let mut est_trail = Vec::new();
    if let Some(indices) = s.streams.get(sim_events::SIM_POSE_STREAM) {
        let step = (indices.len() / 100).max(1);
        for &idx in indices.iter().step_by(step) {
            if let Some(row) = s.rows.get(idx) {
                if let Some(ts) = row.time.filter(|ts| *ts <= t) {
                    if let Some(ep) = scene::estimate_at(s, ts) {
                        est_trail.push([ep.x, ep.y]);
                    }
                }
            }
        }
    }
    let cur_truth = truth
        .as_ref()
        .map(|tr| (tr.pose.x, tr.pose.y, tr.pose.heading));
    let mut pose_rows: Vec<AnyElement> = Vec::new();
    if let Some(tr) = &truth {
        pose_rows.push(
            kv_row(
                "True X / Y",
                format!("{:+.3}, {:+.3} m", tr.pose.x, tr.pose.y),
                p,
                rgb(0x26E6D9),
            )
            .into_any_element(),
        );
        pose_rows.push(
            kv_row(
                "Inches",
                format!(
                    "{:+.1}, {:+.1} in",
                    tr.pose.x * 39.3701,
                    tr.pose.y * 39.3701
                ),
                p,
                p.text,
            )
            .into_any_element(),
        );
        pose_rows
            .push(kv_row("Z Height", format!("{:+.3} m", tr.pose.z), p, p.text).into_any_element());
    }
    if let Some((ex, ey, eh)) = est {
        pose_rows.push(
            kv_row("Est. X / Y", format!("{ex:+.3}, {ey:+.3} m"), p, p.accent).into_any_element(),
        );
        pose_rows.push(
            kv_row(
                "Est. Heading",
                format!("{:+.1}°", eh.to_degrees()),
                p,
                p.accent,
            )
            .into_any_element(),
        );
    }
    if let Some(tr) = &truth {
        pose_rows.push(
            div()
                .pt_1()
                .flex()
                .items_center()
                .gap_1p5()
                .child(badge(
                    if tr.colliding { "CONTACT" } else { "CLEAR" },
                    if tr.colliding { p.yellow } else { p.green },
                ))
                .child(badge("TRUTH", rgb(0x26E6D9)))
                .when(est.is_some(), |el| el.child(badge("EST", p.accent)))
                .into_any_element(),
        );
    }
    sections.push(
        card(
            "POSE & TRAJECTORY",
            p,
            vec![div()
                .flex()
                .gap_3()
                .items_center()
                .child(xy_map_plot(truth_trail, est_trail, cur_truth, est, p))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .flex()
                        .flex_col()
                        .gap_0p5()
                        .children(pose_rows),
                )
                .into_any_element()],
        )
        .into_any_element(),
    );

    // --- Velocity & Wheel Slip Chart ---
    if truth.is_some() {
        let vf = truth_series(s, |r| r.num("vy_mps"));
        let vl = truth_series(s, |r| r.num("vx_mps"));
        let sl = truth_series(s, |r| r.num("slip_left_mps"));
        let sr = truth_series(s, |r| r.num("slip_right_mps"));
        sections.push(
            card(
                "KINEMATICS & TRACTION",
                p,
                vec![
                    area_chart(
                        "VELOCITY",
                        "m/s",
                        vec![
                            ChartSeries::new("Fwd", p.green, vf, Some(t)),
                            ChartSeries::new("Lat", p.blue, vl, Some(t)),
                        ],
                        Some(t),
                        108.0,
                        p,
                    )
                    .into_any_element(),
                    area_chart(
                        "WHEEL SLIP",
                        "m/s",
                        vec![
                            ChartSeries::new("Left", p.yellow, sl, Some(t)),
                            ChartSeries::new("Right", p.red, sr, Some(t)),
                        ],
                        Some(t),
                        88.0,
                        p,
                    )
                    .into_any_element(),
                ],
            )
            .into_any_element(),
        );
    }

    // --- Match & Score ---
    if let Some(sc) = score {
        let is_skills = matches!(
            sc.mode,
            ozton_sim_core::MatchMode::CodingSkills | ozton_sim_core::MatchMode::DriverSkills
        );
        let mut body: Vec<AnyElement> = Vec::new();
        if is_skills {
            body.push(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .p_3()
                    .rounded_md()
                    .bg(with_alpha(p.accent, 0.16))
                    .border_1()
                    .border_color(with_alpha(p.accent, 0.45))
                    .child(
                        div()
                            .text_size(ui_px(11.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.accent)
                            .child("SKILLS"),
                    )
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(ui_px(22.))
                            .font_weight(FontWeight::BOLD)
                            .text_color(p.accent)
                            .child(sc.skills_score.to_string()),
                    )
                    .into_any_element(),
            );
        } else {
            let total = (sc.red_score + sc.blue_score).max(1) as f32;
            let red_frac = sc.red_score as f32 / total;
            body.push(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(
                        div()
                            .flex_1()
                            .p_2()
                            .rounded_md()
                            .bg(with_alpha(p.red, 0.18))
                            .border_1()
                            .border_color(with_alpha(p.red, 0.45))
                            .flex()
                            .items_center()
                            .justify_between()
                            .child(
                                div()
                                    .text_size(ui_px(10.))
                                    .font_weight(FontWeight::BOLD)
                                    .text_color(p.red)
                                    .child("RED"),
                            )
                            .child(
                                div()
                                    .font_family(theme::mono_font())
                                    .text_size(ui_px(20.))
                                    .font_weight(FontWeight::BOLD)
                                    .text_color(p.text)
                                    .child(sc.red_score.to_string()),
                            ),
                    )
                    .child(
                        div()
                            .flex_1()
                            .p_2()
                            .rounded_md()
                            .bg(with_alpha(p.blue, 0.18))
                            .border_1()
                            .border_color(with_alpha(p.blue, 0.45))
                            .flex()
                            .items_center()
                            .justify_between()
                            .child(
                                div()
                                    .text_size(ui_px(10.))
                                    .font_weight(FontWeight::BOLD)
                                    .text_color(p.blue)
                                    .child("BLUE"),
                            )
                            .child(
                                div()
                                    .font_family(theme::mono_font())
                                    .text_size(ui_px(20.))
                                    .font_weight(FontWeight::BOLD)
                                    .text_color(p.text)
                                    .child(sc.blue_score.to_string()),
                            ),
                    )
                    .into_any_element(),
            );
            body.push(
                div()
                    .h(ui_px(6.))
                    .w_full()
                    .rounded_full()
                    .overflow_hidden()
                    .flex()
                    .bg(p.blue)
                    .child(div().h_full().w(relative(red_frac)).bg(p.red))
                    .into_any_element(),
            );
        }
        if let Some(game) = ozton_sim_core::games::ProjectGame::find(&sc.game_id) {
            let panel = game.panel(&sc.state);
            for (key, value) in panel.rows {
                body.push(kv_row(key, value, p, p.text).into_any_element());
            }
            if !panel.badges.is_empty() {
                use ozton_sim_core::field::Alliance;
                let badges = panel.badges.into_iter().map(|(label, team)| {
                    badge(
                        label,
                        match team {
                            Some(Alliance::Red) => p.red,
                            Some(Alliance::Blue) => p.blue,
                            None => p.yellow,
                        },
                    )
                });
                body.push(
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .pt_1()
                        .children(badges)
                        .into_any_element(),
                );
            }
        }
        sections.push(card("SCOREBOARD", p, body).into_any_element());
    }

    // --- System & Session ---
    let reg = s.latest("LOCALIZATION_REGISTER", t).is_some();
    let mut sys_rows = vec![div()
        .flex()
        .items_center()
        .gap_1p5()
        .pb_1()
        .child(badge(
            if reg { "REGISTERED" } else { "UNREGISTERED" },
            if reg { p.green } else { p.yellow },
        ))
        .child(badge(format!("t = {t:.3} s"), p.accent))
        .into_any_element()];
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
            if st.memory_rss_kib != 0 {
                sys_rows.push(
                    div()
                        .flex()
                        .flex_col()
                        .gap_1()
                        .pt_1()
                        .child(kv_row(
                            "Host CPU",
                            format!("{:.0}%", st.cpu_usage_pct),
                            p,
                            p.text,
                        ))
                        .child(gauge_bar(
                            (st.cpu_usage_pct / 100.0) as f32,
                            p.accent,
                            p.raised,
                            4.0,
                        ))
                        .into_any_element(),
                );
                sys_rows.push(
                    kv_row(
                        "Host RAM",
                        format!("{:.1} MiB", st.memory_rss_kib as f64 / 1024.0),
                        p,
                        p.muted,
                    )
                    .into_any_element(),
                );
            }
            sys_rows.push(
                kv_row(
                    "Realtime Factor",
                    format!("{:.2}×", st.realtime_ratio),
                    p,
                    if st.realtime_ratio < 0.9 {
                        p.yellow
                    } else {
                        p.green
                    },
                )
                .into_any_element(),
            );
        }
    }
    sections.push(card("SYSTEM & SESSION", p, sys_rows).into_any_element());
    sections
}

pub(super) fn hardware_tab(s: &Session, t: f64, sim: Option<&Sim>, p: Palette) -> Vec<AnyElement> {
    let mut sections: Vec<AnyElement> = Vec::new();

    // --- Smart Ports Matrix ---
    let mut port_cells = Vec::new();
    for port in 1u8..=21 {
        let row = s
            .port_streams
            .get(&port)
            .into_iter()
            .flatten()
            .filter_map(|k| s.latest(k, t))
            .max_by(|a, b| a.time.unwrap_or(0.0).total_cmp(&b.time.unwrap_or(0.0)));
        let (color, tag) = match row {
            Some(r) if t - r.time.unwrap_or(t) > 1.0 => (p.dim, "OLD"),
            Some(r) if r.value("read_ok") == Some(FieldValue::Bool(false)) => (p.red, "ERR"),
            Some(r) if r.kind == "MOTOR" => (p.blue, "MTR"),
            Some(r) if r.kind.contains("IMU") => (p.accent, "IMU"),
            Some(r) if r.kind.contains("DIST") => (rgb(0x26E6D9), "DST"),
            Some(r) if r.kind.contains("ROT") => (p.green, "ROT"),
            Some(_) => (p.green, "DEV"),
            None => (p.dimmer, "—"),
        };
        let active = row.is_some();
        port_cells.push(
            div()
                .w(ui_px(62.))
                .h(ui_px(40.))
                .flex()
                .flex_col()
                .items_center()
                .justify_center()
                .gap_0p5()
                .rounded_md()
                .border_1()
                .border_color(if active {
                    with_alpha(color, 0.5)
                } else {
                    p.border
                })
                .bg(if active {
                    with_alpha(color, 0.12)
                } else {
                    p.bg
                })
                .child(
                    div()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(11.))
                        .font_weight(FontWeight::BOLD)
                        .text_color(if active { p.text } else { p.dimmer })
                        .child(format!("{port:02}")),
                )
                .child(
                    div()
                        .text_size(ui_px(9.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(color)
                        .child(tag),
                )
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
                .gap_1p5()
                .children(port_cells)
                .into_any_element()],
        )
        .into_any_element(),
    );

    // --- Battery & Power Graphs ---
    let bv = session_series(s, "BATTERY.volts", 1.0);
    let ba = session_series(s, "BATTERY.current_a", 1.0);
    if bv.len() > 1 || ba.len() > 1 {
        sections.push(
            card(
                "BATTERY & POWER",
                p,
                vec![
                    area_chart(
                        "VOLTAGE",
                        "V",
                        vec![ChartSeries::new("V", p.green, bv, Some(t))],
                        Some(t),
                        84.0,
                        p,
                    )
                    .into_any_element(),
                    area_chart(
                        "CURRENT",
                        "A",
                        vec![ChartSeries::new("A", p.yellow, ba, Some(t))],
                        Some(t),
                        84.0,
                        p,
                    )
                    .into_any_element(),
                ],
            )
            .into_any_element(),
        );
    }

    // --- Live Motors with Temp & Current Gauges ---
    if let Some(st) = sim.and_then(|sim| sim.status()) {
        if !st.hardware.motors.is_empty() {
            let mrows = st
                .hardware
                .motors
                .iter()
                .map(|(port, r)| {
                    let temp = r.temperature_c.unwrap_or(0.0);
                    let amp = r.current_a.unwrap_or(0.0);
                    let t_col = if r.over_temp || temp >= 55.0 {
                        p.red
                    } else if temp >= 45.0 {
                        p.yellow
                    } else {
                        p.green
                    };
                    let a_col = if r.current_limited { p.yellow } else { p.blue };
                    div()
                        .flex()
                        .flex_col()
                        .gap_1()
                        .p_2()
                        .rounded_md()
                        .border_1()
                        .border_color(p.border)
                        .bg(p.bg)
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .justify_between()
                                .child(
                                    div()
                                        .flex()
                                        .items_center()
                                        .gap_1p5()
                                        .child(badge(format!("P{port:02}"), p.blue))
                                        .when(r.current_limited, |el| {
                                            el.child(badge("LIMIT", p.yellow))
                                        })
                                        .when(r.over_temp, |el| el.child(badge("HOT", p.red))),
                                )
                                .child(
                                    div()
                                        .font_family(theme::mono_font())
                                        .text_size(ui_px(11.))
                                        .text_color(p.text)
                                        .child(r.rpm.map_or("—".into(), |v| format!("{v:.0} rpm"))),
                                ),
                        )
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2()
                                .child(
                                    div()
                                        .w(ui_px(36.))
                                        .text_size(ui_px(10.))
                                        .text_color(p.dim)
                                        .child(format!("{temp:.0}°C")),
                                )
                                .child(div().flex_1().child(gauge_bar(
                                    ((temp - 20.0) / 50.0) as f32,
                                    t_col,
                                    p.raised,
                                    5.0,
                                )))
                                .child(
                                    div()
                                        .w(ui_px(34.))
                                        .text_size(ui_px(10.))
                                        .text_color(p.dim)
                                        .child(format!("{amp:.1}A")),
                                )
                                .child(div().flex_1().child(gauge_bar(
                                    (amp / 2.5) as f32,
                                    a_col,
                                    p.raised,
                                    5.0,
                                ))),
                        )
                        .into_any_element()
                })
                .collect();
            sections.push(card("LIVE MOTORS", p, mrows).into_any_element());
        }
    }

    // --- Mechanisms ---
    let joints: Vec<AnyElement> = mechanism_playback::at(s, t)
        .map(|sample| {
            let (scale, unit) = match sample.unit {
                JointUnit::Metres => (1000.0, "mm"),
                JointUnit::Radians => (180.0 / std::f64::consts::PI, "°"),
            };
            let vel = sample
                .velocity
                .map_or_else(|| "—".to_owned(), |v| format!("{:+.1} {unit}/s", v * scale));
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

    // --- Range Sensors with Distance Bars ---
    let ranges: Vec<AnyElement> = (0..4)
        .filter_map(|i| {
            let r = s.latest(&format!("LOCALIZATION_RANGE [index={i}]"), t)?;
            let d = r.num("distance_m").unwrap_or(0.0);
            let col = {
                let c = scene::range_color(&i.to_string());
                Rgba {
                    r: c.r,
                    g: c.g,
                    b: c.b,
                    a: 1.0,
                }
            };
            Some(
                div()
                    .flex()
                    .flex_col()
                    .gap_1()
                    .child(kv_row(
                        format!("Range {i} · {}", r.text("status")),
                        format!("{d:.3} m"),
                        p,
                        col,
                    ))
                    .child(gauge_bar((d / 2.0) as f32, col, p.raised, 5.0))
                    .into_any_element(),
            )
        })
        .collect();
    if !ranges.is_empty() {
        sections.push(card("RANGE SENSORS", p, ranges).into_any_element());
    }

    sections
}

pub(super) fn motion_tab(s: &Session, t: f64, p: Palette) -> Vec<AnyElement> {
    let Some(path_id) = s.active_path_id(t) else {
        return vec![div()
            .p_6()
            .rounded_lg()
            .border_1()
            .border_color(p.border)
            .bg(p.panel)
            .flex()
            .flex_col()
            .items_center()
            .gap_1()
            .child(
                div()
                    .text_size(ui_px(13.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.muted)
                    .child("No active path"),
            )
            .child(
                div().text_size(ui_px(11.)).text_color(p.dim).child(
                    "Scrub to a PATH_PLAN record to view motion profiles & tracking graphs.",
                ),
            )
            .into_any_element()];
    };

    let plan = s.latest("PATH_PLAN", t);
    let tick = s
        .latest("PATH_TICK", t)
        .filter(|r| r.num("path_id") == Some(path_id as f64));
    let end = s
        .latest("PATH_END", t)
        .filter(|r| r.num("path_id") == Some(path_id as f64));
    let (status_label, status_color) = match end {
        Some(e) if e.text("state") == "complete" => ("COMPLETE", p.green),
        Some(e) => (e.text("state"), p.red),
        None => ("EXECUTING", p.accent),
    };
    let progress_frac = match (
        plan.and_then(|r| r.num("length_m")),
        tick.and_then(|r| r.num("progress_m")),
    ) {
        (Some(len), Some(prog)) if len > 0.001 => (prog / len).clamp(0.0, 1.0) as f32,
        _ if end.is_some() => 1.0,
        _ => 0.0,
    };

    let mut sections: Vec<AnyElement> = Vec::new();
    sections.push(
        card(
            "ACTIVE PATH",
            p,
            vec![
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .child(
                                div()
                                    .font_family(theme::mono_font())
                                    .text_size(ui_px(16.))
                                    .font_weight(FontWeight::BOLD)
                                    .text_color(p.text)
                                    .child(format!("Path #{path_id}")),
                            )
                            .child(badge(status_label, status_color)),
                    )
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(ui_px(12.))
                            .text_color(p.accent)
                            .child(format!("{:.0}%", progress_frac * 100.0)),
                    )
                    .into_any_element(),
                gauge_bar(progress_frac, status_color, p.raised, 7.0).into_any_element(),
            ],
        )
        .into_any_element(),
    );

    // --- Speed Profile (planned vs actual vs progress) ---
    let reference = s.path_samples(path_id);
    let planned_speed: Vec<[f64; 2]> = reference
        .iter()
        .filter_map(|r| Some([r.num("progress_m")?, r.num("speed_mps")?]))
        .collect();
    let actual_speed: Vec<[f64; 2]> = s
        .streams
        .get("PATH_TICK")
        .into_iter()
        .flatten()
        .filter_map(|&i| s.rows.get(i))
        .filter(|r| r.num("path_id") == Some(path_id as f64))
        .filter_map(|r| Some([r.num("progress_m")?, r.num("forward_mps")?.abs()]))
        .collect();
    let cur_prog = tick.and_then(|r| r.num("progress_m"));
    sections.push(
        card(
            "SPEED PROFILE (VS DISTANCE)",
            p,
            vec![area_chart(
                "SPEED",
                "m/s",
                vec![
                    ChartSeries::new("Planned", p.blue, planned_speed, cur_prog),
                    ChartSeries::new("Actual", p.green, actual_speed, cur_prog),
                ],
                cur_prog,
                116.0,
                p,
            )
            .into_any_element()],
        )
        .into_any_element(),
    );

    // --- Tracking Errors ---
    let cross = path_tick_series(s, path_id, "cross_m", 1000.0);
    let pos_err = path_tick_series(s, path_id, "error_m", 1000.0);
    let h_err = path_tick_series(
        s,
        path_id,
        "heading_error_rad",
        180.0 / std::f64::consts::PI,
    );
    sections.push(
        card(
            "TRACKING PERFORMANCE",
            p,
            vec![
                area_chart(
                    "POSITION ERROR",
                    "mm",
                    vec![
                        ChartSeries::new("Cross", p.yellow, cross, Some(t)),
                        ChartSeries::new("Total", p.red, pos_err, Some(t)),
                    ],
                    Some(t),
                    104.0,
                    p,
                )
                .into_any_element(),
                area_chart(
                    "HEADING ERROR",
                    "deg",
                    vec![ChartSeries::new("ΔHeading", p.accent, h_err, Some(t))],
                    Some(t),
                    88.0,
                    p,
                )
                .into_any_element(),
            ],
        )
        .into_any_element(),
    );

    // --- Wheel Commands & Loop Timing ---
    let l_cmd = path_tick_series(s, path_id, "requested_left_mps", 1.0);
    let r_cmd = path_tick_series(s, path_id, "requested_right_mps", 1.0);
    let dt_ms = path_tick_series(s, path_id, "dt_us", 0.001);
    sections.push(
        card(
            "ACTUATION & LOOP TIMING",
            p,
            vec![
                area_chart(
                    "WHEEL COMMANDS",
                    "m/s",
                    vec![
                        ChartSeries::new("Left", p.blue, l_cmd, Some(t)),
                        ChartSeries::new("Right", rgb(0x26E6D9), r_cmd, Some(t)),
                    ],
                    Some(t),
                    92.0,
                    p,
                )
                .into_any_element(),
                area_chart(
                    "CONTROL LOOP dt",
                    "ms",
                    vec![ChartSeries::new("dt", p.muted, dt_ms, Some(t))],
                    Some(t),
                    72.0,
                    p,
                )
                .into_any_element(),
            ],
        )
        .into_any_element(),
    );

    sections
}

pub(super) fn log_tab(
    s: &std::sync::Arc<Session>,
    t: f64,
    current_id: Option<u64>,
    owner: WeakEntity<crate::desktop_shell::Hub>,
    p: Palette,
) -> Vec<AnyElement> {
    let mut sections = vec![card(
        "EVENT TIMELINE",
        p,
        vec![
            timeline_strip(s, t, p).into_any_element(),
            div()
                .flex()
                .items_center()
                .justify_between()
                .text_size(ui_px(10.))
                .text_color(p.dim)
                .child("0.0 s")
                .child(format!("{} events", s.event_indices.len()))
                .child(format!("{:.1} s", s.duration))
                .into_any_element(),
        ],
    )
    .into_any_element()];

    if s.event_indices.is_empty() {
        sections.push(
            div()
                .text_color(p.dim)
                .child("No events recorded")
                .into_any_element(),
        );
        return sections;
    }
    let s = s.clone();
    let count = s.event_indices.len();
    let events = uniform_list(
        ("inspector-events", current_id.unwrap_or_default()),
        count,
        move |range, _, _| {
            range
                .map(|row| {
                    let idx = s.event_indices[count - 1 - row];
                    let r = &s.rows[idx];
                    let ts = r.time.unwrap_or(0.0);
                    let title = analysis::event_title(r);
                    let col = event_color(&r.kind, p);
                    let owner = owner.clone();
                    div()
                        .id(("ev-jump", idx))
                        .w_full()
                        .flex()
                        .items_center()
                        .gap_2()
                        .px_2p5()
                        .py_1p5()
                        .rounded_md()
                        .map(|el| crate::desktop_shell::controls::interactive(el, p))
                        .h(ui_px(34.))
                        .border_1()
                        .border_color(rgba(0x00000000))
                        .hover(move |s| s.bg(p.raised).border_color(p.border))
                        .child(div().size(ui_px(7.)).rounded_full().bg(col).flex_none())
                        .child(
                            div()
                                .font_family(theme::mono_font())
                                .text_size(ui_px(11.))
                                .text_color(p.accent)
                                .w(ui_px(54.))
                                .flex_none()
                                .child(format!("{ts:6.2}s")),
                        )
                        .child(
                            div()
                                .text_size(ui_px(12.))
                                .text_color(p.text)
                                .truncate()
                                .child(title.clone()),
                        )
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(title.clone()).build(w, cx)
                        })
                        .on_click(move |_, _, cx| {
                            owner
                                .update(cx, |hub, cx| {
                                    if let Some(id) = current_id {
                                        if let Some(tab) = hub.model.field.tab_mut(id) {
                                            if matches!(
                                                tab.source,
                                                crate::desktop_field::Source::Replay { .. }
                                            ) {
                                                tab.replay.seek(ts);
                                            }
                                        }
                                    }
                                    cx.notify();
                                })
                                .ok();
                        })
                        .into_any_element()
                })
                .collect()
        },
    )
    .size_full();
    sections.push(
        div()
            .flex_1()
            .min_h(ui_px(108.))
            .overflow_hidden()
            .child(events)
            .into_any_element(),
    );
    sections
}
