use super::*;

pub(super) fn build_pose_section(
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

pub(super) fn build_motion_section(
    s: &Session,
    t: f64,
    query: &str,
    p: Palette,
) -> (String, Vec<AnyElement>) {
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
