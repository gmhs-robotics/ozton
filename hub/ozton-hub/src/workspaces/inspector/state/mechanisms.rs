use super::*;

pub(super) fn build_mechanisms_section(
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
        if !matches_filter(query, &["mechanism", "joint", sample.name, src]) {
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

pub(super) fn build_battery_competition_section(
    s: &Session,
    t: f64,
    score: Option<&ozton_simulator::ScoreRecord>,
    query: &str,
    p: Palette,
) -> (String, Vec<AnyElement>) {
    let mut rows: Vec<AnyElement> = Vec::new();
    let mut add = |label: &str, val: String, col: Rgba| {
        if matches_filter(
            query,
            &["battery", "robot", "mode", "score", label, &val],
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
            add("Robot Mode", mode.to_owned(), p.text);
        }
    }

    if let Some(sc) = score {
        let is_skills = matches!(
            sc.mode,
            ozton_simulator::MatchMode::CodingSkills | ozton_simulator::MatchMode::DriverSkills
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
