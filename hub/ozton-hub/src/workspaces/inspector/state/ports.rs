use super::*;

pub(super) fn build_ports_section(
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
