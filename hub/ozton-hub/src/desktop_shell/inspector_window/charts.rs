//! Canvas graphs, sparklines, gauges, and 2D trajectory mini-map for the Robot Inspector.
use super::*;
use crate::{log::Session, sim_events, theme, theme::ui_px};

const MAX_POINTS: usize = 240;

pub(super) fn with_alpha(c: Rgba, a: f32) -> Rgba {
    Rgba { a, ..c }
}

pub(super) struct ChartSeries {
    pub label: &'static str,
    pub color: Rgba,
    pub points: Vec<[f64; 2]>,
    pub current: Option<f64>,
}

impl ChartSeries {
    pub(super) fn new(
        label: &'static str,
        color: Rgba,
        points: Vec<[f64; 2]>,
        cursor: Option<f64>,
    ) -> Self {
        let current = cursor
            .and_then(|t| sample_at(&points, t))
            .or_else(|| points.last().map(|p| p[1]));
        Self {
            label,
            color,
            points,
            current,
        }
    }
}

pub(super) fn downsample(raw: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if raw.len() <= MAX_POINTS {
        return raw;
    }
    let step = (raw.len() - 1) as f64 / (MAX_POINTS - 1) as f64;
    (0..MAX_POINTS)
        .map(|i| raw[(i as f64 * step).round() as usize])
        .collect()
}

pub(super) fn session_series(s: &Session, key: &str, scale: f64) -> Vec<[f64; 2]> {
    let Some(raw) = s.series.get(key) else {
        return Vec::new();
    };
    downsample(
        raw.iter()
            .filter(|pt| pt[0].is_finite() && pt[1].is_finite())
            .map(|pt| [pt[0], pt[1] * scale])
            .collect(),
    )
}

pub(super) fn truth_series(
    s: &Session,
    extract: impl Fn(&crate::log::Row) -> Option<f64>,
) -> Vec<[f64; 2]> {
    let Some(indices) = s.streams.get(sim_events::SIM_POSE_STREAM) else {
        return Vec::new();
    };
    downsample(
        indices
            .iter()
            .filter_map(|&idx| {
                let row = &s.rows[idx];
                let t = row.time?;
                let v = extract(row)?;
                (t.is_finite() && v.is_finite()).then_some([t, v])
            })
            .collect(),
    )
}

pub(super) fn path_tick_series(s: &Session, path_id: u64, key: &str, scale: f64) -> Vec<[f64; 2]> {
    let Some(indices) = s.streams.get("PATH_TICK") else {
        return Vec::new();
    };
    downsample(
        indices
            .iter()
            .filter_map(|&idx| {
                let row = &s.rows[idx];
                if row.num("path_id") != Some(path_id as f64) {
                    return None;
                }
                let t = row.time?;
                let v = row.num(key)? * scale;
                (t.is_finite() && v.is_finite()).then_some([t, v])
            })
            .collect(),
    )
}

pub(super) fn sample_at(points: &[[f64; 2]], t: f64) -> Option<f64> {
    if points.is_empty() {
        return None;
    }
    let idx = points.partition_point(|p| p[0] <= t);
    idx.checked_sub(1).map(|i| points[i][1])
}

pub(super) fn loc_error_series(s: &Session) -> Vec<[f64; 2]> {
    let Some(indices) = s.streams.get(sim_events::SIM_POSE_STREAM) else {
        return Vec::new();
    };
    downsample(
        indices
            .iter()
            .filter_map(|&idx| {
                let row = &s.rows[idx];
                let t = row.time?;
                let tr = row.robot_pose()?;
                let est = crate::scene::estimate_at(s, t)?;
                let mm = (est.x - tr.x_m as f32).hypot(est.y - tr.y_m as f32) as f64 * 1000.0;
                (t.is_finite() && mm.is_finite()).then_some([t, mm])
            })
            .collect(),
    )
}

fn bounds_of(series: &[ChartSeries]) -> Option<([f64; 2], [f64; 2])> {
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for pt in series.iter().flat_map(|s| s.points.iter()) {
        min[0] = min[0].min(pt[0]);
        max[0] = max[0].max(pt[0]);
        min[1] = min[1].min(pt[1]);
        max[1] = max[1].max(pt[1]);
    }
    if !min[0].is_finite() || !min[1].is_finite() {
        return None;
    }
    let pad = ((max[1] - min[1]) * 0.12).max(1e-3);
    if (max[1] - min[1]).abs() < 1e-6 {
        min[1] -= 0.5;
        max[1] += 0.5;
    } else {
        min[1] -= pad;
        max[1] += pad;
    }
    if (max[0] - min[0]).abs() < 1e-6 {
        max[0] = min[0] + 1.0;
    }
    Some((min, max))
}

fn paint_series_area(
    bounds: Bounds<Pixels>,
    min: [f64; 2],
    max: [f64; 2],
    series: &[ChartSeries],
    cursor: Option<f64>,
    p: Palette,
    window: &mut Window,
) {
    let project = |[x, y]: [f64; 2]| {
        let fx = ((x - min[0]) / (max[0] - min[0]).max(f64::EPSILON)) as f32;
        let fy = ((y - min[1]) / (max[1] - min[1]).max(f64::EPSILON)) as f32;
        point(
            bounds.left() + bounds.size.width * fx.clamp(0.0, 1.0),
            bounds.bottom() - bounds.size.height * fy.clamp(0.0, 1.0),
        )
    };

    // Subtle horizontal gridlines
    for frac in [0.25_f32, 0.5, 0.75] {
        let y = bounds.top() + bounds.size.height * frac;
        let mut grid = PathBuilder::stroke(px(1.0));
        grid.move_to(point(bounds.left(), y));
        grid.line_to(point(bounds.right(), y));
        if let Ok(path) = grid.build() {
            window.paint_path(path, with_alpha(p.border, 0.45));
        }
    }

    // Zero baseline if visible inside Y range
    if min[1] < 0.0 && max[1] > 0.0 {
        let y0 = project([min[0], 0.0]).y;
        let mut zero = PathBuilder::stroke(px(1.0));
        zero.move_to(point(bounds.left(), y0));
        zero.line_to(point(bounds.right(), y0));
        if let Ok(path) = zero.build() {
            window.paint_path(path, with_alpha(p.outline, 0.65));
        }
    }

    let baseline_y = if min[1] < 0.0 && max[1] > 0.0 {
        project([min[0], 0.0]).y
    } else {
        bounds.bottom()
    };

    for s in series {
        if s.points.len() < 2 {
            continue;
        }
        // Soft translucent filled area
        let mut fill = PathBuilder::fill();
        let first = project(s.points[0]);
        fill.move_to(point(first.x, baseline_y));
        fill.line_to(first);
        for &pt in &s.points[1..] {
            fill.line_to(project(pt));
        }
        let last = project(*s.points.last().unwrap());
        fill.line_to(point(last.x, baseline_y));
        fill.close();
        if let Ok(path) = fill.build() {
            window.paint_path(path, with_alpha(s.color, 0.14));
        }

        // Crisp curve stroke
        let mut stroke = PathBuilder::stroke(px(1.75));
        stroke.move_to(first);
        for &pt in &s.points[1..] {
            stroke.line_to(project(pt));
        }
        if let Ok(path) = stroke.build() {
            window.paint_path(path, s.color);
        }
    }

    if let Some(t) = cursor.filter(|t| *t >= min[0] && *t <= max[0]) {
        let cx = project([t, min[1]]).x;
        let mut line = PathBuilder::stroke(px(1.0));
        line.move_to(point(cx, bounds.top()));
        line.line_to(point(cx, bounds.bottom()));
        if let Ok(path) = line.build() {
            window.paint_path(path, with_alpha(p.text, 0.55));
        }
        for s in series {
            if let Some(v) = sample_at(&s.points, t) {
                let dot = project([t, v]);
                window.paint_quad(fill(
                    Bounds::centered_at(dot, size(px(8.0), px(8.0))),
                    with_alpha(s.color, 0.28),
                ));
                window.paint_quad(fill(
                    Bounds::centered_at(dot, size(px(4.5), px(4.5))),
                    s.color,
                ));
            }
        }
    }
}

pub(super) fn area_chart(
    title: &'static str,
    unit: &'static str,
    series: Vec<ChartSeries>,
    cursor: Option<f64>,
    height: f32,
    p: Palette,
) -> Div {
    let Some((min, max)) = bounds_of(&series) else {
        return div()
            .flex()
            .flex_col()
            .gap_1()
            .p_2()
            .rounded_md()
            .border_1()
            .border_color(p.border)
            .bg(p.bg)
            .child(div().text_size(ui_px(11.)).text_color(p.dim).child(title))
            .child(
                div()
                    .h(px(height.min(56.)))
                    .flex()
                    .items_center()
                    .justify_center()
                    .text_size(ui_px(11.))
                    .text_color(p.dimmer)
                    .child("Waiting for samples…"),
            );
    };
    let legend_items: Vec<AnyElement> = series
        .iter()
        .map(|s| {
            let val = s.current.map_or("—".to_owned(), |v| format!("{v:+.2}"));
            div()
                .flex()
                .items_center()
                .gap_1()
                .child(div().size(px(7.)).rounded_full().bg(s.color))
                .child(div().text_size(ui_px(10.)).text_color(p.dim).child(s.label))
                .child(
                    div()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(10.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child(val),
                )
                .into_any_element()
        })
        .collect();
    let max_lbl = format!("{:+.2} {unit}", max[1]);
    let min_lbl = format!("{:+.2} {unit}", min[1]);
    let t_span = format!("{:.1}–{:.1} s", min[0], max[0]);

    div()
        .flex()
        .flex_col()
        .gap_1p5()
        .p_2p5()
        .rounded_md()
        .border_1()
        .border_color(p.border)
        .bg(p.bg)
        .child(
            div()
                .flex()
                .items_center()
                .justify_between()
                .gap_2()
                .child(
                    div()
                        .text_size(ui_px(10.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.muted)
                        .child(title),
                )
                .child(
                    div()
                        .flex()
                        .items_center()
                        .flex_wrap()
                        .gap_2p5()
                        .children(legend_items),
                ),
        )
        .child(
            div()
                .relative()
                .h(px(height))
                .w_full()
                .child(
                    canvas(
                        |_, _, _| (),
                        move |bounds, _, window, _| {
                            paint_series_area(bounds, min, max, &series, cursor, p, window);
                        },
                    )
                    .size_full(),
                )
                .child(
                    div()
                        .absolute()
                        .top_0()
                        .left_0()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(9.))
                        .text_color(p.dimmer)
                        .child(max_lbl),
                )
                .child(
                    div()
                        .absolute()
                        .bottom_0()
                        .left_0()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(9.))
                        .text_color(p.dimmer)
                        .child(min_lbl),
                )
                .child(
                    div()
                        .absolute()
                        .bottom_0()
                        .right_0()
                        .font_family(theme::mono_font())
                        .text_size(ui_px(9.))
                        .text_color(p.dimmer)
                        .child(t_span),
                ),
        )
}

pub(super) fn mini_sparkline(
    points: Vec<[f64; 2]>,
    color: Rgba,
    cursor: Option<f64>,
    p: Palette,
) -> Div {
    if points.len() < 2 {
        return div().h(px(26.)).w_full();
    }
    let series = vec![ChartSeries::new("", color, points, cursor)];
    let Some((min, max)) = bounds_of(&series) else {
        return div().h(px(26.)).w_full();
    };
    div().h(px(26.)).w_full().child(
        canvas(
            |_, _, _| (),
            move |bounds, _, window, _| {
                paint_series_area(bounds, min, max, &series, cursor, p, window);
            },
        )
        .size_full(),
    )
}

pub(super) fn gauge_bar(fraction: f32, color: Rgba, track: Rgba, height: f32) -> Div {
    div()
        .h(px(height))
        .w_full()
        .rounded_full()
        .bg(track)
        .overflow_hidden()
        .child(
            div()
                .h_full()
                .rounded_full()
                .w(relative(fraction.clamp(0.0, 1.0)))
                .bg(color),
        )
}

pub(super) fn xy_map_plot(
    truth_pts: Vec<[f32; 2]>,
    est_pts: Vec<[f32; 2]>,
    cur_truth: Option<(f32, f32, f32)>,
    cur_est: Option<(f32, f32, f32)>,
    p: Palette,
) -> Div {
    let cyan = rgb(0x26E6D9);
    div()
        .size(px(148.))
        .flex_none()
        .rounded_md()
        .border_1()
        .border_color(p.border)
        .bg(p.bg)
        .overflow_hidden()
        .child(
            canvas(
                |_, _, _| (),
                move |bounds, _, window, _| {
                    let half = 1.83_f32;
                    let pad = 10.0_f32;
                    let w = (f32::from(bounds.size.width) - pad * 2.0).max(1.0);
                    let h = (f32::from(bounds.size.height) - pad * 2.0).max(1.0);
                    let side = w.min(h);
                    let ox = f32::from(bounds.left()) + (f32::from(bounds.size.width) - side) * 0.5;
                    let oy = f32::from(bounds.top()) + (f32::from(bounds.size.height) - side) * 0.5;
                    let proj = |x: f32, y: f32| {
                        point(
                            px(ox + ((x + half) / (2.0 * half)).clamp(0.0, 1.0) * side),
                            px(oy + (1.0 - ((y + half) / (2.0 * half)).clamp(0.0, 1.0)) * side),
                        )
                    };

                    // 6×6 VEX tile grid
                    for i in 0..=6 {
                        let frac = i as f32 / 6.0;
                        let gx = px(ox + frac * side);
                        let gy = px(oy + frac * side);
                        let col = if i == 0 || i == 6 {
                            with_alpha(p.outline, 0.7)
                        } else if i == 3 {
                            with_alpha(p.accent, 0.25)
                        } else {
                            with_alpha(p.border, 0.4)
                        };
                        let mut hline = PathBuilder::stroke(px(1.0));
                        hline.move_to(point(px(ox), gy));
                        hline.line_to(point(px(ox + side), gy));
                        if let Ok(path) = hline.build() {
                            window.paint_path(path, col);
                        }
                        let mut vline = PathBuilder::stroke(px(1.0));
                        vline.move_to(point(gx, px(oy)));
                        vline.line_to(point(gx, px(oy + side)));
                        if let Ok(path) = vline.build() {
                            window.paint_path(path, col);
                        }
                    }

                    // Estimate trail
                    if est_pts.len() >= 2 {
                        let mut path = PathBuilder::stroke(px(1.5));
                        path.move_to(proj(est_pts[0][0], est_pts[0][1]));
                        for &[x, y] in &est_pts[1..] {
                            path.line_to(proj(x, y));
                        }
                        if let Ok(built) = path.build() {
                            window.paint_path(built, with_alpha(p.accent, 0.75));
                        }
                    }

                    // Truth trail
                    if truth_pts.len() >= 2 {
                        let mut path = PathBuilder::stroke(px(2.0));
                        path.move_to(proj(truth_pts[0][0], truth_pts[0][1]));
                        for &[x, y] in &truth_pts[1..] {
                            path.line_to(proj(x, y));
                        }
                        if let Ok(built) = path.build() {
                            window.paint_path(built, cyan);
                        }
                    }

                    let draw_robot =
                        |x: f32, y: f32, h_rad: f32, col: Rgba, window: &mut Window| {
                            let c = proj(x, y);
                            window.paint_quad(fill(
                                Bounds::centered_at(c, size(px(12.0), px(12.0))),
                                with_alpha(col, 0.28),
                            ));
                            window.paint_quad(fill(
                                Bounds::centered_at(c, size(px(6.0), px(6.0))),
                                col,
                            ));
                            // Heading vector (0 = +Y forward, +heading turns left -> -X)
                            let tip = proj(x - h_rad.sin() * 0.34, y + h_rad.cos() * 0.34);
                            let mut arrow = PathBuilder::stroke(px(2.0));
                            arrow.move_to(c);
                            arrow.line_to(tip);
                            if let Ok(built) = arrow.build() {
                                window.paint_path(built, col);
                            }
                        };

                    if let Some((x, y, h)) = cur_est {
                        draw_robot(x, y, h, p.accent, window);
                    }
                    if let Some((x, y, h)) = cur_truth {
                        draw_robot(x, y, h, cyan, window);
                    }
                },
            )
            .size_full(),
        )
}

pub(super) fn timeline_strip(s: &Session, cursor: f64, p: Palette) -> Div {
    let duration = s.duration.max(0.001);
    let marks: Vec<(f32, Rgba)> = s
        .event_indices
        .iter()
        .filter_map(|&idx| {
            let r = &s.rows[idx];
            let frac = (r.time? / duration).clamp(0.0, 1.0) as f32;
            let col = event_color(&r.kind, p);
            Some((frac, col))
        })
        .collect();
    let cursor_frac = (cursor / duration).clamp(0.0, 1.0) as f32;
    div()
        .h(px(28.))
        .w_full()
        .rounded_md()
        .border_1()
        .border_color(p.border)
        .bg(p.bg)
        .overflow_hidden()
        .child(
            canvas(
                |_, _, _| (),
                move |bounds, _, window, _| {
                    let w = f32::from(bounds.size.width);
                    let h = f32::from(bounds.size.height);
                    for &(frac, col) in &marks {
                        let x = bounds.left() + px(frac * w);
                        window.paint_quad(fill(
                            Bounds::new(
                                point(x, bounds.top() + px(4.0)),
                                size(px(2.5), px(h - 8.0)),
                            ),
                            with_alpha(col, 0.85),
                        ));
                    }
                    let cx = bounds.left() + px(cursor_frac * w);
                    window.paint_quad(fill(
                        Bounds::new(point(cx - px(1.0), bounds.top()), size(px(2.0), px(h))),
                        p.text,
                    ));
                },
            )
            .size_full(),
        )
}

pub(super) fn event_color(kind: &str, p: Palette) -> Rgba {
    if kind.contains("FAULT") || kind.contains("ERROR") || kind.contains("ABORT") {
        p.red
    } else if kind.contains("PATH") {
        p.blue
    } else if kind.contains("COMPETITION") || kind.contains("MODE") {
        p.green
    } else if kind.contains("LOCALIZATION") || kind.contains("REGISTER") {
        p.accent
    } else {
        p.muted
    }
}
