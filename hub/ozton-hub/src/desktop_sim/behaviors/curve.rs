use super::*;
pub(super) fn edit(
    ui: &mut Form,
    points: &mut Vec<Point>,
    spread: &mut f64,
    preview: &mut preview::Preview,
) {
    ui.weak("Raised loader · inward → · free flight until contact");
    ui.row(|ui| {
        ui.choice(&mut preview.drawing, false, "Move points");
        ui.choice(&mut preview.drawing, true, "Draw path");
    });
    ui.weak(if preview.drawing {
        "Draw down from the piece. Each point uses the free-fall time at that height."
    } else {
        "Drag a numbered target. The line shows the fitted drop."
    });
    let end = points.last().map_or(0.2, |p| p.time_s).max(0.2);
    let span = preview.span.max(0.01);
    let [ox, oy] = preview.origin;
    let project = |[x, _, z]: [f64; 3]| [ox + x as f32 / span, oy + z as f32 / span];
    let mut lines = vec![(vec![[ox, oy], [ox, 1.]], ui.p.outline)];
    if let Ok(v) = fit(points) {
        let speed = v.iter().map(|n| n * n).sum::<f64>().sqrt();
        let valid = speed <= 1. && v[2] >= -1e-9;
        lines.push((
            (0..=100)
                .map(|i| project(trajectory(v, end * i as f64 / 100.)))
                .collect(),
            if valid { ui.p.accent } else { ui.p.danger },
        ));
        ui.label(format!("Release · {speed:.3} m/s"));
        if !valid {
            ui.colored_label(ui.p.danger, "Use a downward drop at up to 1 m/s.")
        }
    }
    let labels = points
        .iter()
        .enumerate()
        .map(|(i, p)| (project(p.offset_m), (i + 1).to_string(), ui.p.accent))
        .collect();
    if let Some([x, y]) = ui.diagram(&preview.side, 272., lines, labels) {
        let inward = ((x - ox) * span) as f64;
        let down = ((y - oy) * span) as f64;
        if preview.drawing {
            if down >= 0.001 {
                let t = fall_time(down);
                if !preview.stroke {
                    points.clear();
                    preview.stroke = true;
                }
                let sample = Point {
                    time_s: t,
                    offset_m: [inward, 0., down],
                };
                if points.last().is_none_or(|p| t >= p.time_s + 0.025) {
                    points.push(sample);
                }
            }
        } else {
            let distance = |p: &Point| {
                let [a, b] = project(p.offset_m);
                (x - a).hypot(y - b)
            };
            let index = preview.handle.or_else(|| {
                points
                    .iter()
                    .enumerate()
                    .min_by(|(_, a), (_, b)| distance(a).total_cmp(&distance(b)))
                    .map(|(i, _)| i)
            });
            preview.handle = index;
            if let Some(p) = index.and_then(|i| points.get_mut(i)) {
                p.offset_m[0] = inward;
                p.offset_m[2] = down;
            }
        }
    } else {
        preview.stroke = false;
        preview.handle = None;
    }
    let mut remove = None;
    for (i, point) in points.iter_mut().enumerate() {
        ui.scope(i, |ui| {
            ui.row(|ui| {
                ui.number(&mut point.time_s, Some(0.01..=1.), "s");
                if ui.button(format!("Remove {}", i + 1)) {
                    remove = Some(i)
                }
            });
            for (v, unit) in point.offset_m.iter_mut().zip(["Inward", "North", "Down"]) {
                ui.row(|ui| {
                    ui.number(v, None, "m");
                    ui.label(unit);
                });
            }
        });
    }
    if let Some(i) = remove {
        points.remove(i);
    }
    let t = points.last().map_or(0.1, |p| p.time_s + 0.05);
    if ui.enabled_action(t <= 1., "Add point") {
        points.push(Point {
            time_s: t,
            offset_m: trajectory(fit(points).unwrap_or([0.; 3]), t),
        });
    }
    ui.row(|ui| {
        ui.number(spread, Some(0.0..=1.), "m/s");
        ui.label("Spread per axis (±)");
    });
}
