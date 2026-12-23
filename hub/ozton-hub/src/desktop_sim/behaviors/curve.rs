use super::*;
pub(super) fn edit(ui: &mut Form, points: &mut Vec<Point>, spread: &mut f64) {
    ui.weak("Free flight · drag a numbered target to adjust inward and down. North projects diagonally.");
    let end = points.last().map_or(0.2, |p| p.time_s).max(0.2);
    let span = (end + trajectory([0.; 3], end)[2]) as f32;
    let project = |[x, y, z]: [f64; 3]| {
        [
            0.5 + (x as f32 + 0.5 * y as f32) / span,
            0.1 + (z as f32 - 0.3 * y as f32) * 0.8 / span,
        ]
    };
    let mut lines = vec![
        (vec![[0.1, 0.1], [0.9, 0.1]], ui.p.outline),
        (vec![[0.5, 0.1], [0.5, 1.]], ui.p.outline),
        (vec![[0.35, 0.19], [0.65, 0.01]], ui.p.outline),
    ];
    if let Ok(v) = fit(points) {
        lines.push((
            (0..=64)
                .map(|i| project(trajectory(v, end * i as f64 / 64.)))
                .collect(),
            ui.p.accent,
        ));
        ui.label(format!(
            "Release · {:.3} m/s",
            v.iter().map(|x| x * x).sum::<f64>().sqrt()
        ));
    }
    let labels = points
        .iter()
        .enumerate()
        .map(|(i, p)| (project(p.offset_m), (i + 1).to_string(), ui.p.accent))
        .collect();
    if let Some([x, y]) = ui.diagram(200., lines, labels) {
        let distance = |p: &Point| {
            let [a, b] = project(p.offset_m);
            (x - a).hypot(y - b)
        };
        if let Some(p) = points
            .iter_mut()
            .min_by(|a, b| distance(a).total_cmp(&distance(b)))
        {
            p.offset_m[0] = ((x - 0.5) * span) as f64 - 0.5 * p.offset_m[1];
            p.offset_m[2] = ((y - 0.1) * span / 0.8) as f64 + 0.3 * p.offset_m[1];
        }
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
