use super::*;
pub(super) fn select_link(ui: &mut Form, link: &mut String, links: &[String]) {
    link_options(ui, "Body", "Entire robot", link, links);
}

pub(super) fn link_options(
    ui: &mut Form,
    label: &str,
    origin: &str,
    link: &mut String,
    links: &[String],
) {
    let options = std::iter::once((String::new(), origin.to_owned()))
        .chain(links.iter().map(|id| (id.clone(), id.clone())));
    ui.select(label, link, options);
}
pub(super) fn edit(
    ui: &mut Form,
    op: &mut Op,
    field: Option<&FieldSpec>,
    links: &[String],
    top: &crate::render3d::Viewport,
) {
    let [w, h] = field.map_or([1.8; 2], |f| f.half_extents_m);
    let map = |[x, y]: [f64; 2]| [(0.5 + x / (2. * w)) as f32, (0.5 - y / (2. * h)) as f32];
    let mut paths = Vec::new();
    if let Some(f) = field {
        for z in &f.zones {
            let selected = matches!(op,Op::Region{zone,..} if *zone==z.id);
            let line = z
                .polygon_xy_m
                .iter()
                .chain(z.polygon_xy_m.first())
                .copied()
                .map(map)
                .collect();
            paths.push((line, if selected { ui.p.accent } else { ui.p.outline }));
        }
    }
    let mut labels = vec![];
    match op {
        Op::Region { zone, .. } => {
            let zones = field.into_iter().flat_map(|f| &f.zones);
            ui.select("Zone", zone, zones.map(|z| (z.id.clone(), z.name.clone())));
        }
        Op::Rect {
            center_m: [x, y],
            half_m: [a, b],
            ..
        } => {
            paths.push((
                [
                    [*x - *a, *y - *b],
                    [*x + *a, *y - *b],
                    [*x + *a, *y + *b],
                    [*x - *a, *y + *b],
                    [*x - *a, *y - *b],
                ]
                .map(map)
                .to_vec(),
                ui.p.accent,
            ));
        }
        Op::Near {
            point_m: [x, y],
            radius_m: r,
        } => {
            paths.push((
                (0..=48)
                    .map(|i| {
                        let (s, c) = (std::f64::consts::TAU * i as f64 / 48.).sin_cos();
                        map([*x + *r * c, *y + *r * s])
                    })
                    .collect(),
                ui.p.accent,
            ));
            ui.row(|ui| {
                ui.number(r, None, "m");
                ui.label("Radius");
            });
        }
        Op::Approaching { point_m } => labels.push((map(*point_m), "Target".into(), ui.p.accent)),
        _ => {}
    }
    let drag = ui.diagram_aspect(top, 272., (w / h) as f32, paths, labels);
    if let (Op::Region { zone, .. }, Some(field)) = (&mut *op, field) {
        ui.weak("Click an outlined zone to select it.");
        if let Some([x, y]) = drag {
            if let Some(hit) = field.zones.iter().find(|z| {
                let polygon = &z.polygon_xy_m;
                polygon
                    .iter()
                    .zip(polygon.iter().cycle().skip(1))
                    .filter(|(a, b)| {
                        let [ax, ay] = map(**a);
                        let [bx, by] = map(**b);
                        (ay > y) != (by > y) && x < ax + (bx - ax) * (y - ay) / (by - ay)
                    })
                    .count()
                    % 2
                    == 1
            }) {
                zone.clone_from(&hit.id)
            }
        }
    }
    if let Op::Rect {
        center_m: point_m, ..
    }
    | Op::Near { point_m, .. }
    | Op::Approaching { point_m } = op
    {
        if let Some([x, y]) = drag {
            *point_m = [(2. * x as f64 - 1.) * w, (1. - 2. * y as f64) * h]
        }
        ui.weak("Drag to place the center · north is up");
        ui.row(|ui| {
            ui.number(&mut point_m[0], None, "X m");
            ui.number(&mut point_m[1], None, "Y m");
        });
    }
    if let Op::Rect { half_m, .. } = op {
        ui.row(|ui| {
            ui.number(&mut half_m[0], None, "m");
            ui.label("Half-width");
        });
        ui.row(|ui| {
            ui.number(&mut half_m[1], None, "m");
            ui.label("Half-depth");
        });
    }
    if let Op::Region { link, inside, .. } | Op::Rect { link, inside, .. } = op {
        ui.row(|ui| {
            ui.choice(inside, true, "Fully inside");
            ui.choice(inside, false, "Overlapping");
        });
        select_link(ui, link, links);
    }
}
