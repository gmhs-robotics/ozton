use super::*;

pub(super) fn goals(export: &Export, goal: &mut Table, out: &Path) -> Result<(), Error> {
    let [alliance, neutral, midfield] = nodes(export, goal)?;
    let [a, n, m] = [alliance, neutral, midfield].map(|mesh| mesh.range(|p| p[1])[1]);
    // Exclude fasteners below the floor and decals around the housing.
    let [left, right] = alliance.range(|p| p[0]);
    let lip = |mesh: &Mesh, top: f64| {
        radial_range(mesh.points.iter().copied().filter(|p| top - p[1] < MICRON))
    };
    let [opening, _] = lip(alliance, a)?;
    for (mesh, top) in [(neutral, n), (midfield, m)] {
        let [lo, hi] = mesh.range(|p| p[0]);
        if ((hi - lo) - (right - left)).abs() > MICRON
            || (lip(mesh, top)?[0] - opening).abs() > MICRON
        {
            return Err("goal variants no longer share housing and rim dimensions".into());
        }
    }
    // Fit the shared octagonal proxy to the widest mid-height section of
    // the upper assembly, independent of the riser or tag orientation.
    // The bottom of the proxy is a solid sheet. Use the thickness of
    // the broad horizontal faces in the base of the alliance goal, which has no riser.
    let [under, over] = alliance.plate(|p| p[1] < a / 2., |p| p[1])?;
    if std::env::var_os("CARGO_FEATURE_SIMULATION").is_some() {
        goal_sections(alliance, over, out)?;
    }
    let radius = radial_range(alliance.slice(1, a / 2.))?[1];
    let upper = 2. * radius * (std::f64::consts::PI / 8.).cos();
    put(
        goal,
        &[
            ("base_thickness_m", over - under),
            ("housing_width_mm", right - left),
            ("upper_width_mm", upper),
            ("opening_radius_m", opening),
            ("alliance_top_mm", a),
            ("neutral_top_mm", n),
            ("midfield_top_mm", m),
            ("neutral_riser_mm", n - a),
            ("midfield_riser_mm", m - a),
        ],
    )
}

pub(super) fn toggle(export: &Export, toggle: &mut Table) -> Result<(), Error> {
    let [bar, mount] = nodes(export, toggle)?;
    // The extrusion runs along local X. The ridge is on +Z. The other
    // two ridges are one third of a turn apart around the section centre.
    let [left, right] = bar.range(|p| p[0]);
    let [flat, tip] = bar.range(|p| p[2]);
    let ridge = bar
        .points
        .iter()
        .max_by(|a, b| a[2].total_cmp(&b[2]))
        .ok_or("missing toggle ridge")?;
    let inner = bar
        .points
        .iter()
        .filter(|p| (p[1] - ridge[1]).abs() < MICRON && p[2] < tip - MICRON)
        .map(|p| p[2])
        .fold(f64::NEG_INFINITY, f64::max);
    let side = |sign: f64| {
        bar.points
            .iter()
            .max_by(|a, b| {
                let projection = |p: &Point| sign * 3_f64.sqrt() * p[1] - p[2];
                projection(a).total_cmp(&projection(b))
            })
            .ok_or("missing toggle side ridge")
    };
    let width = side(1.)?[1] - side(-1.)?[1];
    mount::measure(mount, toggle, right)?;
    put(
        toggle,
        &[
            ("length_m", right - left),
            ("tip", tip),
            ("section_height_m", tip - flat),
            ("shell_thickness_m", tip - inner),
            ("face_width_m", width),
        ],
    )
}

pub(super) fn loader(export: &Export, loader: &mut Table, span: f64) -> Result<(), Error> {
    let [body, rail] = nodes(export, loader)?;
    let top = body.range(|p| p[1])[1];
    // The opening is between the inner faces of the clear sheets. The
    // exterior bounds also contain the rail hardware behind the chute.
    let lip = |axis| body.slice(axis, 0.).filter(move |p| top - p[1] < MICRON);
    let half_width = lip(2).map(|p| p[0].abs()).fold(f64::INFINITY, f64::min);
    let [outer, front] = lip(0)
        .map(|p| p[2])
        .filter(|&z| z < 0.)
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], z| {
            [lo.min(z), hi.max(z)]
        });
    // The back of the fixed rail sits against the inner wall.
    let x = span - rail.range(|p| p[2])[1];
    put(
        loader,
        &[
            ("x", x),
            ("sheet_thickness", front - outer),
            ("top", top),
            ("half_width", half_width),
            ("front", x + front),
        ],
    )
}

// Cut the common housing into vertical radial profiles. Adjacent cuts bound
// one convex wedge, keeping the tapered bore open without the internal ribs.
fn goal_sections(mesh: &Mesh, base: f64, out: &Path) -> Result<(), Error> {
    // Four sectors per face of the octagonal housing.
    const SECTORS: usize = 32;
    let mut code = format!("const GOAL_BASE_TOP_M: f64 = {base:?};\n");
    code.push_str("const GOAL_SECTIONS: &[&[[f64; 3]]] = &[\n");
    for i in 0..SECTORS {
        let (sin, cos) = (std::f64::consts::TAU * i as f64 / SECTORS as f64).sin_cos();
        let mut points = Vec::new();
        for [a, b] in mesh.plane_segments(|[x, _, z]| x * sin + z * cos) {
            // Clip at the top of the solid bottom plate.
            for ([x, y, z], q) in [(a, b), (b, a)] {
                if y > base + MICRON && x * cos - z * sin > 0. {
                    points.push([x, -z, y]);
                    if q[1] <= base + MICRON {
                        let t = ((base - y) / (q[1] - y)).min(1.);
                        points.push([x + t * (q[0] - x), -z - t * (q[2] - z), base]);
                    }
                }
            }
        }
        // Each shared edge contributes the same cut on both incident faces.
        let key = |p: &Point| p.map(|v| (v / MICRON).round() as i64);
        points.sort_by_key(key);
        points.dedup_by_key(|p| key(p));
        if points.is_empty() {
            return Err("empty goal cross section".into());
        }
        writeln!(code, "    &{points:?},")?;
    }
    writeln!(code, "];")?;
    fs::write(out.join("goal_sections.rs"), code)?;
    Ok(())
}
