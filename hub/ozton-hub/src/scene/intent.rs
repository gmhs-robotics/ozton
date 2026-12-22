//! Direct motion references. A point command specifies an endpoint, not a planned spline.
use super::{draw_sphere, ground, line, Row, Session, WHITE};

pub(super) fn draw(session: &Session, t: f64, registration: &Row) {
    for row in session.rows_between("MOTION_TARGET", registration.time.unwrap_or_default(), t) {
        if row.line > registration.line {
            draw_command(row);
        }
    }
}

fn draw_command(row: &Row) -> Option<()> {
    let x = row.num("start_x_m")? as f32;
    let y = row.num("start_y_m")? as f32;
    let start = ground(x, y, 0.055);
    let h = row.num("target_heading_rad")? as f32;
    if matches!(row.text("command"), "turn" | "turn_to_point" | "swing") {
        line(start, start + ground(-h.sin(), h.cos(), 0.) * 0.20, WHITE);
        return Some(());
    }
    let end = ground(
        row.num("target_x_m")? as f32,
        row.num("target_y_m")? as f32,
        0.055,
    );
    let sweep = row.num("sweep_rad")? as f32;
    let radius = row.num("radius_m")? as f32 * sweep.signum();
    let h0 = row.num("start_heading_rad")? as f32;
    let point = |fraction: f32| {
        if radius == 0.0 {
            return start.lerp(end, fraction);
        }
        let angle = h0 + sweep * fraction;
        start + ground(angle.cos() - h0.cos(), angle.sin() - h0.sin(), 0.) * radius
    };
    let length = start.distance(end).max((sweep * radius).abs());
    let count = (length / 0.06).ceil().clamp(1., 512.);
    for i in 0..count as usize {
        line(
            point(i as f32 / count),
            point((i as f32 + 0.65) / count),
            WHITE,
        );
    }
    draw_sphere(end, 0.025, None, WHITE);
    Some(())
}
