//! Shared host-side precomputed trajectory output.
use std::io::Write;
use ozton_math::path::Path;

pub fn write_path(out: &mut impl Write, name: &str, path: &Path) -> std::io::Result<()> {
    writeln!(out, "static {name}: &[ozton_math::path::PathSample] = &[")?;
    for sample in path.samples() {
        writeln!(
            out,
            "ozton_math::path::PathSample {{ pose: ozton_math::geometry::Pose::new(ozton_math::geometry::DVec2::new({:?}, {:?}), qty!((f64::from_bits({:#x})) rad)), curvature: {:?}, distance: {:?}, speed: {:?}, speed_cap: {:?}, time: {:?} }},",
            sample.pose.position.x,
            sample.pose.position.y,
            sample.pose.heading.value.to_bits(),
            sample.curvature,
            sample.distance,
            sample.speed,
            sample.speed_cap,
            sample.time,
        )?;
    }
    writeln!(out, "];")
}

