//! Shared host-side precomputed trajectory output.
use ozton_math::path::Path;
use std::io::Write;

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
    writeln!(out, "];")?;
    // The exact host-generated profile travels with the staged build. Nothing is
    // reconstructed by the desktop and this file never enters robot memory.
    if let Some(dir) = std::env::var_os("OUT_DIR") {
        if !name.is_empty() && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_') {
            let file = std::fs::File::create(
                std::path::PathBuf::from(dir).join(format!("ozton-path-{name}.json")),
            )?;
            let mut json = std::io::BufWriter::new(file);
            write!(json, "{{\"name\":\"{name}\",\"samples\":[")?;
            for (i, s) in path.samples().iter().enumerate() {
                let values = [
                    s.pose.position.x,
                    s.pose.position.y,
                    s.pose.heading.value,
                    s.curvature,
                    s.distance,
                    s.speed,
                    s.speed_cap,
                    s.time,
                ];
                if values.iter().any(|v| !v.is_finite()) {
                    return Err(std::io::Error::new(
                        std::io::ErrorKind::InvalidData,
                        "Nonfinite generated path sample",
                    ));
                }
                if i != 0 {
                    write!(json, ",")?;
                }
                write!(json, "{values:?}")?;
            }
            writeln!(json, "]}}")?;
            json.flush()?;
        }
    }
    Ok(())
}
