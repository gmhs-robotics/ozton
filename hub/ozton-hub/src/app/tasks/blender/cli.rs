use std::{fs, io, path::Path, process::Command};

pub(super) fn build(executable: &Path, folder: &Path) -> Result<(), crate::HubError> {
    let script = folder.join("build_scene.py");
    fs::write(&script, include_str!("build_scene.py"))?;
    fs::write(folder.join("cameras.py"), include_str!("cameras.py"))?;
    fs::write(folder.join("materials.py"), include_str!("materials.py"))?;
    fs::write(folder.join("studio.py"), include_str!("studio.py"))?;
    fs::write(folder.join("tuning.py"), include_str!("tuning.py"))?;
    fs::write(folder.join("benchmark.py"), include_str!("benchmark.py"))?;
    fs::write(folder.join("animation.py"), include_str!("animation.py"))?;
    let output = Command::new(executable)
        .env("ALSOFT_DRIVERS", "null")
        .args([
            "--background",
            "-noaudio",
            "--factory-startup",
            "--disable-autoexec",
            "--python-exit-code",
            "1",
            "--python",
        ])
        .arg(script)
        .arg("--")
        .arg(folder)
        .arg(ozton_analysis::paths::settings_dir().join("cycles"))
        .output()
        .map_err(|error| {
            if error.kind() == io::ErrorKind::NotFound {
                "Install Blender 4.5 or later and choose its executable in Export".to_owned()
            } else {
                format!("Could not start Blender ({error})")
            }
        })?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        let detail = if stderr.trim().is_empty() {
            &stdout
        } else {
            &stderr
        };
        let lines: Vec<_> = detail
            .lines()
            .rev()
            .filter(|line| !line.trim().is_empty())
            .take(5)
            .collect();
        return Err(format!(
            "Blender export failed ({})\n{}",
            output.status,
            lines.into_iter().rev().collect::<Vec<_>>().join("\n")
        )
        .into());
    }
    Ok(())
}
