use std::{
    fs, io,
    path::{Path, PathBuf},
    process::Command,
};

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
                "Install Blender 4.5 or later on PATH or set OZTON_BLENDER to its executable"
                    .to_owned()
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

pub(super) fn movie_path(scene: &Path) -> Result<PathBuf, crate::HubError> {
    if !scene
        .extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("blend"))
    {
        return Err("Choose a filename ending in .blend".into());
    }
    let movie = scene.with_extension("mp4");
    for path in [scene, &movie] {
        match path.symlink_metadata() {
            Ok(_) => {
                return Err(
                    format!("{} already exists. Choose a new filename.", path.display()).into(),
                )
            }
            Err(error) if error.kind() == io::ErrorKind::NotFound => (),
            Err(error) => return Err(error.into()),
        }
    }
    Ok(movie)
}

pub(super) fn render(executable: &Path, scene: &Path) -> io::Result<()> {
    // Keep the render command outside the .blend so reopening it never starts a job.
    let mut child = Command::new(executable)
        .arg("--disable-autoexec")
        .arg(scene)
        .arg("--python-expr")
        .arg(include_str!("render.py"))
        .spawn()?;
    std::thread::spawn(move || {
        let _ = child.wait();
    });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn protects_both_export_files() -> Result<(), crate::HubError> {
        let folder = tempfile::tempdir()?;
        let scene = folder.path().join("Final run.v2.blend");
        let movie = folder.path().join("Final run.v2.mp4");
        assert_eq!(movie_path(&scene)?, movie);
        assert!(movie_path(&movie).is_err());
        fs::write(&movie, [])?;
        assert!(movie_path(&scene).is_err());
        let existing = folder.path().join("Other.blend");
        fs::write(&existing, [])?;
        assert!(movie_path(&existing).is_err());
        Ok(())
    }
}
