use std::{
    fs,
    path::{Path, PathBuf},
};

const EXAMPLE: &str = "examples/drivetrain-28002a";

fn installed() -> Option<(PathBuf, PathBuf)> {
    let sdk = ozton_analysis::project::installed_sdk()?;
    let hub = std::env::current_exe().ok()?;
    let binary = hub.with_file_name(format!("ozton-drive-demo{}", std::env::consts::EXE_SUFFIX));
    binary.is_file().then(|| (sdk.join(EXAMPLE), binary))
}

fn same_text(project: &Path, bundled: &Path) -> bool {
    fs::read_to_string(project)
        .ok()
        .zip(fs::read_to_string(bundled).ok())
        .is_some_and(|(project, bundled)| project.lines().eq(bundled.lines()))
}

pub(super) fn available(root: &Path) -> bool {
    root.ends_with(EXAMPLE)
        && installed().is_some_and(|(example, _)| {
            same_text(&root.join("Cargo.toml"), &example.join("Cargo.toml"))
        })
}

pub(super) fn binary(root: &Path) -> Result<PathBuf, crate::HubError> {
    let (example, binary) = installed().ok_or("The bundled demo is missing. Reinstall Hub.")?;
    for file in ["Cargo.toml", "src/main.rs", "cad/robot.ozcad/bundle.json"] {
        if !same_text(&root.join(file), &example.join(file)) {
            return Err(
                "Open the drivetrain example from the same release to drive the bundled demo."
                    .into(),
            );
        }
    }
    let mesh = "cad/robot.ozcad/meshes.glb";
    if fs::read(root.join(mesh))? != fs::read(example.join(mesh))? {
        return Err("The drivetrain demo mesh differs from the installed release.".into());
    }
    Ok(binary)
}
