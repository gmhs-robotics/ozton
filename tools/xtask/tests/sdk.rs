use std::{fs, path::Path, process::Command};

use anyhow::Result;
use walkdir::WalkDir;

#[test]
fn filtered_source_reproduces_the_tracked_sdk() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let git = temp.path().join("tracked");
    let filtered = temp.path().join("filtered");
    let stage = || {
        let mut command = Command::new(env!("CARGO_BIN_EXE_xtask"));
        command.arg("stage-sdk");
        command
    };
    assert!(stage().arg(&git).status()?.success());
    // Recreate the filtered Nix source with no repository metadata.
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    fs::copy(git.join("Cargo.toml"), temp.path().join("expected.toml"))?;
    fs::copy(root.join("Cargo.toml"), git.join("Cargo.toml"))?;
    fs::create_dir_all(git.join("robot/target"))?;
    fs::write(git.join("robot/target/stale"), "ignored")?;
    assert!(
        stage()
            .arg(&filtered)
            .arg("--filtered-source")
            .arg(&git)
            .status()?
            .success()
    );
    assert!(!filtered.join("robot/target").exists());
    fs::copy(temp.path().join("expected.toml"), git.join("Cargo.toml"))?;
    for entry in WalkDir::new(&git)
        .into_iter()
        .filter_entry(|e| e.file_name() != "target")
    {
        let entry = entry?;
        if entry.file_type().is_file() {
            let path = entry.path().strip_prefix(&git)?;
            assert_eq!(
                fs::read(entry.path())?,
                fs::read(filtered.join(path))?,
                "{path:?}"
            );
        }
    }
    let manifest =
        fs::read_to_string(filtered.join("Cargo.toml"))?.parse::<toml_edit::DocumentMut>()?;
    assert!(!manifest.contains_key("patch"));
    assert!(manifest["workspace"]["lints"].is_table());
    assert!(manifest["workspace"]["dependencies"].is_table());
    assert!(!filtered.join("hub").exists());
    assert!(!filtered.join("tools").exists());
    assert!(
        filtered
            .join("examples/drivetrain-28002a/cad/robot.ozcad/meshes.glb")
            .is_file()
    );
    Ok(())
}
