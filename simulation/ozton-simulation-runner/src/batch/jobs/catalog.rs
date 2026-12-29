use ozton_simulator::launch::Settings;

use super::*;

/// Query the compiled registry in a disabled simulator. No touchscreen coordinates or source parsing.
pub fn routes(root: &Path) -> Result<Vec<Value>, RunError> {
    let binary = prepare::build(root, &CancellationToken::new())?;
    let _slot = budget::acquire(&CancellationToken::new())?;
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("routes");
    let mut settings = Settings::default();
    settings.set("OZTON_SIM_MODE", "disabled");
    settings.set("OZTON_SIM_FIELD", "empty");
    settings.set("OZTON_SIM_START_POSE", "0,0,0");
    settings.set("OZTON_SIM_SPEED", "sprint");
    settings.set("OZTON_SIM_DURATION_S", "15");
    let mut cmd = Command::new(&binary.path);
    settings.configure_child(&mut cmd)?;
    let mut child = cmd
        .current_dir(root)
        .arg("--ozton-catalog")
        .arg(&path)
        .stdout(Stdio::null())
        .spawn()?;
    let start = Instant::now();
    loop {
        match child.try_wait() {
            Ok(Some(status)) if status.success() && path.is_file() => break,
            Ok(None) if start.elapsed() < Duration::from_secs(20) => {
                std::thread::sleep(Duration::from_millis(25))
            }
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(RunError::Sim(
                    "Route discovery failed. Use a project with an updated Ozton runtime.".into(),
                ));
            }
        }
    }
    std::fs::read_to_string(path)?
        .lines()
        .map(|line| {
            let columns: Vec<_> = line.split('\t').collect();
            let [label, setup, alliance, side] = columns.as_slice() else {
                return Err(RunError::Sim("Malformed route binding".into()));
            };
            Ok(json!({ "label":label,"setup":setup,"alliance":alliance,"side":side }))
        })
        .collect()
}
