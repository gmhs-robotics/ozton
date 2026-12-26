use super::{upgrade::install, *};

fn fixture_sdk(folder: &Path, version: &str, toolchain: &str) {
    let library = folder.join("robot/ozton");
    fs::create_dir_all(library.join("src")).unwrap();
    fs::write(folder.join("rust-toolchain.toml"), toolchain).unwrap();
    fs::write(library.join("src/lib.rs"), "").unwrap();
    fs::write(
        library.join("Cargo.toml"),
        format!("[package]\nname='ozton'\nversion='{version}'\nedition='2024'\n[features]\nlogging=[]\n"),
    ).unwrap();
}

#[test]
fn upgrade_resolves_the_locked_project_or_restores_the_previous_sdk() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path().join("Student Robot");
    // An unrelated checkout alongside this project must not select its compiler.
    let sibling = tmp.path().join("ozton");
    fs::create_dir(&sibling).unwrap();
    fs::write(
        sibling.join("rust-toolchain.toml"),
        "[toolchain]\nchannel='stable'",
    )
    .unwrap();
    let mut version = semver::Version::parse(VERSION).unwrap();
    if !version.pre.is_empty() {
        let doc = "[dependencies]\nozton = {path = 'vendor/ozton-1.0.0-alpha/robot/ozton'}"
            .parse()
            .unwrap();
        assert!(!inspect(&doc).unwrap().can_update);
        return;
    }
    version.pre = semver::Prerelease::new("rc.1").unwrap();
    let old = managed_path(&version.to_string());
    let previous = root.join(format!("vendor/ozton-{version}"));
    let bundle = tmp.path().join("bundle");
    let pin = include_str!("../../../../../rust-toolchain.toml");
    let old_pin = format!("# previous SDK\n{pin}");
    fixture_sdk(&previous, "0.4.0", &old_pin);
    fixture_sdk(&bundle, "0.4.1", pin);
    fs::create_dir_all(root.join("src")).unwrap();
    fs::write(root.join("src/main.rs"), "fn main() {}").unwrap();
    let toolchain = root.join("rust-toolchain.toml");
    fs::write(&toolchain, &old_pin).unwrap();
    let path = root.join("Cargo.toml");
    let manifest = |path: &str| {
        format!(
        "[package]\nname='starter'\nversion='0.1.0'\nedition='2024'\n[workspace]\nexclude=['vendor']\n[dependencies]\nozton = {{ path = \"{path}\", features = [\"logging\"] }} # keep\n"
    )
    };
    fs::write(&path, manifest("../ozton")).unwrap();
    assert!(install(&root, &bundle).is_err());
    assert_eq!(fs::read_to_string(&path).unwrap(), manifest("../ozton"));
    fs::write(&path, manifest(&old)).unwrap();
    let cargo = |args: &[&str]| {
        let output = crate::deploy::cargo_command()
            .current_dir(&root)
            .args(args)
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        String::from_utf8(output.stdout).unwrap()
    };
    cargo(&["generate-lockfile", "--offline"]);
    let lock = root.join("Cargo.lock");
    let locked = fs::read(&lock).unwrap();

    fs::write(&toolchain, "# hand-edited\n").unwrap();
    assert!(install(&root, &bundle).is_err());
    assert_eq!(fs::read_to_string(&toolchain).unwrap(), "# hand-edited\n");
    fs::write(&toolchain, &old_pin).unwrap();

    // An incompatible replacement cannot strand the project on a broken SDK.
    let incoming = bundle.join("robot/ozton/Cargo.toml");
    let valid = fs::read(&incoming).unwrap();
    fs::write(&incoming, "invalid manifest").unwrap();
    assert!(install(&root, &bundle).is_err());
    assert_eq!(fs::read(&lock).unwrap(), locked);
    assert_eq!(fs::read_to_string(&toolchain).unwrap(), old_pin);
    assert_eq!(fs::read_to_string(&path).unwrap(), manifest(&old));
    assert!(!root.join(format!("vendor/ozton-{VERSION}")).exists());

    fs::write(&incoming, valid).unwrap();
    install(&root, &bundle).unwrap();
    assert!(cargo(&["tree", "--offline", "--locked"]).contains("ozton v0.4.1"));
    assert_eq!(
        fs::read_to_string(&path).unwrap(),
        manifest(&managed_path(VERSION))
    );
    assert_eq!(fs::read_to_string(&toolchain).unwrap(), pin);
    assert!(previous.join("robot/ozton/Cargo.toml").is_file());
    assert!(install(&root, &bundle).is_err());
}
