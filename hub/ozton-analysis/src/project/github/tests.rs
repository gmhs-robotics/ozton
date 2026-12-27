use super::*;
#[test]
fn github_urls_only() {
    for good in ["team/bot", "https://github.com/team/bot.git/"] {
        let parsed = parse(good).unwrap();
        assert_eq!((parsed.owner, parsed.name), ("team", "bot"));
    }
    for bad in [
        "",
        "../foo",
        "team/..",
        "team/path/extra",
        "https://example.com/t/p",
        "--help/r",
        "t/r?token=x",
        "https://x@github.com/t/p",
        "t/r\\child",
    ] {
        assert!(parse(bad).is_err());
    }
}

fn git(dir: &Path, args: &[&str]) {
    let status = deploy::host_command("git")
        .current_dir(dir)
        .args([
            "-c",
            "user.name=Fixture",
            "-c",
            "user.email=fixture@example.invalid",
            "-c",
            "commit.gpgSign=false",
        ])
        .args(args)
        .status()
        .unwrap();
    assert!(status.success());
}

#[test]
fn imports_a_local_fixture_once_without_building() {
    let fixture = tempfile::tempdir().unwrap();
    let source = fixture.path();
    git(source, &["init", "-q"]);
    fs::write(source.join("Cargo.toml"), "[package]\nname='robot'\nversion='0.1.0'\n[dependencies]\nozton={path='../ozton/robot/ozton'}\n").unwrap();
    fs::write(source.join("build.rs"), "compile_error!(\"do not run\");").unwrap();
    git(source, &["add", "."]);
    git(source, &["commit", "-qm", "fixture"]);
    let dest = tempfile::tempdir().unwrap();
    let clone = || {
        let mut cmd = deploy::host_command("git");
        cmd.env("GIT_ALLOW_PROTOCOL", "file").arg("-c").arg(format!(
            "url.{}.insteadOf=https://github.com/team/robot.git",
            source.display()
        ));
        clone_into(
            parse("team/robot").unwrap(),
            dest.path(),
            cmd,
            &CancellationToken::new(),
        )
    };
    let import = clone().unwrap();
    assert!(import.root.join(".git").is_dir());
    assert_eq!(crate::project::load(&import.root).unwrap().name, "robot");
    assert!(import.root.join("cad/empty.gltf").is_file());
    assert!(import.notes.iter().any(|n| n.contains("CAD")));
    assert!(clone().is_err());
    assert!(import.root.join("Cargo.toml").exists());
    assert_eq!(fs::read_dir(dest.path()).unwrap().count(), 1);
}
