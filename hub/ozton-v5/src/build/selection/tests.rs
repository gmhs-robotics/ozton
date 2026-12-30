use serde_json::json;

use super::*;

fn selection() -> Selection {
    Selection {
        package: "robot".into(),
        binary: "main".into(),
        package_id: "robot@1".into(),
        profile: "release",
        candidates: BTreeMap::new(),
        channels: BTreeSet::new(),
        seen: BTreeSet::new(),
    }
}

fn artifact(path: &str) -> serde_json::Result<Artifact> {
    serde_json::from_value(json!({
        "package_id":"robot@1",
        "target":{"name":"main","kind":["bin"],"crate_types":["bin"],"src_path":"main.rs"},
        "profile":{"opt_level":"s","debug_assertions":false,"overflow_checks":false,"test":false},
        "features":["logging"],"filenames":[], "executable":path, "fresh":false
    }))
}

#[test]
fn order_and_cache_do_not_choose_the_executable() -> Result<(), Box<dyn std::error::Error>> {
    let path = "target/thumbv7a-vex-v5/release/main";
    let mut fresh = artifact(path)?;
    fresh.fresh = true;
    let mut dep = artifact("other/thumbv7a-vex-v5/release/main")?;
    dep.package_id.repr = "dep@1".into();
    let mut other = artifact("target/thumbv7a-vex-v5/release/demo")?;
    other.target.name = "demo".into();
    let mut example = other.clone();
    example.target.name = "main".into();
    example.target.kind = vec![TargetKind::Example];
    let mut messages = vec![
        fresh,
        dep,
        other,
        example,
        artifact(path)?,
        artifact("target/release/main")?,
        artifact("target/thumbv7a-vex-v5/debug/main")?,
    ];
    for _ in 0..2 {
        let mut s = selection();
        for artifact in &messages {
            s.record(artifact.clone());
        }
        let result = s.finish()?;
        assert_eq!(result.path, Path::new(path));
        assert_eq!(result.features, ["logging"]);
        messages.reverse();
    }
    Ok(())
}

#[test]
fn missing_or_distinct_outputs_fail_closed() -> serde_json::Result<()> {
    assert!(selection().finish().is_err());
    let mut s = selection();
    for target in ["a", "b"] {
        s.record(artifact(&format!("{target}/thumbv7a-vex-v5/release/main"))?);
    }
    assert!(
        matches!(s.finish(), Err(V5Error::FirmwareSelection(e)) if e.contains("a/") && e.contains("b/"))
    );
    Ok(())
}
