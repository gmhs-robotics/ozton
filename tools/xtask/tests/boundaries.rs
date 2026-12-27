//! Follow resolved production edges only. Build tools and tests may use a frontend.
use std::{collections::HashSet, path::Path};

use anyhow::{Context, Result, bail};
use cargo_metadata::{CargoOpt, DependencyKind, Metadata, MetadataCommand};

fn graph(manifest: &str, all_features: bool) -> Result<Metadata> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut command = MetadataCommand::new();
    command
        .current_dir(root)
        .manifest_path(manifest)
        .other_options(vec![
            "--locked".into(),
            "--filter-platform".into(),
            rustc_version::version_meta()?.host,
        ]);
    if all_features {
        command.features(CargoOpt::AllFeatures);
    }
    Ok(command.exec()?)
}

fn forbid(graph: &Metadata, package: &str, forbidden: &[&str]) -> Result<()> {
    let root = graph
        .workspace_packages()
        .into_iter()
        .find(|p| p.name == package)
        .with_context(|| format!("missing workspace package {package}"))?;
    let resolve = graph
        .resolve
        .as_ref()
        .context("missing resolved dependencies")?;
    let mut visited = HashSet::new();
    let mut pending = vec![(&root.id, package.to_owned())];
    while let Some((id, path)) = pending.pop() {
        if !visited.insert(id) {
            continue;
        }
        for dep in &resolve[id].deps {
            if !dep
                .dep_kinds
                .iter()
                .any(|kind| kind.kind == DependencyKind::Normal)
            {
                continue;
            }
            let name = graph[&dep.pkg].name.as_str();
            let chain = format!("{path} -> {name}");
            if forbidden.contains(&name) {
                bail!("forbidden dependency: {chain}");
            }
            pending.push((&dep.pkg, chain));
        }
    }
    Ok(())
}

#[test]
fn host_frontends_remain_independent() -> Result<()> {
    let host = graph("Cargo.toml", false)?;
    forbid(
        &host,
        "ozton-workspace",
        &["ozton-cli", "ozton-hub", "gpui"],
    )?;
    forbid(&host, "ozton-cli", &["ozton-hub", "gpui"])?;
    forbid(&host, "ozton-hub", &["ozton-cli"])
}

#[test]
fn portable_cores_do_not_pull_in_the_v5_sdk() -> Result<()> {
    // Motion intentionally uses vexide for its competition clock.
    for (manifest, packages) in [
        (
            "Cargo.toml",
            &["ozton-game", "ozton-physics", "ozton-math"][..],
        ),
        (
            "robot/Cargo.toml",
            &["ozton-localization", "ozton-diagnostics"][..],
        ),
    ] {
        let graph = graph(manifest, true)?;
        for package in packages {
            forbid(&graph, package, &["vexide", "vex-sdk"])?;
        }
    }
    Ok(())
}
