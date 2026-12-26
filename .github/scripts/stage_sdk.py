"""Stage only tracked sources needed by a robot project and the host simulator."""

from pathlib import Path
import shutil
import subprocess
import argparse
import tomllib


def stage_sdk(root: Path, destination: Path, *, filtered=False) -> None:
    source = (root / "Cargo.toml").read_text(encoding="utf-8")
    members = [
        path for path in tomllib.loads(source)["workspace"]["members"]
        if path.startswith("common/") or path in (
            "simulation/ozton-physics", "simulation/ozton-sim-core"
        )
    ]
    # The standalone workspaces under robot/ and simulation/ozton-sim
    # reference both shared crates and the workspace lint/dependency tables.
    manifest = (
        '[workspace]\nexclude = ["robot", "simulation/ozton-sim"]\n'
        f'members = {members!r}\nresolver = "2"\n\n[workspace.package]\n'
        + source.split("[workspace.package]\n", 1)[1].split("[patch.", 1)[0]
    )
    tomllib.loads(manifest)
    destination.mkdir(parents=True)
    (destination / "Cargo.toml").write_text(manifest, encoding="utf-8")
    paths = [
        *members, "common/parameters.rs", "robot", "simulation/ozton-sim",
        "examples/first_robot.rs", "examples/drivetrain-28002a", "rust-toolchain.toml",
        "LICENSE-APACHE.md", "LICENSE-MIT.md", "README.md",
    ]
    if filtered:
        # A flake input is already filtered by Git and has no .git directory.
        for name in paths:
            source_path = root / name
            target = destination / name
            target.parent.mkdir(parents=True, exist_ok=True)
            if source_path.is_dir():
                shutil.copytree(source_path, target, ignore=shutil.ignore_patterns("target"))
            else:
                shutil.copyfile(source_path, target)
        return

    tracked = subprocess.check_output(["git", "ls-files", "-z", "--", *paths], cwd=root)
    for name in tracked.decode("utf-8").split("\0"):
        if name:
            path = destination / name
            path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(root / name, path)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--filtered-source", type=Path)
    args = parser.parse_args()
    root = args.filtered_source or Path(__file__).resolve().parents[2]
    stage_sdk(root, args.destination, filtered=args.filtered_source is not None)
