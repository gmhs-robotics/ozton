"""Stage only tracked sources needed by a robot project and the host simulator."""

from pathlib import Path
import shutil
import subprocess
import sys
import tomllib


def stage_sdk(root: Path, destination: Path) -> None:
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
    tracked = subprocess.check_output([
        "git", "ls-files", "-z", "--", *members, "common/parameters.rs", "robot",
        "simulation/ozton-sim", "examples/first_robot.rs", "examples/drivetrain-28002a",
        "rust-toolchain.toml", "LICENSE-APACHE.md", "LICENSE-MIT.md", "README.md",
    ], cwd=root)
    for name in tracked.decode("utf-8").split("\0"):
        if name:
            path = destination / name
            path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(root / name, path)


if __name__ == "__main__":
    stage_sdk(Path(__file__).resolve().parents[2], Path(sys.argv[1]))
