"""Package a native Hub build and verify the staged files."""

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from package_linux import check_linux_binaries, debian
from package_macos import disk_image
from package_msix import msix
from package_windows import installer, sign_binaries
from release_assets import DESKTOP
from release_version import validate_version

ROOT = Path(__file__).resolve().parents[2]
ICON = ROOT / "ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png"
RESOURCES = Path(__file__).resolve().parent / "packaging"
DOCUMENTS = ("LICENSE-APACHE.md", "LICENSE-MIT.md", "README.md")


def stage(package, build_dir):
    binaries = package / "bin"
    binaries.mkdir(parents=True)
    extension = ".exe" if sys.platform == "win32" else ""
    shutil.copy2(build_dir / f"ozton{extension}", binaries)
    for filename in DOCUMENTS:
        source = ROOT / ("docs/releases.md" if filename == "README.md" else filename)
        shutil.copy2(source, package / filename)
    if sys.platform == "linux":
        rules = package / "lib/udev/rules.d"
        rules.mkdir(parents=True)
        shutil.copy2(RESOURCES / "70-ozton-v5.rules", rules)
    data = package / "share/ozton-hub"
    shutil.copytree(ROOT / "hub/ozton-hub/themes", data / "themes")
    subprocess.run(["cargo", "xtask", "stage-sdk", data / "sdk"], cwd=ROOT, check=True)
    hub = binaries / f"ozton{extension}"
    if not os.access(hub, os.X_OK) or not hub.stat().st_size:
        raise SystemExit(f"Missing Hub executable: {hub}")
    if not (data / "themes/ozton.toml").is_file():
        raise SystemExit(f"Missing built-in theme under {data}")
    for source in ("Cargo.toml", "robot/ozton/Cargo.toml", "simulation/vex-sdk-mock/Cargo.toml"):
        if not (data / "sdk" / source).is_file():
            raise SystemExit(f"Missing SDK source: {source}")


def bundle_demo(package, build_dir, target):
    extension = ".exe" if sys.platform == "win32" else ""
    sdk = package / "share/ozton-hub/sdk"
    example = sdk / "examples/drivetrain-28002a"
    demo_target = build_dir.resolve().parents[1] / "drive-demo"
    # Resolve config from the SDK root to avoid the robot's V5 build-std settings.
    # Use the release target's baseline CPU so the demo runs on other machines.
    subprocess.run(
        [
            "cargo", "build", "--release", "--locked", "--target", target,
            "--manifest-path", example / "Cargo.toml",
            "--target-dir", demo_target,
            "--features", "logging,ozton/override",
            "--config",
            "patch.crates-io.vex-sdk-mock.path="
            + json.dumps((sdk / "simulation/vex-sdk-mock").as_posix(), ensure_ascii=False),
        ],
        cwd=sdk,
        env={**os.environ, "OZTON_APP_BUILD_TARGET": target, "CARGO_RESOLVER_LOCKFILE_PATH": str(example / ".cargo/sim/Cargo.lock")},
        check=True,
    )
    shutil.copy2(
        demo_target / target / "release" / f"drivetrain-28002a{extension}",
        package / "bin" / f"ozton-drive-demo{extension}",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("target", choices=DESKTOP)
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--include-demo", action="store_true")
    args = parser.parse_args()
    validate_version(args.version)
    name = f"ozton-{args.version}-{args.target}"
    if args.include_demo:
        name += "-demo"
    portable, native = DESKTOP[args.target]
    if (
        native
        != {"linux": ".deb", "win32": "-setup.exe", "darwin": ".dmg"}[sys.platform]
    ):
        parser.error("build each package on its target OS")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as directory:
        work = Path(directory).resolve()
        package = work / name
        stage(package, args.build_dir)
        if args.include_demo:
            bundle_demo(package, args.build_dir, args.target)
        if sys.platform == "linux":
            check_linux_binaries(package / "bin", RESOURCES / "control")
        elif sys.platform == "win32":
            sign_binaries(package / "bin")

        shutil.make_archive(
            str(output / name),
            "zip" if portable == ".zip" else "gztar",
            root_dir=work,
            base_dir=name,
        )
        artifact = output / (name + native)
        if sys.platform == "win32":
            installer(package, args.version, artifact, RESOURCES)
            if not args.include_demo:
                msix(package, args.version, output / (name + ".msix"), RESOURCES)
        elif sys.platform == "darwin":
            disk_image(package, args.version, artifact, ICON)
        else:
            debian(package, args.version, artifact, RESOURCES, ICON)


if __name__ == "__main__":
    main()
