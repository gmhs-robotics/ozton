"""Package a native Hub build and exercise the redistributable files."""

import argparse
import json
import os
import shutil
import subprocess
import sys
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory

from package_linux import check_linux_binaries, debian
from package_macos import disk_image
from package_windows import installer, sign_binaries
from release_assets import DESKTOP
from release_version import validate_version

ROOT = Path(__file__).resolve().parents[2]
ICON = ROOT / "ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png"
RESOURCES = Path(__file__).resolve().parent / "packaging"
DOCUMENTS = ("LICENSE-APACHE.md", "LICENSE-MIT.md", "README.md")


def xtask(*args):
    subprocess.run(["cargo", "xtask", *args], cwd=ROOT, check=True)


def stage(package, build_dir):
    binaries = package / "bin"
    binaries.mkdir(parents=True)
    extension = ".exe" if sys.platform == "win32" else ""
    for executable in ("ozton-hub", "ozton-cli"):
        shutil.copy2(build_dir / f"{executable}{extension}", binaries)
    for filename in DOCUMENTS:
        source = ROOT / ("docs/releases.md" if filename == "README.md" else filename)
        shutil.copy2(source, package / filename)
    if sys.platform == "linux":
        rules = package / "lib/udev/rules.d"
        rules.mkdir(parents=True)
        shutil.copy2(RESOURCES / "70-ozton-v5.rules", rules)
    data = package / "share/ozton-hub"
    shutil.copytree(ROOT / "hub/ozton-hub/themes", data / "themes")
    xtask("stage-sdk", data / "sdk")


def smoke(binaries, version, *, test_project=False):
    extension = ".exe" if sys.platform == "win32" else ""
    cli = binaries / f"ozton-cli{extension}"
    hub = binaries / f"ozton-hub{extension}"
    data = binaries.parent / "share/ozton-hub"
    if not os.access(hub, os.X_OK) or not hub.stat().st_size:
        raise SystemExit(f"Missing Hub executable: {hub}")
    if not (data / "themes/ozton.toml").is_file():
        raise SystemExit(f"Missing built-in theme under {data}")
    with TemporaryDirectory() as cwd:
        reported = subprocess.check_output([cli, "--version"], cwd=cwd, text=True)
        if reported.strip() != f"ozton-cli {version}":
            raise SystemExit(f"Unexpected CLI version: {reported.strip()}")
        capabilities = subprocess.check_output([cli, "capabilities"], cwd=cwd)
        if json.loads(capabilities).get("name") != "ozton-hub":
            raise SystemExit("Unexpected CLI capabilities response")
        if test_project:
            xtask("student-workflow", cli.resolve(), cwd)
            project = Path(cwd) / "Student Robot"
        else:
            env = os.environ.copy()
            env.pop("OZTON_FIRMWARE_PATH", None)
            project = Path(cwd) / "Robot Project"
            subprocess.run(
                [cli, "init", project, "Release smoke test", "drivetrain"], cwd=cwd, env=env, check=True
            )
        for source in (
            "Cargo.toml",
            "robot/ozton/Cargo.toml",
            "simulation/ozton-sim/Cargo.toml",
        ):
            installed = data / "sdk" / source
            vendored = project / f"vendor/ozton-{version}" / source
            if (
                not installed.is_file()
                or not vendored.is_file()
                or installed.read_bytes() != vendored.read_bytes()
            ):
                raise SystemExit(f"Missing or inconsistent SDK source: {source}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("target", choices=DESKTOP)
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument(
        "--test-install",
        action="store_true",
        help="Install and uninstall on a disposable Windows runner",
    )
    parser.add_argument(
        "--test-project", action="store_true",
        help="Simulate and stage firmware from the archive, mounted Mac app or installed Windows app",
    )
    parser.add_argument(
        "--package-only", action="store_true",
        help="Create macOS downloads without mounting the DMG or executing target binaries",
    )
    args = parser.parse_args()
    if args.package_only and (sys.platform != "darwin" or args.test_install or args.test_project):
        parser.error("--package-only requires a Mac build without runtime checks")
    validate_version(args.version)
    name = f"ozton-{args.version}-{args.target}"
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
        if sys.platform == "linux":
            check_linux_binaries(package / "bin", RESOURCES / "control")
        elif sys.platform == "win32":
            sign_binaries(package / "bin")

        archive = shutil.make_archive(
            str(output / name),
            "zip" if portable == ".zip" else "gztar",
            root_dir=work,
            base_dir=name,
        )
        check = None
        if not args.package_only:
            shutil.unpack_archive(archive, work / "portable")
            portable_bin = work / "portable" / name / "bin"
            check = partial(smoke, test_project=args.test_project)
            check(portable_bin, args.version)

        artifact = output / (name + native)
        if sys.platform == "win32":
            installer(
                package, args.version, artifact, RESOURCES, args.test_install, check
            )
        elif sys.platform == "darwin":
            disk_image(package, args.version, artifact, ICON, check)
        else:
            # The Ubuntu job runs the full workflow inside the installed system.
            debian(package, args.version, artifact, RESOURCES, ICON, smoke)


if __name__ == "__main__":
    main()
