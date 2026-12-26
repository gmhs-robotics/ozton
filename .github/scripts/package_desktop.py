"""Package a native Hub build and exercise the redistributable files."""

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from package_macos import disk_image
from package_windows import installer, sign_binaries
from release_assets import DESKTOP
from release_version import validate_version
from stage_sdk import stage_sdk
from student_workflow import student_workflow

ROOT = Path(__file__).resolve().parents[2]
ICON = ROOT / "ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png"
RESOURCES = Path(__file__).resolve().parent / "packaging"
DOCUMENTS = ("LICENSE-APACHE.md", "LICENSE-MIT.md", "README.md")


def stage(package, build_dir):
    binaries = package / "bin"
    binaries.mkdir(parents=True)
    extension = ".exe" if sys.platform == "win32" else ""
    for executable in ("ozton-hub", "ozton-cli"):
        shutil.copy2(build_dir / f"{executable}{extension}", binaries)
    for filename in DOCUMENTS:
        source = ROOT / ("docs/releases.md" if filename == "README.md" else filename)
        shutil.copy2(source, package / filename)
    data = package / "share/ozton-hub"
    shutil.copytree(ROOT / "hub/ozton-hub/themes", data / "themes")
    stage_sdk(ROOT, data / "sdk")


def smoke(binaries, version):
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


def debian(package, version, output):
    work = package.parent
    root = work / "deb"
    prefix = root / "usr"
    docs = prefix / "share/doc/ozton-hub"
    docs.mkdir(parents=True)
    for filename in DOCUMENTS:
        shutil.copy2(package / filename, docs)
    shutil.copytree(package / "bin", prefix / "bin")
    shutil.copytree(package / "share", prefix / "share", dirs_exist_ok=True)
    for directory, source, name in [
        ("applications", RESOURCES / "ozton-hub.desktop", "ozton-hub.desktop"),
        ("pixmaps", ICON, "ozton-hub.png"),
    ]:
        destination = prefix / "share" / directory
        destination.mkdir()
        shutil.copy2(source, destination / name)

    # Debian sorts '~' before the final release with the same numeric version.
    control = (RESOURCES / "control").read_text(encoding="utf-8")
    metadata = root / "DEBIAN"
    metadata.mkdir()
    (metadata / "control").write_text(
        control.format(version=version.replace("-rc.", "~rc.")), encoding="utf-8"
    )
    subprocess.run(
        ["dpkg-deb", "--root-owner-group", "--build", root, output], check=True
    )
    subprocess.run(["dpkg-deb", "--extract", output, work / "installed"], check=True)
    smoke(work / "installed/usr/bin", version)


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
        help="Build and simulate a fresh drivetrain project from the extracted archive",
    )
    args = parser.parse_args()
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
        if sys.platform == "win32":
            sign_binaries(package / "bin")

        archive = shutil.make_archive(
            str(output / name),
            "zip" if portable == ".zip" else "gztar",
            root_dir=work,
            base_dir=name,
        )
        shutil.unpack_archive(archive, work / "portable")
        portable_bin = work / "portable" / name / "bin"
        smoke(portable_bin, args.version)
        if args.test_project:
            binary = "ozton-cli.exe" if sys.platform == "win32" else "ozton-cli"
            with TemporaryDirectory() as folder:
                student_workflow(portable_bin / binary, Path(folder))

        artifact = output / (name + native)
        if sys.platform == "win32":
            installer(
                package, args.version, artifact, RESOURCES, args.test_install, smoke
            )
        elif sys.platform == "darwin":
            disk_image(package, args.version, artifact, ICON, smoke)
        else:
            debian(package, args.version, artifact)


if __name__ == "__main__":
    main()
