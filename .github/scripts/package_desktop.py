"""Package a native Hub build and verify the staged files."""

import argparse
import json
import os
import plistlib
import re
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.sax.saxutils import escape

from release_assets import DESKTOP
from release_version import validate_version

ROOT = Path(__file__).resolve().parents[2]
ICON = ROOT / "ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png"
RESOURCES = Path(__file__).resolve().parent / "packaging"
DOCUMENTS = ("LICENSE-APACHE.md", "LICENSE-MIT.md", "README.md")


def run(*args):
    subprocess.run(args, check=True)


def check_linux_binaries(binaries, control):
    metadata = control.read_text(encoding="utf-8")
    baseline = re.search(r"libc6 \(>= ([0-9.]+)\)", metadata)
    if not baseline:
        raise SystemExit("Missing minimum glibc version in the Debian control file")
    maximum = tuple(map(int, baseline[1].split(".")))
    for binary in sorted(binaries.iterdir()):
        check_linux_binary(binary, baseline[1], maximum)


def check_linux_binary(binary, baseline, maximum):
    elf = subprocess.check_output(
        ["readelf", "-W", "--program-headers", "--dynamic", "--version-info", binary],
        env={**os.environ, "LC_ALL": "C"},
        text=True,
    )
    loader = re.search(r"Requesting program interpreter: ([^\]]+)", elf)
    versions = re.findall(r"Name: GLIBC_([0-9.]+)", elf)
    required = max((tuple(map(int, v.split("."))) for v in versions), default=None)
    problems = []
    if not loader or loader[1] != "/lib64/ld-linux-x86-64.so.2":
        problems.append(f"unexpected loader {loader[1] if loader else 'missing'}")
    if not required or required > maximum:
        found = ".".join(map(str, required)) if required else "unknown"
        problems.append(f"requires glibc {found}, package declares {baseline}")
    for search in re.findall(r"\(R(?:UN)?PATH\).*?\[([^\]]*)\]", elf):
        if any(
            path != "$ORIGIN" and not path.startswith("$ORIGIN/")
            for path in search.split(":")
        ):
            problems.append("library search path depends on the build machine")
    if problems:
        reason = ", ".join(problems)
        raise SystemExit(
            f"{binary.name} cannot ship in the Ubuntu package ({reason}). "
            "Build in a clean Ubuntu 24.04 environment. Use the flake for NixOS."
        )


def debian(package, version, output, resources, icon):
    work = package.parent
    root = work / "deb"
    prefix = root / "usr"
    docs = prefix / "share/doc/ozton-hub"
    docs.mkdir(parents=True)
    for path in package.iterdir():
        if path.is_file():
            shutil.copy2(path, docs)
    shutil.copytree(package / "bin", prefix / "bin")
    shutil.copytree(package / "lib", prefix / "lib")
    shutil.copytree(package / "share", prefix / "share", dirs_exist_ok=True)
    for directory, source, name in [
        ("applications", resources / "ozton-hub.desktop", "ozton-hub.desktop"),
        ("pixmaps", icon, "ozton-hub.png"),
    ]:
        destination = prefix / "share" / directory
        destination.mkdir()
        shutil.copy2(source, destination / name)

    # Debian sorts '~' before the final release with the same numeric version.
    control = (resources / "control").read_text(encoding="utf-8")
    metadata = root / "DEBIAN"
    metadata.mkdir()
    (metadata / "control").write_text(
        control.format(version=version.replace("-rc.", "~rc.")), encoding="utf-8"
    )
    run("dpkg-deb", "--root-owner-group", "--build", root, output)


def app_icon(source, destination, work):
    iconset = work / "Ozton.iconset"
    iconset.mkdir()
    for size in (16, 32, 128, 256, 512):
        for scale in (1, 2):
            pixels = str(size * scale)
            suffix = "@2x" if scale == 2 else ""
            png = iconset / f"icon_{size}x{size}{suffix}.png"
            run("sips", "-z", pixels, pixels, source, "--out", png)
    run("iconutil", "--convert", "icns", "--output", destination, iconset)


def disk_image(package, version, output, icon):
    work = package.parent
    volume = work / "volume"
    app = volume / "Ozton Hub.app"
    contents = app / "Contents"
    resources = contents / "Resources"
    resources.mkdir(parents=True)
    (volume / "Applications").symlink_to("/Applications", target_is_directory=True)
    binaries = contents / "MacOS"
    shutil.copytree(package / "bin", binaries)
    for path in package.iterdir():
        if path.is_file():
            shutil.copy2(path, resources)
    shutil.copytree(package / "share", resources / "share")
    (contents / "share").symlink_to("Resources/share", target_is_directory=True)
    app_icon(icon, resources / "Ozton.icns", work)
    core, _, rc = version.partition("-rc.")
    info = {
        "CFBundleIdentifier": "org.gmhsrobotics.OztonHub",
        "CFBundleName": "Ozton Hub",
        "CFBundleExecutable": "ozton",
        "CFBundlePackageType": "APPL",
        "CFBundleIconFile": "Ozton.icns",
        "CFBundleShortVersionString": core,
        "CFBundleVersion": core + (f"fc{rc}" if rc else ""),
        "NSHighResolutionCapable": True,
        "NSLocalNetworkUsageDescription": "Connect to the Ozton companion on your local network.",
    }
    (contents / "Info.plist").write_bytes(plistlib.dumps(info))
    run("plutil", "-lint", contents / "Info.plist")
    arch = "arm64" if "aarch64" in output.name else "x86_64"
    identity = os.getenv("OZTON_MAC_SIGN_IDENTITY") or "-"
    profile = os.getenv("OZTON_MAC_NOTARY_PROFILE")
    if profile and identity == "-":
        raise SystemExit("Notarization requires a Developer ID Application identity")
    sign = ["codesign", "--force", "--sign", identity]
    if identity != "-":
        sign.extend(["--options", "runtime", "--timestamp"])
    run("lipo", binaries / "ozton", "-verify_arch", arch)
    demo = binaries / "ozton-drive-demo"
    if demo.is_file():
        run("lipo", demo, "-verify_arch", arch)
        run(*sign, demo)
    run(*sign, app)
    run("codesign", "--verify", "--deep", "--strict", app)
    run(
        "hdiutil",
        "create",
        "-volname",
        "Ozton Hub",
        "-srcfolder",
        volume,
        "-format",
        "UDZO",
        "-ov",
        output,
    )
    if identity != "-":
        run("codesign", "--force", "--sign", identity, "--timestamp", output)
    if profile:
        run(
            "xcrun",
            "notarytool",
            "submit",
            output,
            "--keychain-profile",
            profile,
            "--wait",
            "--output-format",
            "json",
        )
        run("xcrun", "stapler", "staple", output)
        run("xcrun", "stapler", "validate", output)


def signing_command():
    thumbprint = os.getenv("OZTON_WINDOWS_SIGN_SHA1")
    if not thumbprint:
        return []
    if not re.fullmatch("[a-fA-F0-9]{40}", thumbprint):
        raise SystemExit(
            "Expected a certificate store thumbprint in OZTON_WINDOWS_SIGN_SHA1"
        )
    return [
        "signtool.exe",
        "sign",
        "/sha1",
        thumbprint,
        "/fd",
        "SHA256",
        "/tr",
        "http://timestamp.digicert.com",
        "/td",
        "SHA256",
    ]


def sign_binaries(binaries):
    command = signing_command()
    if command:
        for path in binaries.glob("*.exe"):
            run(*command, path)
            run("signtool.exe", "verify", "/pa", path)


def installer(package, version, output, resources):
    iscc = shutil.which("ISCC.exe")
    if not iscc:
        iscc = Path(os.environ["ProgramFiles(x86)"]) / "Inno Setup 6/ISCC.exe"
    core, _, rc = version.partition("-rc.")
    # Keep the numeric Windows version ordered across RC and stable upgrades.
    file_version = f"{core}.{rc or 65535}"
    if any(int(n) > 65535 for n in file_version.split(".")) or rc == "65535":
        raise SystemExit("Windows versions require 16-bit components and RC <= 65534")
    command = signing_command()
    sign = ["/DSign", "/Sozton=" + " ".join(command) + " $f"] if command else []
    run(
        iscc,
        "/Qp",
        f"/DVersion={version}",
        f"/DFileVersion={file_version}",
        f"/DPayload={package}",
        f"/O{output.parent}",
        f"/F{output.stem}",
        *sign,
        resources / "ozton.iss",
    )
    if command:
        run("signtool.exe", "verify", "/pa", output)


def makeappx():
    if tool := shutil.which("makeappx.exe"):
        return tool
    sdk = Path(os.environ["ProgramFiles(x86)"]) / "Windows Kits/10/bin"
    candidates = list(sdk.glob("10.*/x64/makeappx.exe"))
    if not candidates:
        raise SystemExit("Install the Windows SDK with MakeAppx to build an MSIX.")
    return max(candidates, key=lambda path: tuple(map(int, path.parents[1].name.split("."))))


def msix(package, version, output, resources):
    identity = os.getenv("OZTON_MSIX_NAME") or "OztonHub.Local"
    publisher = os.getenv("OZTON_MSIX_PUBLISHER") or "CN=Ozton Hub Development"
    display_name = os.getenv("OZTON_MSIX_PUBLISHER_DISPLAY_NAME") or "GMHS Robotics"
    if not re.fullmatch(r"[A-Za-z0-9.-]{3,50}", identity):
        raise SystemExit("OZTON_MSIX_NAME must be a valid Windows package identity.")
    core, _, _ = version.partition("-rc.")
    version = f"{core}.0"
    if not 1 <= int(core.split(".")[0]) <= 65535 or any(
        int(part) > 65535 for part in core.split(".")
    ):
        raise SystemExit("MSIX requires a nonzero major version and 16-bit components.")

    # Use a copy so the Inno Setup and portable payloads stay independent of MSIX.
    layout = package.parent / "msix"
    shutil.copytree(package, layout)
    source = resources / "msix"
    shutil.copytree(source, layout / "Assets", ignore=shutil.ignore_patterns("*.xml"))
    manifest = (source / "AppxManifest.xml").read_text(encoding="utf-8").format(
        name=escape(identity),
        publisher=escape(publisher, {'"': "&quot;"}),
        display_name=escape(display_name),
        version=version,
    )
    (layout / "AppxManifest.xml").write_text(manifest, encoding="utf-8")
    run(makeappx(), "pack", "/o", "/d", layout, "/p", output)
    if command := signing_command():
        run(*command, output)
        run("signtool.exe", "verify", "/pa", output)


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
