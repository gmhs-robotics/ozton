"""Create and sign a drag-to-Applications image, optionally mounting it for a smoke test."""

import os
import plistlib
import shutil
import subprocess


def run(*args):
    subprocess.run(args, check=True)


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


def disk_image(package, version, output, icon, smoke):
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
        "CFBundleExecutable": "ozton-hub",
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
    for executable in ("ozton-cli", "ozton-hub"):
        run("lipo", binaries / executable, "-verify_arch", arch)
    run(*sign, binaries / "ozton-cli")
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

    if smoke is None:
        return

    mount = work / "mounted"
    run("hdiutil", "attach", "-nobrowse", "-readonly", "-mountpoint", mount, output)
    try:
        installed = mount / app.name
        run("codesign", "--verify", "--deep", "--strict", installed)
        smoke(installed / "Contents/MacOS", version)
    finally:
        run("hdiutil", "detach", mount)
