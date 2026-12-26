"""Build an upgradable per-user Windows installer with Inno Setup."""

import os
import re
import shutil
import subprocess
from pathlib import Path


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
            subprocess.run([*command, path], check=True)
            subprocess.run(["signtool.exe", "verify", "/pa", path], check=True)


def installer(package, version, output, resources, test_install, smoke):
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
    subprocess.run(
        [
            iscc,
            "/Qp",
            f"/DVersion={version}",
            f"/DFileVersion={file_version}",
            f"/DPayload={package}",
            f"/O{output.parent}",
            f"/F{output.stem}",
            *sign,
            resources / "ozton.iss",
        ],
        check=True,
    )
    if command:
        subprocess.run(["signtool.exe", "verify", "/pa", output], check=True)

    # This also modifies the current user's Start menu and uninstall registry.
    if test_install:
        destination = package.parent / "Ozton Hub"
        quiet = ["/VERYSILENT", "/SUPPRESSMSGBOXES", "/NORESTART", "/SP-"]
        subprocess.run([output, *quiet, f"/DIR={destination}"], check=True)
        try:
            smoke(destination / "bin", version)
            if not (destination / "ozton.ico").is_file():
                raise SystemExit("Missing Start menu icon")
        finally:
            subprocess.run([destination / "unins000.exe", *quiet], check=True)
        if (destination / "bin/ozton-hub.exe").exists():
            raise SystemExit("Uninstall left the Hub executable behind")
