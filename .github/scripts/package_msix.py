"""Build a full-trust Windows MSIX from the staged desktop payload."""

import os
import re
import shutil
import subprocess
from pathlib import Path
from xml.sax.saxutils import escape

from package_windows import signing_command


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
    subprocess.run([makeappx(), "pack", "/o", "/d", layout, "/p", output], check=True)
    if command := signing_command():
        subprocess.run([*command, output], check=True)
        subprocess.run(["signtool.exe", "verify", "/pa", output], check=True)
