"""Render Flatpak build inputs for a local archive or its GitHub release URL."""

import argparse
import hashlib
import json
import shutil
import xml.etree.ElementTree as ET
from datetime import date
from pathlib import Path

from package_desktop import RESOURCES
from release_version import validate_version

APP_ID = "best.eli.ozton.OztonHub"
LINUX_TARGET = "x86_64-unknown-linux-gnu"
REPOSITORY = "gmhs-robotics/ozton"
SOURCE = RESOURCES / "flatpak"


def prepare(archive, output, version, release_date, remote):
    expected = f"ozton-{version}-{LINUX_TARGET}.tar.gz"
    if archive.name != expected:
        raise ValueError(f"Expected the regular Linux release asset {expected}")
    if remote and "-rc." in version:
        raise ValueError("Flathub uses stable Ozton releases.")

    output.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((SOURCE / "manifest.json").read_text(encoding="utf-8"))
    with archive.open("rb") as file:
        digest = hashlib.file_digest(file, "sha256").hexdigest()
    asset = {"type": "archive", "sha256": digest}
    if remote:
        asset["url"] = f"https://github.com/{REPOSITORY}/releases/download/v{version}/{expected}"
        asset["x-checker-data"] = {
            "type": "json",
            "url": f"https://api.github.com/repos/{REPOSITORY}/releases/latest",
            "version-query": r'.tag_name | select(test("^v[0-9]+\\.[0-9]+\\.[0-9]+$")) | ltrimstr("v")',
            "url-query": (
                '.assets[] | select(.name == "ozton-" + $version + '
                f'"-{LINUX_TARGET}.tar.gz") | .browser_download_url'
            ),
            "timestamp-query": ".published_at",
            "release-url-template": f"https://github.com/{REPOSITORY}/releases/tag/v$version",
            "is-main-source": True,
        }
    else:
        shutil.copyfile(archive, output / expected)
        asset["path"] = expected

    desktop = f"{APP_ID}.desktop"
    metainfo = f"{APP_ID}.metainfo.xml"
    icon = f"{APP_ID}.png"
    manifest["modules"][0]["sources"] = [
        asset,
        *({"type": "file", "path": name} for name in ("ozton-launch", desktop, metainfo, icon)),
    ]
    (output / f"{APP_ID}.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    (output / desktop).write_text(
        (RESOURCES / "ozton-hub.desktop").read_text(encoding="utf-8")
        .replace("Exec=ozton ", "Exec=ozton-launch ")
        .replace("Icon=ozton-hub", f"Icon={APP_ID}"),
        encoding="utf-8",
    )
    metadata = ET.parse(SOURCE / metainfo)
    component = metadata.getroot()
    screenshot = component.find("screenshots/screenshot/image")
    screenshot.text = (
        f"https://raw.githubusercontent.com/{REPOSITORY}/v{version}/"
        ".github/scripts/packaging/flatpak/ozton-hub-screenshot.png"
    )
    releases = component.find("releases")
    release = ET.SubElement(releases, "release", {"version": version, "date": release_date.isoformat()})
    ET.SubElement(release, "url", {"type": "details"}).text = (
        f"https://github.com/{REPOSITORY}/releases/tag/v{version}"
    )
    ET.indent(metadata)
    metadata.write(output / metainfo, encoding="utf-8", xml_declaration=True)
    shutil.copyfile(SOURCE / icon, output / icon)
    for name in ("ozton-launch", "flathub.json"):
        shutil.copyfile(SOURCE / name, output / name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--release-date", type=date.fromisoformat, default=date.today())
    parser.add_argument("--remote", action="store_true")
    args = parser.parse_args()
    validate_version(args.version)
    prepare(args.archive, args.output, args.version, args.release_date, args.remote)
