"""Require the complete distribution and generate its checksum manifest."""

import argparse
import hashlib
import tarfile
from pathlib import Path
from zipfile import ZipFile

# Portable and native downloads for each supported desktop target.
DESKTOP = {
    "x86_64-unknown-linux-gnu": (".tar.gz", ".deb"),
    "aarch64-apple-darwin": (".tar.gz", ".dmg"),
    "x86_64-apple-darwin": (".tar.gz", ".dmg"),
    "x86_64-pc-windows-msvc": (".zip", "-setup.exe"),
}


def expected_assets(version):
    prefix = f"ozton-{version}-"
    return {
        prefix + target + suffix
        for target, suffixes in DESKTOP.items()
        for suffix in suffixes
    } | {
        prefix + "docs.tar.gz",
        prefix + "v5-example.tar.gz",
        prefix + "x86_64-pc-windows-msvc.msix",
        prefix + "x86_64-linux.flatpak",
    }


def shared_files(archive):
    """Read portable SDK and theme contents without extracting or running binaries."""
    root = archive.name.removesuffix(".tar.gz")
    files = {}
    with tarfile.open(archive, "r|gz") as package:
        for member in package:
            reject_demo(archive, member.name)
            if member.isdir() or not member.name.startswith(f"{root}/share/ozton-hub/"):
                continue
            name = member.name.removeprefix(f"{root}/share/ozton-hub/")
            if not member.isfile() or name in files:
                raise SystemExit(f"Invalid entry in {archive.name}: {name}")
            with package.extractfile(member) as source:
                files[name] = hashlib.file_digest(source, "sha256").digest()
    if not {"themes/ozton.toml", "sdk/Cargo.toml"} <= files.keys():
        raise SystemExit(f"Missing theme or project SDK in {archive.name}")
    return files


def reject_demo(archive, member_name):
    if Path(member_name).name in {"ozton-drive-demo", "ozton-drive-demo.exe"}:
        raise SystemExit(f"Demo binary in regular release archive: {archive.name}")


def verify_windows_payload(directory, version):
    archive = directory / f"ozton-{version}-x86_64-pc-windows-msvc.zip"
    with ZipFile(archive) as package:
        for name in package.namelist():
            reject_demo(archive, name)


def verify_macos_payloads(directory, version):
    linux = shared_files(directory / f"ozton-{version}-x86_64-unknown-linux-gnu.tar.gz")
    for target in DESKTOP:
        if target.endswith("-apple-darwin"):
            mac = shared_files(directory / f"ozton-{version}-{target}.tar.gz")
            if mac != linux:
                changed = sorted(k for k in mac.keys() | linux.keys() if mac.get(k) != linux.get(k))
                raise SystemExit(f"{target} differs from the Linux package: {changed}")


def checksums(directory, version):
    expected = expected_assets(version)
    manifest = directory / "SHA256SUMS"
    # A job retry may also download its previous checksum manifest.
    if manifest.is_symlink():
        raise SystemExit("Unexpected checksum symlink")
    actual = {path.name for path in directory.iterdir() if path != manifest}
    if actual != expected:
        raise SystemExit(f"Missing {expected - actual}, unexpected {actual - expected}")

    lines = []
    for name in sorted(expected):
        path = directory / name
        if not path.is_file() or path.is_symlink() or path.stat().st_size == 0:
            raise SystemExit(f"Invalid release file: {name}")
        with path.open("rb") as asset:
            digest = hashlib.file_digest(asset, "sha256").hexdigest()
        lines.append(f"{digest}  {name}\n")

    manifest.write_bytes("".join(lines).encode())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    verify_macos_payloads(args.directory, args.version)
    verify_windows_payload(args.directory, args.version)
    checksums(args.directory, args.version)
