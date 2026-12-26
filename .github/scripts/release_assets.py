"""Require the complete distribution and generate its checksum manifest."""

import argparse
import hashlib
from pathlib import Path

# Portable and native downloads, both built and exercised on the target OS.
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
    } | {prefix + "docs.tar.gz", prefix + "v5-example.tar.gz"}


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
    checksums(args.directory, args.version)
