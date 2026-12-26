"""Read the distribution version and validate the lockfile and optional release tag."""

import argparse
import re
import tomllib
from pathlib import Path


def validate_version(version, tag=None):
    number = r"(?:0|[1-9][0-9]*)"
    if not re.fullmatch(rf"{number}\.{number}\.{number}(?:-rc\.[1-9][0-9]*)?", version):
        raise ValueError("workspace version must be X.Y.Z or X.Y.Z-rc.N (N >= 1)")
    if tag is not None and tag != f"v{version}":
        raise ValueError(f"tag {tag!r} does not match workspace version v{version}")


def release_version(root, tag=None):
    with (root / "Cargo.toml").open("rb") as file:
        version = tomllib.load(file)["workspace"]["package"]["version"]
    validate_version(version, tag)
    with (root / "Cargo.lock").open("rb") as file:
        packages = tomllib.load(file)["package"]
    for name in ("ozton-hub", "ozton-cli"):
        locked = [
            p["version"] for p in packages if p["name"] == name and "source" not in p
        ]
        if locked != [version]:
            raise ValueError(
                f"Cargo.lock must contain {name} {version}, found {locked}"
            )
    return version


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag")
    args = parser.parse_args()
    try:
        print(release_version(Path(__file__).resolve().parents[2], args.tag))
    except ValueError as error:
        parser.error(str(error))
