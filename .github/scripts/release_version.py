"""Read the distribution version and validate an optional GitHub release tag."""

import argparse
from pathlib import Path
import re
import tomllib


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag")
    args = parser.parse_args()
    manifest = Path(__file__).resolve().parents[2] / "hub/Cargo.toml"
    with manifest.open("rb") as file:
        version = tomllib.load(file)["workspace"]["package"]["version"]

    number = r"(?:0|[1-9][0-9]*)"
    if not re.fullmatch(rf"{number}\.{number}\.{number}(?:-rc\.[1-9][0-9]*)?", version):
        parser.error("workspace version must be X.Y.Z or X.Y.Z-rc.N (N >= 1)")
    if args.tag is not None and args.tag != f"v{version}":
        parser.error(f"tag {args.tag!r} does not match workspace version v{version}")
    print(version)


if __name__ == "__main__":
    main()
