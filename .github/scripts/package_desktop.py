"""Stage a desktop build, smoke-test its CLI, and write a release archive."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("target")
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    name = f"ozton-{args.version}-{args.target}"
    extension = ".exe" if sys.platform == "win32" else ""
    archive_format = "zip" if extension else "gztar"

    args.output_dir.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as staging_dir:
        package = Path(staging_dir) / name
        binaries = package / "bin"
        binaries.mkdir(parents=True)
        for executable in ("ozton-hub", "ozton-cli"):
            filename = f"{executable}{extension}"
            shutil.copy2(args.build_dir / filename, binaries / filename)
        for filename in ("LICENSE-APACHE.md", "LICENSE-MIT.md"):
            shutil.copy2(root / filename, package)
        shutil.copy2(root / "docs/releases.md", package / "README.md")
        shutil.copytree(
            root / "hub/ozton-hub/themes", package / "share/ozton-hub/themes"
        )

        cli = binaries / f"ozton-cli{extension}"
        reported = subprocess.check_output([cli, "--version"], cwd=package, text=True)
        if reported.strip() != f"ozton-cli {args.version}":
            raise SystemExit(f"Unexpected CLI version: {reported.strip()}")
        capabilities = subprocess.check_output([cli, "capabilities"], cwd=package)
        if not isinstance(json.loads(capabilities), dict):
            raise SystemExit("Unexpected CLI capabilities response")

        print(shutil.make_archive(
            str(args.output_dir.resolve() / name),
            archive_format,
            root_dir=staging_dir,
            base_dir=name,
        ))


if __name__ == "__main__":
    main()
