"""Build Linux packages that can run without the build machine's environment."""

import os
import re
import shutil
import subprocess


def check_linux_binaries(binaries, control):
    metadata = control.read_text(encoding="utf-8")
    baseline = re.search(r"libc6 \(>= ([0-9.]+)\)", metadata)
    if not baseline:
        raise SystemExit("Missing minimum glibc version in the Debian control file")
    maximum = tuple(map(int, baseline[1].split(".")))
    for name in ("ozton-hub", "ozton-cli"):
        binary = binaries / name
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
            problems.append(f"requires glibc {found}, package declares {baseline[1]}")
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


def debian(package, version, output, resources, icon, smoke):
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
    subprocess.run(
        ["dpkg-deb", "--root-owner-group", "--build", root, output], check=True
    )
    subprocess.run(["dpkg-deb", "--extract", output, work / "installed"], check=True)
    smoke(work / "installed/usr/bin", version)
