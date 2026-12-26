"""Exercise a fresh, relocatable robot project using the distributed CLI."""

import json
import os
import subprocess
import sys
from pathlib import Path


def student_workflow(cli: Path, folder: Path) -> Path:
    cli = cli.resolve()
    folder = folder.resolve()
    env = os.environ.copy()
    for name in ("OZTON_FIRMWARE_PATH", "OZTON_SIM_SDK_PATH", "CARGO_TARGET_DIR"):
        env.pop(name, None)
    env["OZTON_RUNTIME_DIR"] = str(folder / "runtime")

    def run(*args):
        data = subprocess.check_output([cli, *args], cwd=folder, env=env)
        return json.loads(data)["result"]

    original = folder / "New project"
    created = run("init", original, "Starter", "drivetrain")
    project = original.rename(folder / "Student Robot")
    loaded = run("validate", project)
    if created["warnings"] != loaded["warnings"] or not loaded["project"]["geometry_measured"]:
        raise RuntimeError("The starter did not load its drivetrain geometry consistently")
    if loaded["project"]["name"] != "Starter":
        raise RuntimeError("The template replaced the project name")
    # The first-run guide starts with driving. Don't let a firmware build
    # prepare the toolchain or create Cargo.lock on the simulator's behalf.
    result = run("sim-run", project, "Drivetrain Test", "empty", "6.2", "42")
    if not result["completed"] or result["failed_criteria"]:
        raise RuntimeError(f"Starter route did not complete: {result['stop_reason']}")

    recording = folder / result["log_path"]
    session, = run("inspect", recording)["sessions"]
    first = run("query", recording, "0", "ROBOT_POSE", "0", "0", "0", "1")["items"]
    if not first or first[0]["timestamp_us"] != 0:
        raise RuntimeError("Replay has no starting pose at zero")
    counts = session["record_counts"]
    if (session["errors"] or session["recording_loss"]
            or any(session["recording_integrity"].values())
            or not all(counts.get(kind) for kind in ("MOTOR", "ROBOT_POSE", "IMU"))
            or any(kind.startswith("SIM_") for kind in counts)):
        raise RuntimeError(f"Incomplete or source-specific recording: {counts}")

    raw = folder / "original.log"
    archive = folder / "archive.log"
    restored = folder / "restored.log"
    run("unpack", recording, raw)
    run("compact", raw, archive)
    run("unpack", archive, restored)
    data = raw.read_bytes()
    if not data.startswith(b"OZLOG\x05\xfb") or restored.read_bytes() != data:
        raise RuntimeError("OZLOG data changed during lossless storage")
    replay, = run("inspect", archive)["sessions"]
    if replay != session:
        raise RuntimeError("Replay changed after repacking")
    print(f"Drivetrain Test completed. {session['decoded_rows']} records verified.")

    staged = run("build", project, "competition")
    if staged["logging"] or staged["firmware"]["slot"] != 1:
        raise RuntimeError("Unexpected competition firmware settings")
    if staged not in run("builds", project):
        raise RuntimeError("The staged build disappeared after reopening the project")
    if run("verify-build", project, staged["id"]) != staged:
        raise RuntimeError("Staged firmware changed before upload")
    lock = project / "Cargo.lock"
    pinned = lock.read_bytes()
    logged = run("build", project, "logging")
    if not logged["logging"] or logged["id"] == staged["id"]:
        raise RuntimeError("The logging build replaced the competition build")
    if lock.read_bytes() != pinned or run("verify-build", project, staged["id"]) != staged:
        raise RuntimeError("Rebuilding changed the firmware lock or a previous artifact")
    print(f"Verified {staged['bytes']} bytes of competition firmware.")
    return project


if __name__ == "__main__":
    student_workflow(Path(sys.argv[1]), Path.cwd())
