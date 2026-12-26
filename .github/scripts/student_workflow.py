"""Exercise a fresh, relocatable robot project using the distributed CLI."""

import json
import os
import subprocess
from pathlib import Path


def student_workflow(cli: Path, folder: Path):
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
    run("build", project, "competition")
    result = run("sim-run", project, "Drivetrain Test", "empty", "6.2", "42")
    if not result["completed"] or result["failed_criteria"]:
        raise RuntimeError(f"Starter route did not complete: {result['stop_reason']}")

    recording = folder / result["log_path"]
    session, = run("inspect", recording)["sessions"]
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
