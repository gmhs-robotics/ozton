"""Apply the local Cycles recommendation without rendering in the exporter."""
import json
import subprocess

import bpy


def tune(scene, folder, cache):
    # Keep the original file intact if render-device discovery crashes or a
    # cold driver/kernel build would hold up the export for too long.
    r = scene.render
    triangles = sum(len(mesh.polygons) for mesh in bpy.data.meshes)
    workload = [r.resolution_x, r.resolution_y, scene.cycles.samples,
                r.use_motion_blur, triangles.bit_length(), scene.world.name]
    try:
        subprocess.run([
            bpy.app.binary_path, "--background", "-noaudio", "--disable-autoexec",
            "--python-exit-code", "1", "--python", str(folder / "benchmark.py"),
            "--", str(folder), str(cache), json.dumps(workload),
        ], check=True, timeout=45)
        device, gpu_denoise, detail = json.loads(
            (folder / "profile.json").read_text(encoding="utf-8"))
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print("Cycles benchmark unavailable:", error)
        return "benchmark unavailable, using defaults"

    c = scene.cycles
    if (c.device, c.denoising_use_gpu) != (device, gpu_denoise):
        c.device, c.denoising_use_gpu = device, gpu_denoise
        bpy.ops.wm.save_as_mainfile(filepath=str(folder / "scene.blend"), compress=True)
    return detail
