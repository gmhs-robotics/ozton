"""Compare Cycles devices in a disposable Blender process with local preferences."""
import hashlib
import json
import math
import os
import platform
import sys
import tempfile
import time
from pathlib import Path

import bpy


def profile_path(directory, prefs, devices, workload):
    # Do not persist hardware identifiers, project paths or recording data.
    key = [
        bpy.app.version_string, str(bpy.app.build_hash), bpy.app.binary_path,
        platform.system(), platform.machine(), platform.processor(), os.cpu_count(),
        prefs.compute_device_type, sorted(d.id for d in devices if d.use or d.type == "CPU"),
        any(d.use and d.type == "CPU" for d in devices),
        [getattr(prefs, name, None) for name in ("use_hiprt", "metalrt", "use_oneapirt")],
        prefs.has_oidn_gpu_devices(), workload,
    ]
    digest = hashlib.sha256(Path(__file__).read_bytes() + json.dumps(key).encode()).hexdigest()
    return directory / (digest + ".json")


def cached(path, candidates):
    try:
        times = json.loads(path.read_text(encoding="utf-8"))
        if (isinstance(times, dict) and set(times) == set(candidates)
                and all(type(t) is float and math.isfinite(t) and t > 0 for t in times.values())):
            return times
    except (OSError, ValueError):
        pass
    return None


def store(path, times):
    temporary = None
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as output:
            temporary = Path(output.name)
            json.dump(times, output)
        temporary.replace(path)
    except OSError as error:
        print("Cannot cache Cycles benchmark:", error)
        if temporary:
            temporary.unlink(missing_ok=True)


def measure(scene, device, gpu_denoise):
    # Flush the previous device's session. Cycles can retain its sample count
    # and denoiser across renders, so warm up with the exact timed settings.
    scene.render.use_persistent_data = False
    scene.render.use_persistent_data = True
    c = scene.cycles
    c.device = device
    c.denoising_use_gpu = gpu_denoise
    c.samples = 16
    # Exclude kernel loading, BVH creation and initial denoiser setup. Keep
    # persistent data, motion blur and the preset's real material/light paths.
    first = (scene.frame_start + scene.frame_end) // 2
    timings = []
    for offset in range(3):
        scene.frame_set(min(first + offset, scene.frame_end))
        start = time.perf_counter()
        if "FINISHED" not in bpy.ops.render.render():
            raise RuntimeError("Cycles benchmark cancelled")
        if offset:
            timings.append(time.perf_counter() - start)
    return sum(timings) / len(timings)


def select(folder, directory, workload):
    prefs = bpy.context.preferences.addons["cycles"].preferences
    backend = prefs.compute_device_type
    if backend == "NONE" or not prefs.has_active_device():
        # GPU Compute falls back to CPU and remains portable if a GPU is enabled later.
        return "GPU", False, "CPU fallback (no GPU enabled)"
    devices = prefs.get_devices_for_type(backend)
    candidates = {"CPU": ("CPU", False), backend: ("GPU", False)}
    if prefs.has_oidn_gpu_devices():
        candidates[backend + " + GPU denoise"] = ("GPU", True)
    path = profile_path(directory, prefs, devices, workload)
    times = cached(path, candidates)
    source = "cached"
    if times is None:
        source = "measured"
        bpy.ops.wm.open_mainfile(filepath=str(folder / "scene.blend"), use_scripts=False)
        scene = bpy.context.scene
        r = scene.render
        # Limit work on a cache miss, preserving the chosen aspect ratio.
        r.resolution_percentage = round(100 * 640 / max(r.resolution_x, r.resolution_y))
        scene.cycles.use_adaptive_sampling = False
        times = {name: measure(scene, *config) for name, config in candidates.items()}
        store(path, times)
    best = min(times, key=times.get)
    return (*candidates[best], f"{best}, {source}")


if __name__ == "__main__":
    folder, directory, workload = sys.argv[sys.argv.index("--") + 1:]
    result = select(Path(folder), Path(directory), workload)
    (Path(folder) / "profile.json").write_text(json.dumps(result), encoding="utf-8")
