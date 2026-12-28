"""Editable, aspect-aware broadcast cameras and native timeline cuts."""
import math

import bpy
import numpy as np
from mathutils import Vector, Matrix

from animation import action, curve, BASIS


def camera(group, name, eye, target, up=(0, 0, 1)):
    lens = bpy.data.cameras.new(name)
    lens.sensor_fit = "VERTICAL"
    lens.clip_start, lens.clip_end = 0.01, 150
    lens.display_size = 0.12
    obj = bpy.data.objects.new(name, lens)
    group.objects.link(obj)
    obj.location = eye
    back = (Vector(eye) - Vector(target)).normalized()
    right = Vector(up).cross(back).normalized()
    obj.rotation_euler = Matrix((right, back.cross(right), back)).transposed().to_euler()
    return obj


def fixed(group, dimensions, aspect, settings):
    width, length = dimensions
    top = camera(group, "Top down", (0, 0, 6), (0, 0, 0), (0, 1, 0))
    top.data.type = "ORTHO"
    top.data.ortho_scale = 1.12 * max(length, width / aspect)
    overview = camera(group, "Whole field", (3, -5, 5), (0, 0, 0))
    overview.data.lens = 48
    # Fit all eight corners of the playing envelope in camera space.
    axes = overview.rotation_euler.to_matrix().transposed()
    tan_y = overview.data.sensor_height / (2 * overview.data.lens)
    corners = [axes @ Vector((x * width, y * length, z)) for x in (-.53, .53)
               for y in (-.53, .53) for z in (-.2, .55)]
    distance = max(v.z + max(abs(v.x) / aspect, abs(v.y)) / tan_y for v in corners)
    overview.location = overview.location.normalized() * (1.04 * distance) + Vector((0, 0, .15))
    view = camera(group, "Hub viewport", *[BASIS @ Vector(settings[k]) for k in ("eye", "target", "up")])
    if settings["orthographic"]:
        view.data.type = "ORTHO"
        view.data.ortho_scale = settings["fovy"]
    else:
        view.data.lens = view.data.sensor_height / (2 * math.tan(settings["fovy"] / 2))
    view.data.shift_x, view.data.shift_y = settings["shift"]
    return {"Overview": overview, "Top": top, "Viewport": view}


def sample(rows, times):
    return np.column_stack([np.interp(times, rows[:, 0], rows[:, i]) for i in (1, 3, 2)]) * [1, -1, 1]


def follow_path(rows, times, cuts, fps):
    path = np.empty((len(times), 3))
    edges = sorted({0, *cuts, len(rows)})
    radius = round(fps * .32)
    kernel = np.exp(-.5 * (np.arange(-radius, radius + 1) / (.12 * fps))**2)
    kernel /= kernel.sum()
    boundaries = set()
    for i, (a, b) in enumerate(zip(edges, edges[1:])):
        start = np.searchsorted(times, rows[a, 0]) if i else 0
        end = np.searchsorted(times, rows[b, 0]) if b < len(rows) else len(times)
        if start >= end:
            continue
        boundaries.add(start)
        raw = sample(rows[a:b], times[start:end])
        # Symmetric smoothing has no follow lag. Ease into turns without
        # ever filtering across a registration change or a session cut.
        padded = np.pad(raw, ((radius, radius), (0, 0)), mode='edge')
        for axis in range(3):
            path[start:end, axis] = np.convolve(padded[:, axis], kernel, mode="valid")
    path[:, 2] += .21
    return path, boundaries


def plays(times, path, events, objects):
    focus = path.copy()
    weights = np.zeros(len(times))
    for t in events:
        center = path[min(len(path) - 1, np.searchsorted(times, t))]
        best = 0
        point = center
        for rows in objects:
            if t < rows[0, 0] or t > rows[-1, 0] + .001:
                continue
            before, at = sample(rows, [t - .65, t])
            score = np.linalg.norm(at - before) / (.25 + np.linalg.norm(center - at))
            if score > best:
                point, best = at, score
        # Favour the contact area, retaining the robot in the shot.
        delta = point - center
        point = center + delta * min(1, .65 / max(.001, np.linalg.norm(delta)))
        u = np.clip((2.3 - abs(times - t)) / .85, 0, 1)
        w = u * u * (3 - 2 * u)
        focus += (point - path) * (.52 * np.maximum(w - weights, 0))[:, None]
        weights = np.maximum(w, weights)
    return focus


def tracking(group, name, path, offset, frames, boundaries, settings, aspect):
    back = Vector(offset).normalized()
    lens = 48
    height = settings["framing"] * max(1.05, 1.22 / aspect)
    distance = height * lens / 24
    cam = camera(group, name, back * distance, (0, 0, 0))
    cam.data.lens = lens
    cam.data.dof.use_dof = settings["focus"]
    cam.data.dof.focus_distance = distance
    cam.data.dof.aperture_fstop = 5.6
    bag = action(cam)
    for axis in range(3):
        curve(bag, "location", axis, frames, path[:, axis] + cam.location[axis], boundaries)
    return cam


def setup(scene, group, data, motion, cuts, moving):
    settings = data["camera"]
    aspect = scene.render.resolution_x / scene.render.resolution_y
    fps = scene.render.fps
    frames = np.arange(1, scene.frame_end + 1)
    times = (frames - 1) / fps
    cams = fixed(group, data["field_size"], aspect, settings)
    path, boundaries = follow_path(motion, times, cuts, fps)
    events = data["tracks"]["scores"]
    focus = plays(times, path, events, moving)
    cams["Follow"] = tracking(group, "Robot follow", path, (1, -1.6, 1.25), frames, boundaries, settings, aspect)
    cams["Scoring"] = tracking(group, "Scoring", focus, (-1, -1.4, 1.85), frames, boundaries, settings, aspect)
    mode = settings["mode"]
    if mode != "Director":
        scene.camera = cams[mode]
        return
    scene.camera = cams["Overview"]
    # Give plays priority, including a lead-in before the score arrives.
    # Remove brief inserts between adjacent plays.
    shots = np.where(times % 12 < 2.5, "Overview", "Follow")
    for t in events:
        shots[(times >= t - 1.4) & (times <= t + 1.8)] = "Scoring"
    starts = np.flatnonzero(np.r_[True, shots[1:] != shots[:-1]])
    previous = None
    for i, end in zip(starts, [*starts[1:], len(shots)]):
        if previous and (shots[i] == previous or end - i < fps and shots[i] != "Scoring"):
            continue
        previous = shots[i]
        cam = cams[previous]
        marker = scene.timeline_markers.new(cam.name, frame=int(frames[i]))
        marker.camera = cam
