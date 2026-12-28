"""Build an editable Blender scene from Hub's staged geometry and recording."""
import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).parent))
import animation
import cameras
import materials
import studio
import tuning


def read_mesh(index, description, geometry, finishes, deforming):
    count = description["vertices"]
    offset = description["offset"]
    positions = animation.coordinates(geometry, offset, count)
    offset += 12 * count
    normals = None
    if description["normals"]:
        if not deforming:
            normals = animation.coordinates(geometry, offset, count)
        offset += 12 * count
    n = description["triangles"]
    faces = np.frombuffer(geometry, '<u4', n * 4, offset).reshape((-1, 4))
    mesh = bpy.data.meshes.new(f"Part geometry {index + 1}")
    mesh.vertices.add(count)
    mesh.vertices.foreach_set("co", positions.ravel())
    mesh.loops.add(n * 3)
    mesh.loops.foreach_set("vertex_index", faces[:, :3].astype('i').ravel())
    mesh.polygons.add(n)
    mesh.polygons.foreach_set("loop_start", np.arange(0, 3 * n, 3, dtype='i'))
    slots, indices = np.unique(faces[:, 3], return_inverse=True)
    for finish in slots:
        mesh.materials.append(finishes[finish])
    mesh.polygons.foreach_set("material_index", indices.astype('i'))
    mesh.update(calc_edges=True)
    if normals is not None:
        mesh.polygons.foreach_set("use_smooth", np.ones(n, dtype=bool))
        mesh.normals_split_custom_set_from_vertices(normals)
    return mesh


def collection(scene, name):
    group = bpy.data.collections.new(name)
    scene.collection.children.link(group)
    return group


def parts(instances, meshes, group, parent=None):
    for i, instance in enumerate(instances, 1):
        label = parent.name if parent else group.name
        obj = bpy.data.objects.new(f"{label} part {i:03d}", meshes[instance["mesh"]])
        group.objects.link(obj)
        obj.parent = parent
        matrix = Matrix(instance["transform"]).transposed()
        obj.matrix_basis = animation.BASIS @ matrix @ animation.BASIS.transposed()
        yield obj


def build(folder, cache):
    if bpy.app.version < (4, 5, 0):
        raise RuntimeError("Ozton scene export requires Blender 4.5 or later")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = "Ozton recording"
    scene.unit_settings.system = "METRIC"
    data = json.loads((folder / "scene.json").read_text(encoding="utf-8"))
    render = data["render"]
    fps = render["fps"]
    scene.frame_start = 1
    scene.frame_end = 1 + math.ceil(fps * data["duration"])
    studio.configure(scene, render)
    geometry = memoryview((folder / "geometry.bin").read_bytes())
    binary = memoryview((folder / "poses.bin").read_bytes())
    tracks = data["tracks"]
    deforming = {o["parts"][0]["mesh"] for o in tracks["objects"] if o["shapes"]}
    finishes = materials.palette(data["finishes"], folder, data["wear_span"])
    meshes = [read_mesh(i, m, geometry, finishes, i in deforming) for i, m in enumerate(data["meshes"])]
    field = collection(scene, "Field")
    list(parts(data["field"], meshes, field))
    assembly = collection(scene, "Robot")
    pieces = collection(scene, "Game objects")
    robot = bpy.data.objects.new(data["robot_name"], None)
    robot.empty_display_size = 0.2
    assembly.objects.link(robot)
    motion = np.array([(m["seconds"], *m["position"], *m["rotation"]) for m in data["motion"]])
    cuts = {i for i, m in enumerate(data["motion"]) if m["discontinuity"]}
    animation.poses(robot, motion, fps, cuts)
    moving = []
    for track in tracks["objects"]:
        group = assembly if track["robot"] else pieces
        node = bpy.data.objects.new(track["name"], None)
        node.empty_display_size = 0.04
        group.objects.link(node)
        if track["robot"]:
            node.parent = robot
        rows = np.frombuffer(binary, '<f4', track["count"] * 8, track["offset"]).reshape((-1, 8))
        animation.poses(node, rows, fps)
        if not track["robot"]:
            moving.append(rows)
        for obj in parts(track["parts"], meshes, group, node):
            animation.visible(obj, track["start"], track["end"], fps)
            animation.deform(obj, track["shapes"], geometry, fps)
    animation.lcd(assembly, robot, tracks["display"], folder, fps)
    studio.lights(scene, collection(scene, "Lighting"), render, max(data["field_size"]),
                  materials.finish(data["stage"]))
    cameras.setup(scene, collection(scene, "Cameras"), data, motion, cuts, moving)
    scene.frame_set(1)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
                area.spaces.active.overlay.show_overlays = False
    bpy.ops.wm.save_as_mainfile(filepath=str(folder / "scene.blend"), compress=True)
    if render["cycles"]:
        detail = tuning.tune(scene, folder, cache)
        (folder / "cycles.txt").write_text(detail, encoding="utf-8")


if __name__ == "__main__":
    folder, cache = sys.argv[sys.argv.index("--") + 1:]
    build(Path(folder), Path(cache))
