"""Build an editable Blender scene from Hub's staged geometry and recording."""
import json
import math
import struct
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion, Vector


# Hub uses X right, Y up, -Z forward. Blender uses X right, Y forward, Z up.
BASIS = Matrix.Rotation(math.pi / 2, 4, "X")
BASIS_INVERSE = BASIS.inverted()
BASIS_ROTATION = BASIS.to_quaternion()


def material(name, color, metallic, roughness):
    finish = bpy.data.materials.new(name)
    finish.diffuse_color = color
    finish.use_nodes = True
    surface = finish.node_tree.nodes.get("Principled BSDF")
    surface.inputs["Base Color"].default_value = color
    surface.inputs["Metallic"].default_value = metallic
    surface.inputs["Roughness"].default_value = roughness
    surface.inputs["Alpha"].default_value = color[3]
    return finish


def linear(channel):
    return channel / 12.92 if channel <= 0.04045 else ((channel + 0.055) / 1.055) ** 2.4


def read_mesh(index, description, geometry, finishes):
    count = description["vertices"]
    offset = description["offset"]
    positions = [BASIS @ Vector(v) for v in struct.iter_unpack("<3f", geometry[offset:offset + 12 * count])]
    offset += 12 * count
    normals = None
    if description["normals"]:
        normals = [BASIS.to_3x3() @ Vector(v) for v in struct.iter_unpack("<3f", geometry[offset:offset + 12 * count])]
        offset += 12 * count
    faces = list(struct.iter_unpack("<4I", geometry[offset:offset + 16 * description["triangles"]]))
    mesh = bpy.data.meshes.new(f"Part geometry {index + 1}")
    mesh.from_pydata(positions, [], [face[:3] for face in faces], shade_flat=normals is None)
    slots = dict.fromkeys(face[3] for face in faces)
    for slot, finish in enumerate(slots):
        mesh.materials.append(finishes[finish])
        slots[finish] = slot
    mesh.polygons.foreach_set("material_index", [slots[face[3]] for face in faces])
    if normals is not None:
        mesh.normals_split_custom_set_from_vertices(normals)
    return mesh


def collection(scene, name):
    group = bpy.data.collections.new(name)
    scene.collection.children.link(group)
    return group


def parts(instances, meshes, group, parent=None):
    for i, instance in enumerate(instances, 1):
        obj = bpy.data.objects.new(f"{group.name} part {i:03d}", meshes[instance["mesh"]])
        group.objects.link(obj)
        obj.parent = parent
        matrix = Matrix(instance["transform"]).transposed()
        obj.matrix_basis = BASIS @ matrix @ BASIS_INVERSE


def animate(robot, motion, fps):
    frames = {}
    for sample in motion:
        # Blender stores F-curve time as float32, including fractional frames.
        frame, = struct.unpack("<f", struct.pack("<f", 1 + sample["seconds"] * fps))
        x, y, z, w = sample["rotation"]
        rotation = BASIS_ROTATION @ Quaternion((w, x, y, z)) @ BASIS_ROTATION.inverted()
        cut = sample["discontinuity"] or frames.get(frame, (None, False))[1]
        frames[frame] = ((*(BASIS @ Vector(sample["position"])), *rotation), cut)

    times = list(frames)
    poses = list(frames.values())
    action = bpy.data.actions.new("Recorded robot motion")
    slot = action.slots.new("OBJECT", robot.name)
    strip = action.layers.new("Recording").strips.new(type="KEYFRAME")
    bag = strip.channelbag(slot, ensure=True)
    animation = robot.animation_data_create()
    animation.action = action
    animation.action_slot = slot
    robot.rotation_mode = "QUATERNION"
    for offset, path, count in [(0, "location", 3), (3, "rotation_quaternion", 4)]:
        for channel in range(count):
            curve = bag.fcurves.new(path, index=channel)
            curve.keyframe_points.add(len(times))
            coordinates = [v for frame, (pose, _) in frames.items() for v in (frame, pose[offset + channel])]
            curve.keyframe_points.foreach_set("co", coordinates)
            for i, point in enumerate(curve.keyframe_points):
                point.interpolation = "CONSTANT" if i + 1 < len(poses) and poses[i + 1][1] else "LINEAR"
            curve.update()


def camera_for(scene, group, robot, settings):
    lens = bpy.data.cameras.new("Recording camera")
    lens.sensor_fit = "VERTICAL"
    if settings["orthographic"]:
        lens.type = "ORTHO"
        lens.ortho_scale = settings["fovy"]
    else:
        lens.lens = lens.sensor_height / (2 * math.tan(settings["fovy"] / 2))
    lens.shift_x, lens.shift_y = settings["shift"]
    camera = bpy.data.objects.new(lens.name, lens)
    group.objects.link(camera)
    eye = BASIS @ Vector(settings["eye"])
    target = BASIS @ Vector(settings["target"])
    up = BASIS @ Vector(settings["up"])
    back = (eye - target).normalized()
    right = up.cross(back).normalized()
    camera.rotation_euler = Matrix((right, back.cross(right), back)).transposed().to_euler()
    camera.location = eye
    if settings["follow"]:
        camera.location -= target
        follow = camera.constraints.new("COPY_LOCATION")
        follow.name = "Follow robot position"
        follow.target = robot
        follow.use_offset = True
    scene.camera = camera


def studio(scene, group):
    world = bpy.data.worlds.new("Studio environment")
    world.use_nodes = True
    background = world.node_tree.nodes.get("Background")
    background.inputs["Color"].default_value = (0.34, 0.41, 0.53, 1)
    background.inputs["Strength"].default_value = 0.28
    scene.world = world

    mesh = bpy.data.meshes.new("Studio floor")
    mesh.from_pydata([(-100, -100, -0.075), (100, -100, -0.075),
                     (100, 100, -0.075), (-100, 100, -0.075)], [], [(0, 1, 2, 3)])
    floor = bpy.data.objects.new(mesh.name, mesh)
    mesh.materials.append(material("Charcoal studio floor", (0.048, 0.055, 0.069, 1), 0, 0.63))
    group.objects.link(floor)

    for name, location, power, size, color in [
        ("Key softbox", (2.5, -3, 5), 1150, 4.5, (1, 0.87, 0.73)),
        ("Fill softbox", (-4, -0.5, 3.5), 800, 4, (0.72, 0.85, 1)),
        ("Rim softbox", (1, 4, 4.5), 1600, 3, (0.78, 0.87, 1)),
    ]:
        light = bpy.data.lights.new(name, "AREA")
        light.energy, light.size, light.color = power, size, color
        obj = bpy.data.objects.new(name, light)
        group.objects.link(obj)
        obj.location = location
        obj.rotation_euler = (-obj.location).to_track_quat("-Z", "Y").to_euler()


def build(folder):
    if bpy.app.version < (4, 5, 0):
        raise RuntimeError("Ozton scene export requires Blender 4.5 or later")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = "Ozton recording"
    scene.unit_settings.system = "METRIC"
    data = json.loads((folder / "scene.json").read_text(encoding="utf-8"))
    geometry = memoryview((folder / "geometry.bin").read_bytes())
    finishes = [
        material(f"Field and CAD finish {i + 1:03d}", (linear(r), linear(g), linear(b), alpha), metal, rough)
        for i, (r, g, b, alpha, metal, rough) in enumerate(data["finishes"])
    ]
    meshes = [read_mesh(i, mesh, geometry, finishes) for i, mesh in enumerate(data["meshes"])]
    if data["field"]:
        parts(data["field"], meshes, collection(scene, "Field"))
    assembly = collection(scene, "Robot")
    robot = bpy.data.objects.new(data["robot_name"], None)
    assembly.objects.link(robot)
    parts(data["robot"], meshes, assembly, robot)

    render = data["render"]
    fps = render["fps"]
    animate(robot, data["motion"], fps)
    scene.render.engine = "CYCLES" if render["cycles"] else "BLENDER_EEVEE"
    if render["cycles"]:
        scene.cycles.samples = 128
        scene.cycles.use_denoising = True
    scene.view_settings.view_transform = "AgX"
    scene.render.resolution_x = render["width"]
    scene.render.resolution_y = render["height"]
    scene.render.resolution_percentage = 100
    scene.render.fps = fps
    scene.frame_start = 1
    scene.frame_end = 1 + math.ceil(fps * data["duration"])
    scene.frame_set(1)
    group = collection(scene, "Cameras and lighting")
    camera_for(scene, group, robot, data["camera"])
    studio(scene, group)

    # Open with the render framing and a clean, editable viewport.
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.region_3d.view_perspective = "CAMERA"
                area.spaces.active.overlay.show_overlays = False
    bpy.ops.wm.save_as_mainfile(filepath=str(folder / "scene.blend"), compress=True)


if __name__ == "__main__":
    build(Path(sys.argv[sys.argv.index("--") + 1]))
