"""Editable actions, shape keys and packed LCD tiles. No playback scripts."""
import bpy
import numpy as np
from mathutils import Matrix

# Hub uses X right, Y up, -Z forward. Blender uses X right, Y forward, Z up.
BASIS = Matrix(((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def coordinates(data, offset, count):
    src = np.frombuffer(data, '<f4', 3 * count, offset).reshape((-1, 3))
    xyz = src[:, [0, 2, 1]].copy()
    xyz[:, 1] *= -1
    return xyz


def action(owner):
    anim = owner.animation_data_create()
    anim.action = clip = bpy.data.actions.new(owner.name + " motion")
    anim.action_slot = clip.slots.new(owner.id_type, owner.name)
    strip = clip.layers.new("Recording").strips.new(type="KEYFRAME")
    return strip.channelbag(anim.action_slot, ensure=True)


def curve(bag, path, index, times, values, cuts=(), stepped=False):
    channel = bag.fcurves.new(path, index=index)
    points = channel.keyframe_points
    points.add(len(times))
    points.foreach_set("co", np.column_stack((times, values)).astype('f').ravel())
    for i, point in enumerate(points):
        point.interpolation = "CONSTANT" if stepped or i + 1 in cuts else "LINEAR"
    channel.update()


def poses(obj, rows, fps, cuts=()):
    # Convert position and quaternion axes together. Rust already unwraps
    # antipodal quaternion pairs. Preserve the last key at float32 ties.
    times = (1 + rows[:, 0] * fps).astype('f')
    values = rows[:, [1, 3, 2, 7, 4, 6, 5]].copy()
    values[:, [1, 5]] *= -1
    if len(times) > 1 and (np.diff(times) <= 0).any():
        boundaries = set(times[list(cuts)])
        keep = np.r_[np.diff(times) > 0, True]
        times, values = times[keep], values[keep]
        cuts = {i for i, t in enumerate(times) if t in boundaries}
    obj.rotation_mode = "QUATERNION"
    obj.location = values[0, :3]
    obj.rotation_quaternion = values[0, 3:]
    if len(times) < 2 or np.all(values == values[0]):
        return
    bag = action(obj)
    for i, column in enumerate(values.T):
        if np.all(column == column[0]):
            continue
        curve(bag, "location" if i < 3 else "rotation_quaternion",
              i if i < 3 else i - 3, times, column, cuts)


def visible(obj, start, end, fps):
    if start <= 0 and end is None:
        return
    keys = [(1, start > 0)]
    if start > 0:
        keys.append((1 + start * fps, False))
    if end is not None:
        keys.append((1 + end * fps, True))
    bag = action(obj)
    for path in ("hide_render", "hide_viewport"):
        curve(bag, path, 0, *zip(*keys), stepped=True)


def deform(obj, shapes, geometry, fps):
    if len(shapes) < 2:
        return
    # Absolute shape keys need a single evaluation curve for the entire run.
    times, frames = [], []
    for i, (seconds, offset) in enumerate(shapes):
        key = obj.shape_key_add(name=f"Pose {i}", from_mix=False)
        if i == 0:
            obj.data.shape_keys.use_relative = False
        else:
            xyz = coordinates(geometry, offset, len(obj.data.vertices))
            key.data.foreach_set("co", xyz.ravel())
        key.interpolation = 'KEY_LINEAR'
        times.append(1 + seconds * fps)
        frames.append(key.frame)
    curve(action(obj.data.shape_keys), "eval_time", 0, times, frames)


def lcd(group, robot, data, folder, fps):
    if not data["images"]:
        return
    anchor = bpy.data.objects.new("Brain display", None)
    group.objects.link(anchor)
    anchor.parent = robot
    anchor.empty_display_size = 0.02
    rows = []
    for t, columns in data["transforms"]:
        location, rotation, scale = (BASIS @ Matrix(columns).transposed()).decompose()
        # poses() consumes Hub coordinates.
        q = (rotation.x, rotation.z, -rotation.y, rotation.w)
        if rows and np.dot(q, rows[-1][4:]) < 0:
            q = tuple(-x for x in q)
        rows.append((t, location.x, location.z, -location.y, *q))
    poses(anchor, np.array(rows), fps)
    anchor.scale = scale

    images = data["images"]
    for index in sorted({i for _, i, _ in images}):
        tiles = [(t, n) for t, i, n in images if i == index]
        end = dict(data["ends"]).get(index, next((t for t, i, _ in images if i > index), None))
        image = bpy.data.images.load(str(folder / f"lcd-{index}.png"))
        image.pack()
        image.filepath = "//" + image.name
        mesh = bpy.data.meshes.new("LCD")
        mesh.from_pydata([(-.5, -.5, 0), (.5, -.5, 0), (.5, .5, 0), (-.5, .5, 0)], [], [(0, 1, 2, 3)])
        uv = mesh.uv_layers.new()
        for loop, coord in zip(uv.data, [(0, 0), (1, 0), (1, 1), (0, 1)]):
            loop.uv = (coord[0] / 8, coord[1] / 8)
        panel = bpy.data.objects.new("Brain LCD", mesh)
        group.objects.link(panel)
        panel.parent = anchor
        visible(panel, tiles[0][0], end, fps)
        mat = bpy.data.materials.new("LCD emission")
        mat.use_nodes = True
        mesh.materials.append(mat)
        tree = mat.node_tree
        tree.nodes.clear()
        shift = tree.nodes.new("ShaderNodeVectorMath")
        shift.operation = "ADD"
        texture = tree.nodes.new("ShaderNodeTexImage")
        texture.image = image
        emission = tree.nodes.new("ShaderNodeEmission")
        output = tree.nodes.new("ShaderNodeOutputMaterial")
        uv_node = tree.nodes.new("ShaderNodeTexCoord")
        for i, node in enumerate([uv_node, shift, texture, emission, output]):
            node.location.x = (i - 3) * 340
        tree.links.new(uv_node.outputs["UV"], shift.inputs[0])
        tree.links.new(shift.outputs[0], texture.inputs[0])
        tree.links.new(texture.outputs[0], emission.inputs[0])
        tree.links.new(emission.outputs[0], output.inputs[0])
        bag = action(tree)
        path = shift.inputs[1].path_from_id("default_value")
        times = [1 + t * fps for t, _ in tiles]
        curve(bag, path, 0, times, [(n % 8) / 8 for _, n in tiles], stepped=True)
        curve(bag, path, 1, times, [(7 - n // 8) / 8 for _, n in tiles], stepped=True)
