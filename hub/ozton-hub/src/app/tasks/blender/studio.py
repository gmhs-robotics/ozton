"""Field-scale studio rig and animation delivery settings."""
import bpy


def configure(scene, settings):
    r = scene.render
    r.engine = "CYCLES"
    r.resolution_x, r.resolution_y = 1920, 1080
    r.resolution_percentage = 100
    r.fps, r.fps_base = settings["fps"], 1
    r.use_motion_blur = True
    # Short shutter keeps fast wheels and links legible.
    r.motion_blur_shutter = 0.25
    scene.view_settings.view_transform = "Khronos PBR Neutral"
    r.use_persistent_data = True
    configure_cycles(scene.cycles)
    configure_output(r, settings["movie"])


def configure_cycles(c):
    # Export runs with factory preferences. Use the rendering machine's
    # configured devices without baking a specific backend into the file.
    c.device = "GPU"
    c.samples = 192
    c.use_adaptive_sampling = True
    c.adaptive_min_samples = 16
    c.adaptive_threshold = 0.020
    c.use_denoising = True
    c.denoiser = "OPENIMAGEDENOISE"
    # Enable GPU denoising only when the local OIDN benchmark favors it.
    c.denoising_use_gpu = False
    c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    # Fast prefiltering leaves grain in the transparent shields and cups.
    c.denoising_prefilter = "ACCURATE"
    c.denoising_quality = "BALANCED"
    c.preview_samples = 32
    c.use_preview_denoising = True
    # Nested clear cups and the field wall can put several shells in one ray.
    c.max_bounces, c.transmission_bounces, c.transparent_max_bounces = 14, 12, 16
    c.diffuse_bounces, c.glossy_bounces = 3, 5
    c.caustics_reflective = c.caustics_refractive = False
    c.sample_clamp_indirect = 6


def configure_output(r, movie):
    image = r.image_settings
    if hasattr(image, "media_type"):
        image.media_type = "VIDEO"
    image.file_format = "FFMPEG"
    image.color_mode = "RGB"
    r.ffmpeg.format = "MPEG4"
    r.ffmpeg.codec = "H264"
    r.ffmpeg.constant_rate_factor = "HIGH"
    # Giving Blender the extension prevents a frame-range suffix.
    r.filepath = "//" + movie


def lights(scene, group, settings, span, stage):
    rig = settings["rig"]
    world = bpy.data.worlds.new(settings["lighting"])
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (*rig["ambient"], 1)
    bg.inputs["Strength"].default_value = 1
    if settings["lighting"] == "Violet":
        horizon(world.node_tree, bg, rig)
    scene.world = world
    mesh = bpy.data.meshes.new("Stage")
    mesh.from_pydata([(-100, -100, -0.075), (100, -100, -0.075),
                      (100, 100, -0.075), (-100, 100, -0.075)], [], [(0, 1, 2, 3)])
    floor = bpy.data.objects.new(mesh.name, mesh)
    mesh.materials.append(stage)
    group.objects.link(floor)
    scale = span / 3.66
    for panel in rig["panels"]:
        lamp = bpy.data.lights.new(panel["name"], "AREA")
        lamp.shape = "RECTANGLE"
        lamp.energy, lamp.color = panel["watts"] * scale**2, panel["color"]
        lamp.size, lamp.size_y = [v * scale for v in panel["size"]]
        obj = bpy.data.objects.new(lamp.name, lamp)
        group.objects.link(obj)
        x, y, z = panel["position"]
        obj.location = (x * scale, -z * scale, y * scale)
        obj.rotation_euler = (-obj.location).to_track_quat("-Z", "Y").to_euler()


def horizon(tree, background, rig):
    """Low strip lighting reflected against the wall in the portrait rig."""
    coords = tree.nodes.new("ShaderNodeTexCoord")
    split = tree.nodes.new("ShaderNodeSeparateXYZ")
    height = tree.nodes.new("ShaderNodeMath")
    height.operation = "ABSOLUTE"
    ramp = tree.nodes.new("ShaderNodeValToRGB")
    for i, node in enumerate((coords, split, height, ramp)):
        node.location = (-1210 + 245 * i, 240)
    ramp.label = "Wall wash"
    low, high = ramp.color_ramp.elements
    low.color = (*[c * 0.66 for c in rig["panels"][0]["color"]], 1)
    high.color = (*rig["ambient"], 1)
    high.position = 0.31
    ramp.color_ramp.interpolation = "EASE"
    tree.links.new(coords.outputs["Generated"], split.inputs[0])
    tree.links.new(split.outputs["Z"], height.inputs[0])
    tree.links.new(height.outputs[0], ramp.inputs[0])
    tree.links.new(ramp.outputs[0], background.inputs["Color"])
