"""Field-scale studio rig and animation delivery settings."""
import bpy


def configure(scene, settings):
    r = scene.render
    r.engine = "CYCLES" if settings["cycles"] else "BLENDER_EEVEE"
    r.resolution_x, r.resolution_y = settings["width"], settings["height"]
    r.resolution_percentage = 100
    r.fps, r.fps_base = settings["fps"], 1
    r.use_motion_blur = settings["motion_blur"]
    # Short shutter keeps fast wheels and links legible.
    r.motion_blur_shutter = 0.25
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = settings["exposure"]
    c = scene.cycles
    c.samples = settings["samples"]
    c.use_adaptive_sampling = True
    c.adaptive_min_samples = 16
    c.adaptive_threshold = {64: 0.035, 192: 0.015, 512: 0.006}[c.samples]
    c.use_denoising = True
    c.denoiser = "OPENIMAGEDENOISE"
    c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    c.denoising_prefilter = "ACCURATE"
    c.preview_samples = 32
    c.use_preview_denoising = True
    # Nested clear cups and the field wall can put several shells in one ray.
    c.max_bounces, c.transmission_bounces, c.transparent_max_bounces = 14, 12, 16
    c.diffuse_bounces, c.glossy_bounces = 3, 5
    c.caustics_reflective = c.caustics_refractive = False
    c.sample_clamp_indirect = 6
    r.use_persistent_data = settings["cycles"]
    if hasattr(scene, "eevee"):
        scene.eevee.taa_render_samples = settings["samples"]
        scene.eevee.use_raytracing = True
    fmt = settings["output"]
    image = r.image_settings
    if fmt == "FFMPEG" and hasattr(image, "media_type"):
        image.media_type = "VIDEO"
    image.file_format = fmt
    image.color_mode = "RGB"
    if fmt == "FFMPEG":
        r.ffmpeg.format = "MPEG4"
        r.ffmpeg.codec = "H264"
        r.ffmpeg.constant_rate_factor = "HIGH"
        r.filepath = "//renders/match"
    else:
        image.color_depth = "16"
        if fmt == "OPEN_EXR":
            image.exr_codec = "PIZ"
        else:
            image.compression = 20
        r.filepath = "//renders/frame_"


def linear(x):
    return x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4


def finish(index, r, g, b, alpha, metal, rough):
    kind = "Polycarbonate" if alpha < 0.99 else "Metal" if metal > 0.5 else "Matte" if rough > 0.6 else "Polymer"
    mat = bpy.data.materials.new(f"{kind} {index + 1:03d}")
    mat.diffuse_color = (linear(r), linear(g), linear(b), alpha)
    mat.roughness, mat.metallic = rough, metal
    mat.use_nodes = True
    surface = mat.node_tree.nodes.get("Principled BSDF")
    pins = surface.inputs
    pins["Base Color"].default_value = mat.diffuse_color
    pins["Metallic"].default_value = metal
    pins["Roughness"].default_value = rough
    if alpha < 0.99:
        pins["IOR"].default_value = 1.585
        pins["Transmission Weight"].default_value = 1 - alpha * 0.35
        pins["Roughness"].default_value = max(0.045, rough * 0.45)
        # Preserve the tint on thin transparent walls without making a stack opaque.
        pins["Base Color"].default_value = (*[1 - (1 - linear(x)) * alpha for x in (r, g, b)], 1)
        if hasattr(mat, "use_raytrace_refraction"):
            mat.use_raytrace_refraction = True
    elif metal < 0.5 and rough < 0.5:
        pins["Coat Weight"].default_value = 0.16
        pins["Coat Roughness"].default_value = 0.22
    elif rough > 0.6:
        # Object-space grain follows the part without a UV unwrap.
        tree = mat.node_tree
        coords = tree.nodes.new("ShaderNodeTexCoord")
        noise = tree.nodes.new("ShaderNodeTexNoise")
        bump = tree.nodes.new("ShaderNodeBump")
        for i, node in enumerate((coords, noise, bump)):
            node.location = (-1060 + 280 * i, -240)
        noise.inputs["Scale"].default_value = 650
        noise.inputs["Detail"].default_value = 2
        bump.inputs["Strength"].default_value = 0.22
        bump.inputs["Distance"].default_value = 0.00018
        tree.links.new(coords.outputs["Object"], noise.inputs["Vector"])
        tree.links.new(noise.outputs["Fac"], bump.inputs["Height"])
        tree.links.new(bump.outputs["Normal"], pins["Normal"])
    return mat


def lights(scene, group, style, span):
    world = bpy.data.worlds.new(style)
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.34, 0.41, 0.53, 1)
    bg.inputs["Strength"].default_value = {"Studio": 0.32, "Arena": 0.52, "Dusk": 0.15}[style]
    scene.world = world
    mesh = bpy.data.meshes.new("Stage")
    mesh.from_pydata([(-100, -100, -0.075), (100, -100, -0.075),
                      (100, 100, -0.075), (-100, 100, -0.075)], [], [(0, 1, 2, 3)])
    floor = bpy.data.objects.new(mesh.name, mesh)
    mat = finish(0, 0.21, 0.245, 0.30, 1, 0, 0.56)
    mat.name = "Graphite stage"
    mesh.materials.append(mat)
    group.objects.link(floor)
    warm = (1, 0.48, 0.22) if style == "Dusk" else (1, 0.89, 0.77)
    rig = [
        ("Key", (2.5, -3, 5), 760, 3.5, 3, warm),
        ("Fill", (-4, -0.5, 3.5), 480, 4, 4, (0.68, 0.82, 1)),
        ("Rim", (1, 4, 4.5), 980, 3.5, 0.85, (0.74, 0.85, 1)),
    ]
    if style == "Arena":
        rig = [(f"Bank {i}", (x, y, 4), 580, 3, 0.75, (0.94, 0.97, 1))
               for i, (x, y) in enumerate([(-2, -2), (2, -2), (-2, 2), (2, 2)])]
    scale = span / 3.66
    for name, location, watts, width, height, tint in rig:
        lamp = bpy.data.lights.new(name, "AREA")
        lamp.shape = "RECTANGLE"
        lamp.energy, lamp.color = watts * scale**2, tint
        lamp.size, lamp.size_y = width * scale, height * scale
        obj = bpy.data.objects.new(name, lamp)
        group.objects.link(obj)
        obj.location = [x * scale for x in location]
        obj.rotation_euler = (-obj.location).to_track_quat("-Z", "Y").to_euler()
