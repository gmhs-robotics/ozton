"""Editable metric surface recipes. Every swatch and finish comes from the Hub."""
import bpy


def linear(x):
    return x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4


class Graph:
    def __init__(self, mat):
        self.tree = mat.node_tree
        self.shader = self.tree.nodes.get("Principled BSDF")
        self.shader.location = (160, 300)
        self.tree.nodes.get("Material Output").location = (510, 300)
        self.link = self.tree.links.new

    def node(self, kind, label, x, y):
        node = self.tree.nodes.new("ShaderNode" + kind)
        node.label = label
        node.location = (x, y)
        return node

    def noise(self, label, x, y, vector, scale, detail, distortion=0):
        node = self.node("TexNoise", label, x, y)
        self.link(vector, node.inputs["Vector"])
        node.inputs["Scale"].default_value = scale
        node.inputs["Detail"].default_value = detail
        node.inputs["Distortion"].default_value = distortion
        return node.outputs["Fac"]

    def stretch(self, label, x, y, vector, factors):
        node = self.node("VectorMath", label, x, y)
        node.operation = "MULTIPLY"
        self.link(vector, node.inputs[0])
        node.inputs[1].default_value = factors
        return node.outputs[0]

    def ramp(self, label, x, y, fac, lo, hi, limits=(0.25, 0.75)):
        node = self.node("ValToRGB", label, x, y)
        node.width = 205
        for stop, pos, color in zip(node.color_ramp.elements, limits, (lo, hi)):
            stop.position = pos
            stop.color = (*color, 1)
        self.link(fac, node.inputs[0])
        return node.outputs[0]

    def bump(self, fac, strength, distance):
        bump = self.node("Bump", "Surface relief", -130, -400)
        bump.inputs["Strength"].default_value = strength
        bump.inputs["Distance"].default_value = distance
        self.link(fac, bump.inputs["Height"])
        self.link(bump.outputs["Normal"], self.shader.inputs["Normal"])

    def grain(self, spec, rgb, tracks):
        slope, variation, albedo = spec["variation"]
        pins = self.shader.inputs
        kind = spec["surface"]
        repeat = spec["repeat_m"]
        if kind == "foam":
            # Static floor only. Continuous field coordinates avoid a repeated
            # identical wear pattern on every instance of the same puzzle tile.
            p = self.node("NewGeometry", "Field metres", -1620, 230).outputs["Position"]
            image, span = tracks
            uv = self.node("VectorMath", "Field to image", -1370, 460)
            uv.operation = "MULTIPLY_ADD"
            self.link(p, uv.inputs[0])
            uv.inputs[1].default_value = (1 / span, 1 / span, 0)
            uv.inputs[2].default_value = (0.5, 0.5, 0)
            tire = self.node("TexImage", "Wheel passes", -1130, 470)
            tire.image = image
            self.link(uv.outputs[0], tire.inputs["Vector"])
            track = tire.outputs["Color"]
            pigment = self.ramp("Rubber pickup and abrasion", -780, 490, track,
                                [c * 0.1 for c in rgb], [c * 1.9 for c in rgb], (0, 1))
            pore = self.noise("Closed cells", -1060, -400, p, 105 / repeat, 2)
            grain = self.ramp("Foam grain", -730, -335, pore,
                              (1 - albedo,)*3, (1 + albedo,)*3)
            mix = self.node("MixRGB", "Worn foam", -240, 470)
            mix.blend_type = "MULTIPLY"
            mix.inputs[0].default_value = 1
            self.link(pigment, mix.inputs[1])
            self.link(grain, mix.inputs[2])
            # A pure diffuse closure keeps the EVA matte at grazing angles.
            self.tree.nodes.remove(self.shader)
            self.shader = self.node("BsdfDiffuse", "Matte EVA", 140, 310)
            self.link(mix.outputs[0], self.shader.inputs["Color"])
            self.link(self.shader.outputs[0], self.tree.nodes.get("Material Output").inputs["Surface"])
            self.bump(pore, slope, 0.00018)
        else:
            p = self.node("TexCoord", "Part metres", -1290, 230).outputs["Object"]
            brushed = kind in ("brushed", "machined")
            if brushed:
                # Animation converts Hub XYZ to Blender X,-Z,Y.
                scale = [1., 1., 1.]
                scale[(0, 2, 1)[spec["axis"]]] = 0.025 if kind == "brushed" else 0.08
                p = self.stretch("Grain direction", -1060, 230, p, scale)
            wear = self.noise(kind.title() + " grain", -810, 230, p, 64 / repeat, 2)
            self.bump(wear, slope, repeat / 320)
            color = self.ramp("Pigment", -300, 430, wear,
                              [c * (1 - albedo) for c in rgb],
                              [min(1., c * (1 + albedo)) for c in rgb])
            self.link(color, pins["Base Color"])
            rough = spec["rough"]
            gloss = self.ramp("Polish", -330, 80, wear, (min(1., rough + variation),)*3,
                              (max(0.035, rough - variation),)*3)
            self.link(gloss, pins["Roughness"])


def finish(spec, tracks=None):
    r, g, b, alpha = spec["rgba"]
    rgb = (linear(r), linear(g), linear(b))
    mat = bpy.data.materials.new(spec["name"])
    mat.diffuse_color = (*rgb, alpha)
    mat.roughness, mat.metallic = spec["rough"], spec["metal"]
    mat.use_nodes = True
    graph = Graph(mat)
    pins = graph.shader.inputs
    pins["Base Color"].default_value = (*rgb, 1)
    pins["Metallic"].default_value = spec["metal"]
    pins["Roughness"].default_value = spec["rough"]
    pins["IOR"].default_value = spec["ior"]
    if spec["unlit"]:
        pins["Base Color"].default_value = (0, 0, 0, 1)
        pins["Specular IOR Level"].default_value = 0
        pins["Emission Color"].default_value = (*rgb, 1)
        pins["Emission Strength"].default_value = 1
    elif spec["transmission"]:
        # A thin wall takes its tint from the catalog, with full Fresnel at the rim.
        pins["Transmission Weight"].default_value = spec["transmission"]
        tint = [1 - (1 - c) * alpha for c in rgb]
        pins["Base Color"].default_value = (*tint, 1)
        if hasattr(mat, "use_raytrace_refraction"):
            mat.use_raytrace_refraction = True
        # Let light reach the pin inside the cup when refractive caustics are off.
        path = graph.node("LightPath", "Transmitted shadows", 120, 720)
        clear = graph.node("BsdfTransparent", "Wall attenuation", 360, 520)
        clear.inputs[0].default_value = (*[c * spec["transmission"] for c in tint], 1)
        mix = graph.node("MixShader", "Thin wall", 650, 300)
        output = graph.tree.nodes.get("Material Output")
        output.location = (900, 300)
        graph.link(path.outputs["Is Shadow Ray"], mix.inputs[0])
        graph.link(graph.shader.outputs[0], mix.inputs[1])
        graph.link(clear.outputs[0], mix.inputs[2])
        graph.link(mix.outputs[0], output.inputs["Surface"])
    elif spec["surface"] != "smooth":
        graph.grain(spec, rgb, tracks)
    else:
        pins["Alpha"].default_value = alpha
    return mat


def palette(specs, folder, span):
    image = bpy.data.images.load(str(folder / "tyre-wear.png"))
    image.colorspace_settings.name = "Non-Color"
    image.pack()
    image.filepath = "//tyre-wear.png"
    # Only directional finishes need one material per local grain axis.
    result = []
    shared = {}
    for spec in specs:
        axis = spec["axis"] if spec["surface"] in ("brushed", "machined") else None
        key = (spec["name"], axis)
        if spec["name"] == "CAD":
            result.append(finish(spec))
            continue
        if key not in shared:
            mat = finish(spec, (image, span))
            if axis is not None:
                mat.name += " · " + "XZY"[axis]
            shared[key] = mat
        result.append(shared[key])
    return result
