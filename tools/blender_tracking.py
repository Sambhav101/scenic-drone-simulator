"""Blender side of analysis/render_shot.py: builds the city of one shot and renders its frames.

Run by render_shot (not by hand):
    Blender -b --factory-startup -P tools/blender_tracking.py -- shot.json frames_dir [--frame N]
Needs Blender 4.2 or newer (Eevee). Uses only Blender's own Python (bpy, mathutils), so it does not
import the project. Every position comes from shot.json; this file only decides how things look.

In the picture but NOT in the simulation: colours, windows, road markings, dusk light. Nothing is
added that could hide the target (no trees, lamps or cars): only the logged buildings block the light.
"""

import json
import math
import sys

import bpy
from mathutils import Vector

FLOOR_M, BAY_M = 3.2, 2.2          # window grid on the walls
CONE_HALF_ANGLE = math.radians(5.5)
TRAIL_FRAMES = 150

# Wall colour pairs (each building mixes its pair by a random share) and share of lit windows, per district.
DISTRICT_LOOK = {
    "high": {"walls": ((0.20, 0.25, 0.33), (0.34, 0.40, 0.48)), "lit": 0.40},
    "mid": {"walls": ((0.46, 0.30, 0.24), (0.62, 0.52, 0.42)), "lit": 0.30},
    "low": {"walls": ((0.66, 0.60, 0.50), (0.78, 0.74, 0.66)), "lit": 0.22},
}
GROUND_LOOK = {
    "sidewalk": {"colour": (0.50, 0.50, 0.49), "top": 0.15},
    "high": {"colour": (0.36, 0.38, 0.42), "top": 0.17},
    "mid": {"colour": (0.42, 0.37, 0.33), "top": 0.17},
    "low": {"colour": (0.13, 0.30, 0.12), "top": 0.17},
    "alley": {"colour": (0.11, 0.11, 0.12), "top": 0.19},
}
SEEN_LIGHT, HIDDEN_LIGHT = (1.0, 0.93, 0.74), (1.0, 0.16, 0.10)


# ---- small helpers ----

def value_node(nodes, links, operation, a, b=None):
    """A Math node; a and b are sockets or numbers. Returns its output socket."""
    node = nodes.new("ShaderNodeMath")
    node.operation = operation
    for slot, value in enumerate((a, b)):
        if value is None:
            continue
        if isinstance(value, (int, float)):
            node.inputs[slot].default_value = value
        else:
            links.new(value, node.inputs[slot])
    return node.outputs[0]


def colour_mix(nodes, links, factor, a, b):
    """A colour Mix node; factor is a socket or number, a and b are sockets or (r, g, b). Returns the result socket."""
    node = nodes.new("ShaderNodeMix")
    node.data_type = "RGBA"
    for socket, value in ((node.inputs[0], factor), (node.inputs[6], a), (node.inputs[7], b)):
        if isinstance(value, (int, float)):
            socket.default_value = value
        elif isinstance(value, tuple):
            socket.default_value = (*value, 1.0)
        else:
            links.new(value, socket)
    return node.outputs[2]


def new_material(name):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes, links = material.node_tree.nodes, material.node_tree.links
    return material, nodes, links, nodes["Principled BSDF"]


def plain_material(name, colour, roughness=0.8, emission=0.0, metallic=0.0):
    material, _, _, shader = new_material(name)
    shader.inputs["Base Color"].default_value = (*colour, 1.0)
    shader.inputs["Roughness"].default_value = roughness
    shader.inputs["Metallic"].default_value = metallic
    if emission:
        shader.inputs["Emission Color"].default_value = (*colour, 1.0)
        shader.inputs["Emission Strength"].default_value = emission
    return material


BOX_FACES = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))


def boxes_object(name, boxes, material, location=(0, 0, 0), yaw=0.0):
    """One object made of boxes [(centre xyz, size xyz)] in its own frame."""
    vertices, faces = [], []
    for (cx, cy, cz), (sx, sy, sz) in boxes:
        base = len(vertices)
        vertices += [(cx + dx * sx / 2, cy + dy * sy / 2, cz + dz * sz / 2)
                     for dz in (-1, 1) for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        faces += [tuple(base + i for i in face) for face in BOX_FACES]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    mesh.materials.append(material)
    thing = bpy.data.objects.new(name, mesh)
    thing.location, thing.rotation_euler = location, (0, 0, yaw)
    bpy.context.collection.objects.link(thing)
    return thing


def primitive(kind, material, parent=None, **options):
    getattr(bpy.ops.mesh, f"primitive_{kind}_add")(**options)
    thing = bpy.context.active_object
    thing.data.materials.append(material)
    for polygon in thing.data.polygons:
        polygon.use_smooth = True
    thing.parent = parent
    return thing


def empty(name, parent=None):
    thing = bpy.data.objects.new(name, None)
    thing.parent = parent
    bpy.context.collection.objects.link(thing)
    return thing


def see_through(material):
    if hasattr(material, "surface_render_method"):
        material.surface_render_method = "BLENDED"
    else:
        material.blend_method = "BLEND"


# ---- materials with node graphs ----

def building_material(district):
    """Walls with a grid of windows (some lit), darker roof. Each building gets its own wall tint and lit pattern."""
    look = DISTRICT_LOOK[district]
    material, nodes, links, shader = new_material(f"building_{district}")
    coords, geometry, info = nodes.new("ShaderNodeTexCoord"), nodes.new("ShaderNodeNewGeometry"), nodes.new("ShaderNodeObjectInfo")
    local, normal, world = (nodes.new("ShaderNodeSeparateXYZ") for _ in range(3))
    links.new(coords.outputs["Object"], local.inputs[0])
    links.new(coords.outputs["Normal"], normal.inputs[0])
    links.new(geometry.outputs["Position"], world.inputs[0])

    def math_(operation, a, b=None):
        return value_node(nodes, links, operation, a, b)

    faces_x = math_("GREATER_THAN", math_("ABSOLUTE", normal.outputs["X"]), 0.5)
    along = math_("ADD", local.outputs["X"], math_("MULTIPLY", faces_x, math_("SUBTRACT", local.outputs["Y"], local.outputs["X"])))
    u, v = math_("DIVIDE", along, BAY_M), math_("DIVIDE", world.outputs["Z"], FLOOR_M)
    fu, fv = math_("FRACT", u), math_("FRACT", v)
    window = math_("MULTIPLY", math_("MULTIPLY", math_("GREATER_THAN", fu, 0.27), math_("LESS_THAN", fu, 0.73)),
                   math_("MULTIPLY", math_("GREATER_THAN", fv, 0.36), math_("LESS_THAN", fv, 0.78)))
    wall = math_("LESS_THAN", math_("ABSOLUTE", normal.outputs["Z"]), 0.5)
    window = math_("MULTIPLY", window, wall)

    cell = nodes.new("ShaderNodeCombineXYZ")
    links.new(math_("FLOOR", u), cell.inputs[0])
    links.new(math_("ADD", math_("FLOOR", v), math_("MULTIPLY", faces_x, 37.0)), cell.inputs[1])
    links.new(math_("MULTIPLY", info.outputs["Random"], 91.0), cell.inputs[2])
    noise = nodes.new("ShaderNodeTexWhiteNoise")
    noise.noise_dimensions = "3D"
    links.new(cell.outputs[0], noise.inputs["Vector"])
    lit = math_("MULTIPLY", math_("LESS_THAN", noise.outputs["Value"], look["lit"]), window)

    walls = colour_mix(nodes, links, info.outputs["Random"], *look["walls"])
    walls = colour_mix(nodes, links, wall, (0.09, 0.09, 0.10), walls)                       # roof
    links.new(colour_mix(nodes, links, window, walls, (0.03, 0.04, 0.06)), shader.inputs["Base Color"])
    links.new(math_("SUBTRACT", 0.85, math_("MULTIPLY", window, 0.7)), shader.inputs["Roughness"])
    shader.inputs["Emission Color"].default_value = (1.0, 0.66, 0.30, 1.0)
    links.new(math_("MULTIPLY", lit, 1.3), shader.inputs["Emission Strength"])
    return material


def ground_material(name, colour, mottle=0.12, scale=0.35):
    """A flat colour with a little large-scale variation so that big areas are not one tone."""
    material, nodes, links, shader = new_material(name)
    geometry, noise = nodes.new("ShaderNodeNewGeometry"), nodes.new("ShaderNodeTexNoise")
    links.new(geometry.outputs["Position"], noise.inputs["Vector"])
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 6.0
    darker = tuple(c * (1 - mottle * 2) for c in colour)
    links.new(colour_mix(nodes, links, noise.outputs[0], darker, colour), shader.inputs["Base Color"])
    shader.inputs["Roughness"].default_value = 0.9
    return material


def glow_material(name, strength):
    """A glowing, see-through material. Returns (material, nodes, links, emission node, mix node): the caller
    sets the emission colour and links how solid it is to the mix node's first input."""
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes, links = material.node_tree.nodes, material.node_tree.links
    nodes.clear()
    out, mix = nodes.new("ShaderNodeOutputMaterial"), nodes.new("ShaderNodeMixShader")
    clear, glow = nodes.new("ShaderNodeBsdfTransparent"), nodes.new("ShaderNodeEmission")
    glow.inputs["Strength"].default_value = strength
    links.new(clear.outputs[0], mix.inputs[1])
    links.new(glow.outputs[0], mix.inputs[2])
    links.new(mix.outputs[0], out.inputs["Surface"])
    see_through(material)
    return material, nodes, links, glow, mix


def beam_material():
    """The light beam: fading towards its far end and its rim; coloured by the object colour."""
    material, nodes, links, glow, mix = glow_material("beam", 4.0)
    info, coords, split, facing = (nodes.new(kind) for kind in ("ShaderNodeObjectInfo", "ShaderNodeTexCoord",
                                                                 "ShaderNodeSeparateXYZ", "ShaderNodeLayerWeight"))
    links.new(coords.outputs["Object"], split.inputs[0])
    links.new(info.outputs["Color"], glow.inputs["Color"])
    along = value_node(nodes, links, "ADD", 1.0, value_node(nodes, links, "MULTIPLY", split.outputs["Z"], 0.65))   # 1 at the drone
    rim = value_node(nodes, links, "SUBTRACT", 1.0, facing.outputs["Facing"])
    links.new(value_node(nodes, links, "MULTIPLY", value_node(nodes, links, "MULTIPLY", along, rim), 0.5), mix.inputs[0])
    return material


def warning_material():
    """A red glow that is clear in the middle, so the drone inside it stays visible."""
    material, nodes, links, glow, mix = glow_material("warning", 6.0)
    glow.inputs["Color"].default_value = (1.0, 0.08, 0.04, 1.0)
    facing = nodes.new("ShaderNodeLayerWeight")
    links.new(value_node(nodes, links, "MULTIPLY", facing.outputs["Facing"], 0.9), mix.inputs[0])
    return material


# ---- the scene ----

def build_world(scene):
    """Dusk: a sky that goes from a warm horizon to dark blue, a low warm sun and a cool fill from above."""
    world = bpy.data.worlds.new("dusk")
    world.use_nodes = True
    nodes, links = world.node_tree.nodes, world.node_tree.links
    coords, split, ramp = nodes.new("ShaderNodeTexCoord"), nodes.new("ShaderNodeSeparateXYZ"), nodes.new("ShaderNodeValToRGB")
    links.new(coords.outputs["Generated"], split.inputs[0])
    links.new(split.outputs["Z"], ramp.inputs[0])
    stops = ramp.color_ramp.elements
    stops[0].position, stops[0].color = 0.0, (0.95, 0.48, 0.26, 1.0)
    stops[1].position, stops[1].color = 0.45, (0.05, 0.09, 0.22, 1.0)
    middle = stops.new(0.12)
    middle.color = (0.42, 0.33, 0.45, 1.0)
    links.new(ramp.outputs[0], nodes["Background"].inputs["Color"])
    nodes["Background"].inputs["Strength"].default_value = 0.9
    scene.world = world
    for name, energy, colour, rotation in (("sun", 1.6, (1.0, 0.62, 0.40), (math.radians(74), 0, math.radians(125))),
                                           ("sky_fill", 0.9, (0.55, 0.66, 1.0), (math.radians(20), 0, math.radians(-40)))):
        light = bpy.data.lights.new(name, "SUN")
        light.energy, light.color, light.angle = energy, colour, math.radians(3)
        thing = bpy.data.objects.new(name, light)
        thing.rotation_euler = rotation
        bpy.context.collection.objects.link(thing)


def build_ground(data):
    half = data["city_size_m"] / 2
    boxes_object("outskirts", [((0, 0, -0.06), (1200, 1200, 0.1))], ground_material("outskirts", (0.07, 0.10, 0.07), scale=0.05))
    boxes_object("asphalt", [((0, 0, -0.01), (2 * half, 2 * half, 0.02))], ground_material("asphalt", (0.085, 0.085, 0.095)))
    by_kind = {}
    for x, y, size_x, size_y, kind in data["slabs"]:
        top = GROUND_LOOK[kind]["top"]
        by_kind.setdefault(kind, []).append(((x, y, top / 2), (size_x, size_y, top)))
    for kind, boxes in by_kind.items():
        boxes_object(f"ground_{kind}", boxes, ground_material(f"ground_{kind}", GROUND_LOOK[kind]["colour"]))

    # Dashed centre lines on the streets (not across the crossings).
    dashes, crossings = [], {"x": data["streets"]["y"], "y": data["streets"]["x"]}
    for axis in ("x", "y"):
        for centre in data["streets"][axis]:
            position = -half + 1.5
            while position < half - 1.5:
                if all(abs(position - crossing) > 7.0 for crossing in crossings[axis]):
                    place, size = ((centre, position, 0.012), (0.16, 2.4, 0.02)) if axis == "x" else \
                                  ((position, centre, 0.012), (2.4, 0.16, 0.02))
                    dashes.append((place, size))
                position += 6.0
    boxes_object("markings", dashes, plain_material("markings", (0.80, 0.78, 0.66), roughness=0.6))


def build_buildings(data):
    materials = {district: building_material(district) for district in DISTRICT_LOOK}
    for number, building in enumerate(data["buildings"]):
        boxes_object(f"building_{number}", [((0, 0, 0), building["size"])], materials[building["district"]],
                     location=building["centre"], yaw=building["yaw"])


def build_drone(scale):
    """A quadrotor (pictured `scale` times life size): body, four arms and rotor discs, legs, a lamp under it."""
    root = empty("drone")
    root.scale = (scale,) * 3
    body = plain_material("drone_body", (0.86, 0.87, 0.90), roughness=0.35, metallic=0.2)
    dark = plain_material("drone_dark", (0.03, 0.03, 0.035), roughness=0.5)
    rotor, _, _, shader = new_material("drone_rotor")
    shader.inputs["Base Color"].default_value = (0.75, 0.80, 0.90, 1.0)
    shader.inputs["Alpha"].default_value = 0.35
    see_through(rotor)
    shell = boxes_object("drone_shell", [((0, 0, 0), (0.36, 0.16, 0.09)), ((0.10, 0, 0.055), (0.14, 0.11, 0.03))], body)
    shell.parent = root
    for k in range(4):
        angle = math.pi / 4 + k * math.pi / 2
        reach = Vector((math.cos(angle), math.sin(angle), 0.0))
        primitive("cylinder", dark, root, radius=0.014, depth=0.30, location=reach * 0.15, rotation=(0, math.pi / 2, angle))
        primitive("cylinder", dark, root, radius=0.028, depth=0.05, location=reach * 0.30 + Vector((0, 0, 0.02)))
        primitive("cylinder", rotor, root, radius=0.13, depth=0.006, location=reach * 0.30 + Vector((0, 0, 0.05)))
        primitive("cylinder", dark, root, radius=0.008, depth=0.10, location=reach * 0.12 + Vector((0, 0, -0.085)))
    primitive("uv_sphere", plain_material("drone_lamp", (1.0, 0.95, 0.8), emission=12.0), root, radius=0.045,
              location=(0.10, 0, -0.07))
    for side, colour in ((1, (0.1, 1.0, 0.2)), (-1, (1.0, 0.1, 0.1))):
        primitive("uv_sphere", plain_material(f"drone_nav_{side}", colour, emission=20.0), root, radius=0.018,
                  location=(-0.16, side * 0.07, 0.0))
    return root


def build_target(scale):
    """A simple figure (pictured `scale` times life size, 1.8 m): green top, blue legs, as in the Webots world."""
    root = empty("target")
    root.scale = (scale,) * 3
    top, legs = plain_material("target_top", (0.10, 0.62, 0.30), roughness=0.7), plain_material("target_legs", (0.12, 0.16, 0.45))
    skin = plain_material("target_skin", (0.80, 0.60, 0.48), roughness=0.6)
    for side in (-1, 1):
        primitive("cylinder", legs, root, radius=0.085, depth=0.86, location=(0, side * 0.10, 0.43))
        primitive("cylinder", top, root, radius=0.055, depth=0.62, location=(0, side * 0.27, 1.12))
    primitive("cylinder", top, root, radius=0.19, depth=0.62, location=(0, 0, 1.16))
    primitive("uv_sphere", top, root, radius=0.19, location=(0, 0, 1.46), scale=(1, 1, 0.45))
    primitive("uv_sphere", skin, root, radius=0.12, location=(0, 0, 1.68))
    return root


def build_beam():
    """Spot light and its visible cone, both turned towards an aim point (animate() moves them with the drone)."""
    aim = empty("aim")
    spot = bpy.data.lights.new("searchlight", "SPOT")
    spot.energy, spot.spot_size, spot.spot_blend, spot.shadow_soft_size = 3500.0, 2 * CONE_HALF_ANGLE * 1.6, 0.35, 0.05
    lamp = bpy.data.objects.new("searchlight", spot)
    bpy.context.collection.objects.link(lamp)
    bpy.ops.mesh.primitive_cone_add(vertices=48, radius1=1.0, radius2=0.03, depth=1.0, location=(0, 0, 0), end_fill_type="NOTHING")
    cone = bpy.context.active_object
    for vertex in cone.data.vertices:          # apex at the origin, mouth at z = -1
        vertex.co.z -= 0.5
    cone.data.materials.append(beam_material())
    for polygon in cone.data.polygons:
        polygon.use_smooth = True
    cone.visible_shadow = False
    for thing in (lamp, cone):
        follow = thing.constraints.new("TRACK_TO")
        follow.target, follow.track_axis, follow.up_axis = aim, "TRACK_NEGATIVE_Z", "UP_Y"
    return aim, lamp, cone


def build_warning(drone_root):
    """A red glow around the drone, shown only while it is closer to a wall than the safety margin."""
    glow_ball = primitive("uv_sphere", warning_material(), drone_root, radius=0.5)
    glow_ball.visible_shadow = False
    return glow_ball


def build_trail(name, points, colour, thickness):
    curve = bpy.data.curves.new(name, "CURVE")
    curve.dimensions, curve.bevel_depth, curve.bevel_resolution = "3D", thickness, 2
    spline = curve.splines.new("POLY")
    spline.points.add(len(points) - 1)
    for point, (x, y, z) in zip(spline.points, points):
        point.co = (x, y, z, 1.0)
    curve.materials.append(plain_material(name, colour, emission=2.5))
    thing = bpy.data.objects.new(name, curve)
    thing.visible_shadow = False
    bpy.context.collection.objects.link(thing)
    return curve


def animate(data, scene):
    frames = data["frames"]
    drone, target = build_drone(data["drone_scale"]), build_target(data["target_scale"])
    aim, lamp, cone = build_beam()
    warning = build_warning(drone)
    drone_trail = build_trail("drone_trail", [f["drone"] for f in frames], (0.62, 0.36, 1.0), 0.07)
    target_trail = build_trail("target_trail", [(f["target"][0], f["target"][1], 0.3) for f in frames], (0.2, 0.9, 0.5), 0.05)
    camera_data = bpy.data.cameras.new("camera")
    camera_data.lens, camera_data.clip_end = data["lens_mm"], 2000.0
    camera = bpy.data.objects.new("camera", camera_data)
    bpy.context.collection.objects.link(camera)
    scene.camera = camera
    first = frames[0]
    camera.rotation_euler = (Vector(first["look_at"]) - Vector(first["camera"])).to_track_quat("-Z", "Y").to_euler()

    last = len(frames) - 1
    for n, frame in enumerate(frames):
        position, end = Vector(frame["drone"]), Vector(frame["beam_end"])
        source = position - Vector((0, 0, 0.09 * data["drone_scale"]))
        length = max((end - source).length, 0.1)
        colour = SEEN_LIGHT if frame["visible"] else HIDDEN_LIGHT
        drone.location, drone.rotation_euler = position, (0, 0, frame["drone_heading"])
        target.location, target.rotation_euler = frame["target"], (0, 0, frame["target_heading"])
        aim.location = end
        lamp.location = cone.location = source
        cone.scale = (length * math.tan(CONE_HALF_ANGLE),) * 2 + (length,)
        cone.color, lamp.data.color = (*colour, 1.0), colour
        camera.location = frame["camera"]
        warning.scale = (1.0,) * 3 if frame["too_close"] else (0.0,) * 3
        for curve in (drone_trail, target_trail):
            curve.bevel_factor_start, curve.bevel_factor_end = max(n - TRAIL_FRAMES, 0) / last, n / last
            curve.keyframe_insert("bevel_factor_start", frame=n)
            curve.keyframe_insert("bevel_factor_end", frame=n)
        for thing, names in ((drone, ("location", "rotation_euler")), (target, ("location", "rotation_euler")),
                             (aim, ("location",)), (lamp, ("location",)), (cone, ("location", "scale", "color")),
                             (camera, ("location",)), (warning, ("scale",))):
            for name in names:
                thing.keyframe_insert(name, frame=n)
        lamp.data.keyframe_insert("color", frame=n)
    scene.frame_start, scene.frame_end = 0, last


def set_up_render(scene, data, frames_dir):
    scene.render.engine = "BLENDER_EEVEE" if "BLENDER_EEVEE" in {
        item.identifier for item in type(scene.render).bl_rna.properties["engine"].enum_items} else "BLENDER_EEVEE_NEXT"
    scene.render.resolution_x, scene.render.resolution_y = data["size_px"]
    scene.render.resolution_percentage = 100
    scene.render.fps = data["fps"]
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = f"{frames_dir}/frame_"
    scene.eevee.taa_render_samples = 24
    for name, value in (("use_shadows", True), ("use_raytracing", False)):
        if hasattr(scene.eevee, name):
            setattr(scene.eevee, name, value)
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = 0.6
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except TypeError:
        pass


def main(arguments):
    shot_path, frames_dir = arguments[0], arguments[1]
    only = int(arguments[arguments.index("--frame") + 1]) if "--frame" in arguments else None
    with open(shot_path) as handle:
        data = json.load(handle)
    for thing in list(bpy.data.objects):
        bpy.data.objects.remove(thing, do_unlink=True)
    scene = bpy.context.scene
    build_world(scene)
    build_ground(data)
    build_buildings(data)
    animate(data, scene)
    set_up_render(scene, data, frames_dir)
    if only is not None:
        scene.frame_start = scene.frame_end = only
    bpy.ops.render.render(animation=True)


main(sys.argv[sys.argv.index("--") + 1:])
