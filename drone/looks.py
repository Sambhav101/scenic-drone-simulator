"""How the Scenic-made boxes look in the drone worlds (picture only, no physics).

Scenic creates each building and the balcony as a ScenicObject node whose shape is
a mesh file. Webots draws that mesh as one plain white lump (no material, smooth
shading across the corners), so the boxes did not read as boxes in the videos.

drone/protos/ScenicObject.proto now keeps the mesh only as the collision shape and
draws nothing. This module draws every obstacle again, from the same numbers that
go into scene.json: a Webots Box with a flat colour plus dark bars along its 12
edges. They sit inside a Pose node, which is not a Solid, so they have no
collisions, no contact points and no physics. Flights, logs and scores are the same
as before; only the picture changes.
"""

# DESIGN CHOICE: light concrete for buildings, darker brown for the balcony so the
# drone stands out; near-black edges. Picture only, no effect on results.
OBSTACLE_COLOURS = {
    "building": (0.80, 0.78, 0.74),
    "balcony": (0.55, 0.33, 0.22),
}
DEFAULT_COLOUR = (0.70, 0.70, 0.70)
EDGE_COLOUR = (0.12, 0.12, 0.12)
# DESIGN CHOICE: edge bars 0.15 m thick (thinner for small boxes such as the 0.2 m
# balcony slab), so the outline is still visible from the video camera 12 m away.
EDGE_THICKNESS_M = 0.15


def obstacle_colour(name):
    """Colour for an obstacle named like 'building_3' or 'balcony_0'."""
    kind = name.split("_")[0]
    return OBSTACLE_COLOURS.get(kind, DEFAULT_COLOUR)


def edge_thickness(size):
    return min(EDGE_THICKNESS_M, min(size) / 4)


def edge_bars(size):
    """The 12 edges of a box centred at the origin, as (centre, bar size) pairs.

    A bar runs along one axis for the full side length plus one thickness (so the
    corners are covered) and sits centred on the edge line.
    """
    thickness = edge_thickness(size)
    bars = []
    for along in range(3):
        others = [axis for axis in range(3) if axis != along]
        for sign_a in (-1, 1):
            for sign_b in (-1, 1):
                centre = [0.0, 0.0, 0.0]
                centre[others[0]] = sign_a * size[others[0]] / 2
                centre[others[1]] = sign_b * size[others[1]] / 2
                bar = [thickness, thickness, thickness]
                bar[along] = size[along] + thickness
                bars.append((centre, bar))
    return bars


def numbers(values):
    return " ".join(f"{value:.4f}" for value in values)


def box_shape(centre, size, colour, roughness):
    return (f"Pose {{ translation {numbers(centre)} children [ Shape {{ "
            f"appearance PBRAppearance {{ baseColor {numbers(colour)} roughness {roughness} metalness 0 }} "
            f"geometry Box {{ size {numbers(size)} }} }} ] }}")


def obstacle_look(box):
    """Webots node text for one obstacle box from scene.json (centre, size, yaw)."""
    parts = [box_shape([0, 0, 0], box["size"], obstacle_colour(box["name"]), 0.9)]
    parts += [box_shape(centre, bar, EDGE_COLOUR, 1) for centre, bar in edge_bars(box["size"])]
    return (f"DEF LOOK_{box['name'].upper()} Pose {{ translation {numbers(box['centre'])} "
            f"rotation 0 0 1 {box['yaw']:.6f} children [ {' '.join(parts)} ] }}")


def add_obstacle_looks(supervisor, obstacles):
    """Add the picture of every obstacle to the running world."""
    children = supervisor.getRoot().getField("children")
    for box in obstacles:
        children.importMFNodeFromString(-1, obstacle_look(box))


# ---- ground of the grid city (tracking_city_grid.scenic): picture only ----

# DESIGN CHOICE: block ground by district, so a video shows where the high-rise, mid-rise and low-rise
# quarters are: paved grey, light grey, grass green. The streets stay the world's asphalt floor.
GROUND_COLOURS = {"high": (0.42, 0.43, 0.46), "mid": (0.62, 0.62, 0.58), "low": (0.38, 0.55, 0.30),
                  "sidewalk": (0.80, 0.79, 0.75), "alley": (0.16, 0.16, 0.17)}
GROUND_THICKNESS_M = 0.04
SLAB_THICKNESS_M = {"sidewalk": 0.03, "alley": 0.05}      # the sidewalk lies under the block slab, the alley over it


def ground_look(slab, index):
    """Webots node text for one ground slab: slab = (centre x, centre y, size x, size y, district, "sidewalk" or "alley")."""
    x, y, size_x, size_y, kind = slab
    thickness = SLAB_THICKNESS_M.get(kind, GROUND_THICKNESS_M)
    return (f"DEF LOOK_BLOCK_{index} " +
            box_shape([x, y, thickness / 2], [size_x, size_y, thickness], GROUND_COLOURS[kind], 1))


def add_ground_looks(supervisor, slabs):
    """Add the ground slab of every block to the running world."""
    children = supervisor.getRoot().getField("children")
    for index, slab in enumerate(slabs):
        children.importMFNodeFromString(-1, ground_look(slab, index))
