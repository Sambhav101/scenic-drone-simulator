"""The grid city, top-down and in 3D: sampled scenes of tracking_city_grid.scenic with their walks.

Run from the project root:   PYTHONPATH=. ./venv/bin/python -m analysis.fig_city_grid [seed ...]
(sampled with Scenic and walked with drone/walk.py, no Webots; default seeds: 9100 9210 9320 9430, one per walk style)
Writes: results/figures/city_grid_maps.png   top-down maps: block ground by district, buildings shaded by height,
                                              the walk (blue) from its start, the drone's start (purple)
        results/figures/city_grid_3d.png     one scene in 3D
"""

import functools
import sys

import matplotlib.patheffects as effects
import numpy as np
import scenic
from matplotlib.patches import Polygon as PolygonPatch, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from analysis import plotting
from analysis.config import default_config
from analysis.geometry import footprint_corners
from drone import city_grid as grid
from drone.city_grid import ground_slabs
from drone.looks import GROUND_COLOURS, SLAB_THICKNESS_M
from drone.scene_io import sample_scene, scene_to_dict
from drone.walk import default_walk_settings, generate_walk

DEFAULT_SEEDS = (9100, 9210, 9320, 9430)
HEIGHT_COLOURS = ((7, "#d9b38c"), (22, "#c3c2b7"), (1e9, "#8c93a3"))     # low, mid, high
STREET_COLOUR = "#4a4a4a"


def height_colour(height):
    return next(colour for limit, colour in HEIGHT_COLOURS if height <= limit)


@functools.lru_cache(maxsize=None)
def sample(seed, style=None):
    """(scene data, walk) of one city scene; the walk style defaults to the one the scene drew."""
    scenario = scenic.scenarioFromFile(str(default_config()["root"] / "tracking_city_grid.scenic"), params={"stepCallback": None})
    scene, _, _ = sample_scene(scenario, seed, 20000)
    data = scene_to_dict(scene)
    settings = {**default_walk_settings(), **grid.WALK_SETTINGS, "style": style or scene.params["walkStyle"]}
    walk = generate_walk(data["obstacles"], data["drone_start"]["position"], float(scene.params["walkSpeed"]),
                         int(scene.params["walkSeed"]), settings)
    return {**data, "city": scene.params["cityLayout"], "style": settings["style"], "speed": float(scene.params["walkSpeed"])}, walk


WALK_COLOUR = "#ff3b8d"      # bright pink: no building, street or ground colour in the picture is close to it


def slab_colour(kind):
    """Picture colour of a ground slab (alleys are drawn as the street colour)."""
    return STREET_COLOUR if kind == "alley" else tuple(GROUND_COLOURS[kind])


def draw_walk(ax, points):
    """The target's path: a thick line with a white halo, an arrow every 15 m of walking, a start dot and an end cross."""
    halo = [effects.withStroke(linewidth=6.5, foreground="white")]
    ax.plot(points[:, 0], points[:, 1], color=WALK_COLOUR, linewidth=3, path_effects=halo, zorder=4, solid_capstyle="round")
    steps = np.hypot(*np.diff(points, axis=0).T)
    along = np.concatenate([[0.0], np.cumsum(steps)])
    for distance in np.arange(7.5, along[-1], 15.0):
        k = max(int(np.searchsorted(along, distance)), 1)
        a, b = points[k - 1], points[k]
        if np.hypot(*(b - a)) < 1e-6:
            continue
        mid = a + (b - a) * min(max((distance - along[k - 1]) / (along[k] - along[k - 1]), 0.0), 1.0)
        direction = (b - a) / np.hypot(*(b - a))
        ax.annotate("", xy=mid + direction * 1.5, xytext=mid - direction * 1.5, zorder=4.5,
                    arrowprops={"arrowstyle": "-|>", "color": WALK_COLOUR, "mutation_scale": 14,
                                "shrinkA": 0, "shrinkB": 0, "linewidth": 0})
    ax.plot(*points[0], "o", color="white", markersize=11, markeredgecolor=WALK_COLOUR, markeredgewidth=3, zorder=5)
    ax.plot(*points[-1], "X", color=WALK_COLOUR, markersize=11, markeredgecolor="white", markeredgewidth=1.5, zorder=5)


def draw_top_down(ax, data, walk, s, title):
    half = grid.CITY_SIZE_M / 2
    ax.add_patch(Rectangle((-half, -half), 2 * half, 2 * half, facecolor=STREET_COLOUR, edgecolor="none", zorder=0))
    for x, y, size_x, size_y, kind in ground_slabs(data["city"]):
        ax.add_patch(Rectangle((x - size_x / 2, y - size_y / 2), size_x, size_y, edgecolor="none", facecolor=slab_colour(kind),
                               zorder=1 + SLAB_THICKNESS_M.get(kind, 0.04)))
    for box in data["obstacles"]:
        ax.add_patch(PolygonPatch(footprint_corners(box), closed=True, zorder=2, facecolor=height_colour(box["size"][2]),
                                  edgecolor=s["ink_soft"], linewidth=0.5))
    draw_walk(ax, walk.waypoints)
    start = data["drone_start"]["position"]
    ax.plot(start[0], start[1], "s", color=s["drone"], markersize=7, markeredgecolor="white", zorder=5)
    ax.set_aspect("equal")
    ax.set_xlim(-half, half)
    ax.set_ylim(-half, half)
    shares = data["city"]["districts"]
    ax.set_title(f"{title}\n{data['style']} walk, {data['speed']:.1f} m/s; high/mid/low blocks {shares['high']}/{shares['mid']}/{shares['low']}, {data['city']['alleys']} alleys",
                 fontsize=s["font_size"] - 1)
    ax.set_xticks([])
    ax.set_yticks([])


def make_maps(config, seeds):
    s = plotting.apply_style()
    fig, axes = plotting.plt.subplots(1, len(seeds), figsize=(4.1 * len(seeds), 4.6))
    for ax, seed in zip(np.atleast_1d(axes), seeds):
        data, walk = sample(seed)
        draw_top_down(ax, data, walk, s, f"seed {seed}")
    plotting.note(fig, "Pink line with arrows: the target's walk (ring: start, cross: end); purple square: the drone's start. Block ground: dark grey = high-rise "
                       "(22-45 m), light grey = mid-rise (10-22 m), green = low-rise (3-7 m); buildings are shaded the same way "
                       "(blue-grey, grey, tan). Dark grey: streets and alleys (3-6 m, through about 60% of the blocks); light grey rim round every block: the 2 m sidewalk.", s)
    return plotting.save(fig, config, "city_grid_maps.png", s, bottom_space=0.06)


def make_3d(config, seed):
    s = plotting.apply_style()
    data, walk = sample(seed)
    fig = plotting.plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(1, 1, 1, projection="3d", computed_zorder=False)
    half = grid.CITY_SIZE_M / 2
    ax.add_collection3d(Poly3DCollection([[(-half, -half, 0), (half, -half, 0), (half, half, 0), (-half, half, 0)]],
                                         facecolor=STREET_COLOUR, edgecolor="none"))
    for x, y, size_x, size_y, kind in ground_slabs(data["city"]):
        z = 0.05 + SLAB_THICKNESS_M.get(kind, 0.04)
        colour = slab_colour(kind)
        ax.add_collection3d(Poly3DCollection([[(x - size_x / 2, y - size_y / 2, z), (x + size_x / 2, y - size_y / 2, z),
                                               (x + size_x / 2, y + size_y / 2, z), (x - size_x / 2, y + size_y / 2, z)]],
                                             facecolor=colour, edgecolor="none"))
    for box in data["obstacles"]:
        corners = footprint_corners(box)
        height = box["size"][2]
        faces = [[(x, y, height) for x, y in corners]] + [
            [(*corners[k], 0), (*corners[(k + 1) % 4], 0), (*corners[(k + 1) % 4], height), (*corners[k], height)] for k in range(4)]
        ax.add_collection3d(Poly3DCollection(faces, facecolor=height_colour(height), edgecolor=s["ink_soft"], linewidth=0.4, alpha=0.95))
    ax.plot(walk.waypoints[:, 0], walk.waypoints[:, 1], np.full(len(walk.waypoints), 0.3), color="white", linewidth=6, zorder=10)
    ax.plot(walk.waypoints[:, 0], walk.waypoints[:, 1], np.full(len(walk.waypoints), 0.35), color=WALK_COLOUR, linewidth=3, zorder=11)
    ax.plot(*walk.waypoints[0], 0.35, "o", color="white", markeredgecolor=WALK_COLOUR, markeredgewidth=2.5, markersize=9, zorder=12)
    ax.plot(*walk.waypoints[-1], 0.35, "X", color=WALK_COLOUR, markeredgecolor="white", markersize=9, zorder=12)
    ax.set_xlim(-half, half)
    ax.set_ylim(-half, half)
    ax.set_zlim(0, 120)
    ax.set_box_aspect((1, 1, 0.45))
    ax.view_init(elev=38, azim=-62)
    ax.set_axis_off()
    fig.suptitle(f"Grid city, seed {seed}: {data['city']['districts']} blocks, target's walk in pink", x=0.02, ha="left")
    return plotting.save(fig, config, "city_grid_3d.png", s)


def main():
    config = default_config()
    seeds = [int(a) for a in sys.argv[1:]] or list(DEFAULT_SEEDS)
    print(make_maps(config, seeds))
    print(make_3d(config, seeds[0]))


if __name__ == "__main__":
    main()
