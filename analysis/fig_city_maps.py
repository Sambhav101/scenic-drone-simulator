"""Three sampled cities, top-down, buildings only (no balcony, start or path).

Run from the project root:   ./venv/bin/python -m analysis.fig_city_maps
Reads:  results/drone/direct/flights/flight_{000,003,007}/scene.json
Writes: results/figures/city_maps.png

The scenes were sampled by the existing generator (city_drone.scenic); only the
buildings are drawn, because the tracking study uses the same city without the
balcony.
"""

from matplotlib.patches import Polygon

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import load_scene
from analysis.geometry import footprint_corners

FLIGHTS = (0, 3, 7)


def building_boxes(scene):
    """The obstacle boxes that are buildings (the balcony slab is left out)."""
    return [box for box in scene["obstacles"] if box["name"].startswith("building")]


def draw_city(ax, scene, s):
    for box in building_boxes(scene):
        ax.add_patch(Polygon(footprint_corners(box), closed=True, zorder=2,
                             facecolor=s["building"], edgecolor=s["ink_soft"], linewidth=0.8))
        ax.annotate(f"{box['size'][2]:.0f} m", xy=box["centre"][:2], ha="center", va="center",
                    fontsize=s["font_size"] - 2, color=s["ink"], zorder=3)
    ax.set_aspect("equal")
    # Same scale as the other city figures: the whole 100 m x 100 m block.
    ax.set_xlim(-55, 55)
    ax.set_ylim(-55, 55)
    ax.grid(True, axis="both")


def main():
    config = default_config()
    fig, axes, s = plotting.new_figure(1, len(FLIGHTS), size=(10, 3.7))
    for ax, flight in zip(axes, FLIGHTS):
        scene = load_scene(config, "direct", flight)
        draw_city(ax, scene, s)
        plotting.label_axes(ax, "x (east) [m]", "y (north) [m]" if ax is axes[0] else None,
                            f"seed {scene['seed']}")
    plotting.note(fig, "Top view; numbers are building heights. Sampled by city_drone.scenic.", s)
    print(plotting.save(fig, config, "city_maps.png", s, bottom_space=0.05))


if __name__ == "__main__":
    main()
