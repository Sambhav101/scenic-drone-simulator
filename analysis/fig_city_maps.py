"""Three sampled cities, top-down (report Figure 2).

Run from the project root:   ./venv/bin/python -m analysis.fig_city_maps
Reads:  results/tracking/baseline/runs/run_{000,003,007}/scene.json (random-city layout)
Writes: results/figures/city_maps.png
"""

from matplotlib.patches import Polygon

from analysis import plotting
from analysis.config import default_config
from analysis.geometry import footprint_corners
from drone.scene_io import read_json

RUNS = (0, 3, 7)


def building_boxes(scene):
    """The obstacle boxes that are buildings."""
    return [box for box in scene["obstacles"] if box["name"].startswith("building")]


def draw_city(ax, scene, s):
    for box in building_boxes(scene):
        ax.add_patch(Polygon(footprint_corners(box), closed=True, zorder=2,
                             facecolor=s["building"], edgecolor=s["ink_soft"], linewidth=0.8))
        ax.annotate(f"{box['size'][2]:.0f} m", xy=box["centre"][:2], ha="center", va="center",
                    fontsize=s["font_size"] - 2, color=s["ink"], zorder=3)
    ax.set_aspect("equal")
    # The whole 100 m x 100 m block.
    ax.set_xlim(-55, 55)
    ax.set_ylim(-55, 55)
    ax.grid(True, axis="both")


def main():
    config = default_config()
    fig, axes, s = plotting.new_figure(1, len(RUNS), size=(10, 3.7))
    for ax, run in zip(axes, RUNS):
        scene = read_json(config["results"] / "tracking" / "baseline" / "runs" / f"run_{run:03d}" / "scene.json")
        draw_city(ax, scene, s)
        plotting.label_axes(ax, "x (east) [m]", "y (north) [m]" if ax is axes[0] else None,
                            f"seed {scene['seed']}")
    plotting.note(fig, "Top view; numbers are building heights. Sampled by tracking_city.scenic (layout city).", s)
    print(plotting.save(fig, config, "city_maps.png", s, bottom_space=0.05))


if __name__ == "__main__":
    main()
