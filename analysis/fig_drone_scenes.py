"""Sample drone cities, each drawn top-down and in 3D, with the flown path.

Run from the project root:   ./venv/bin/python -m analysis.fig_drone_scenes
Reads:  results/drone/direct/flights/flight_NNN/{scene.json, trace.csv}, results/drone/direct/robustness.csv
Writes: results/figures/drone_city_seed_<seed>.png  (one per sample flight)
"""

import numpy as np
from matplotlib.patches import Polygon
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import as_bool, load_scene, load_trace, read_csv_rows
from analysis.geometry import box_faces, footprint_corners


def box_colour(box, delivery_building, s):
    """Grey for buildings, darker grey for the delivery building, ink for the balcony."""
    if box["name"].startswith("balcony"):
        return s["ink"]
    return s["delivery_building"] if box["name"] == delivery_building else s["building"]


def touch_index(trace):
    """Index of the first sample with a contact on an obstacle, or None."""
    touch = np.flatnonzero(trace["touching_obstacle"])
    return int(touch[0]) if len(touch) else None


def draw_top_down(ax, scene, trace, score, colour, s):
    delivery = score["delivery_building"]
    for box in scene["obstacles"]:
        ax.add_patch(Polygon(footprint_corners(box), closed=True, zorder=2,
                             facecolor=box_colour(box, delivery, s), edgecolor=s["ink_soft"], linewidth=0.8))
        if box["name"].startswith("building"):
            ax.annotate(f"{box['size'][2]:.0f} m", xy=box["centre"][:2], ha="center", va="center",
                        fontsize=s["font_size"] - 2,
                        color="white" if box["name"] == delivery else s["ink"], zorder=3)
    start, goal = scene["drone_start"]["position"], scene["goal"]
    ax.plot([start[0], goal[0]], [start[1], goal[1]], linestyle=(0, (4, 3)), linewidth=1.2,
            color=s["ink_soft"], zorder=4, label="straight line start to goal")
    ax.plot(trace["x"], trace["y"], color=colour, zorder=5, label="flown path")
    ax.plot(start[0], start[1], "o", color=s["ink"], markersize=8, zorder=6, label="start")
    ax.plot(goal[0], goal[1], "*", color=s["ink"], markersize=13, markeredgecolor="white",
            markeredgewidth=0.8, zorder=7, label="goal (1 m above the balcony)")
    index = touch_index(trace)
    if index is not None:
        ax.plot(trace["x"][index], trace["y"][index], "X", color=s["fail"], markersize=11,
                markeredgecolor=s["ink"], markeredgewidth=0.8, zorder=8, label="first touch")
    ax.set_aspect("equal")
    # DESIGN CHOICE: always show the whole 100 m x 100 m block (+-55 m), so
    # the sample cities are drawn at the same scale.
    ax.set_xlim(-55, 55)
    ax.set_ylim(-55, 55)
    ax.grid(True, axis="both")
    plotting.label_axes(ax, "x (east) [m]", "y (north) [m]",
                        "Top-down. Numbers = building height;\ndark grey = delivery building")


def draw_3d(ax, scene, trace, score, colour, s):
    delivery = score["delivery_building"]
    for box in scene["obstacles"]:
        ax.add_collection3d(Poly3DCollection(box_faces(box), facecolor=box_colour(box, delivery, s),
                                             edgecolor=s["ink_soft"], linewidth=0.4, alpha=0.55))
    start, goal = scene["drone_start"]["position"], scene["goal"]
    ax.plot(trace["x"], trace["y"], trace["z"], color=colour, linewidth=2, zorder=10)
    ax.plot([start[0]], [start[1]], [start[2]], "o", color=s["ink"], markersize=7, zorder=11)
    ax.plot([goal[0]], [goal[1]], [goal[2]], "*", color=s["ink"], markersize=12,
            markeredgecolor="white", markeredgewidth=0.8, zorder=12)
    index = touch_index(trace)
    if index is not None:
        ax.plot([trace["x"][index]], [trace["y"][index]], [trace["z"][index]], "X", color=s["fail"],
                markersize=10, markeredgecolor=s["ink"], markeredgewidth=0.8, zorder=13)
    ax.set_xlim(-55, 55)
    ax.set_ylim(-55, 55)
    ax.set_zlim(0, 45)
    # DESIGN CHOICE: true proportions (110 : 110 : 45), so heights are not stretched.
    ax.set_box_aspect((110, 110, 45))
    # DESIGN CHOICE: the camera looks from the side opposite the straight
    # start-to-goal line's normal, i.e. roughly side-on to the route, so the
    # climb, level leg and descent are all visible.
    route_angle = np.degrees(np.arctan2(goal[1] - start[1], goal[0] - start[0]))
    ax.view_init(elev=28, azim=route_angle - 90)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("height [m]")
    ax.set_title("3D view (same symbols)", loc="left")


def scene_figure(config, batch, flight, score):
    scene = load_scene(config, batch, flight)
    trace = load_trace(config, batch, flight)
    satisfied = as_bool(score["satisfied"])
    fig, s = plotting.new_empty_figure(size=(11.5, 6.2))
    colour = s["ok"] if satisfied else s["fail"]
    ax_top = fig.add_subplot(1, 2, 1)
    plotting.clean_axes(ax_top, s)
    ax_3d = fig.add_subplot(1, 2, 2, projection="3d")
    draw_top_down(ax_top, scene, trace, score, colour, s)
    draw_3d(ax_3d, scene, trace, score, colour, s)
    if satisfied:
        outcome = "delivered"
    else:
        where = "the delivery building" if score["hit_group"] == "delivery_building" else "another building"
        outcome = f"crashed into {where} ({score['touched_obstacle']})"
    handles, labels = ax_top.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower left", bbox_to_anchor=(0.03, 0.0), ncol=5,
               fontsize=s["font_size"] - 1)
    fig.suptitle(f"Seed {score['seed']}, direct route: {outcome}.  "
                 f"Robustness {float(score['robustness']):+.2f} m "
                 f"(safety part {float(score['safety']):+.2f} m, reach part {float(score['reach']):+.2f} m)",
                 x=0.01, y=0.99, ha="left", fontsize=s["font_size"] + 1)
    return plotting.save(fig, config, f"drone_city_seed_{score['seed']}.png", s,
                         bottom_space=0.09, top_space=0.05)


def main():
    config = default_config()
    batch = "direct"
    scores = {int(r["flight"]): r for r in read_csv_rows(config["drone_dir"] / batch / "robustness.csv")}
    for flight in config["sample_flights"]:
        print(scene_figure(config, batch, flight, scores[flight]))


if __name__ == "__main__":
    main()
