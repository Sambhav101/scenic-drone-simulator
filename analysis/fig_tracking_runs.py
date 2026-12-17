"""Four baseline tracking runs from above: a city run that passes, a near-crash, a lost target, a road run that passes.

Run from the project root:   ./venv/bin/python -m analysis.fig_tracking_runs
Reads:  results/tracking/baseline/robustness.csv and, for each run in RUNS,
        results/tracking/baseline/runs/run_NNN/{scene.json, trace.csv}
Writes: results/figures/tracking_runs.png

The drone's path is blue where it sees the target (visibility margin s > 0) and
orange where a building hides it. Only the part after the target starts moving is drawn.
"""

import numpy as np
from matplotlib.collections import LineCollection

from analysis import plotting
from analysis.config import default_config
from analysis.data_io import column, read_csv_rows, walking_rows
from analysis.fig_city_maps import draw_city
from drone.scene_io import read_json

# (run number, what it shows, the parts of the rule it must violate for that caption to be true)
RUNS = ((27, "passes", "none"), (15, "slides into a wall", "safety+seen"), (9, "loses the target", "near+seen"),
        (32, "road, passes", "none"))


def draw_run(ax, folder, score, story, s, title=None):
    """One flight from above. title replaces the default "run N: story / rho" heading."""
    scene = read_json(folder / "scene.json")
    rows = walking_rows(folder)
    person = np.column_stack([column(rows, "person_x"), column(rows, "person_y")])
    drone = np.column_stack([column(rows, "drone_x"), column(rows, "drone_y")])
    sees = column(rows, "drone_margin") > 0
    d_o = column(rows, "dist_nearest_building")

    draw_city(ax, scene, s)
    ax.plot(person[:, 0], person[:, 1], color=s["target"], linewidth=1.4, label="target", zorder=4)
    ax.plot(*person[0], "o", color=s["target"], markersize=4, zorder=5)
    segments = np.stack([drone[:-1], drone[1:]], axis=1)
    colours = [s["ok"] if seen else s["fail"] for seen in sees[1:]]
    ax.add_collection(LineCollection(segments, colors=colours, linewidths=2, zorder=4))
    ax.plot(*drone[0], "s", color=s["ok"], markersize=4, zorder=5)
    closest = int(np.argmin(d_o))
    if d_o[closest] < 0.5:
        ax.plot(*drone[closest], "x", color=s["fail"], markersize=9, markeredgewidth=2, zorder=6)
        ax.annotate(f"{d_o[closest]:.2f} m\nfrom wall", xy=drone[closest], xytext=(8, 6), ha="left",
                    textcoords="offset points", fontsize=s["font_size"] - 2, color=s["fail"], zorder=6,
                    bbox={"facecolor": s["surface"], "edgecolor": "none", "pad": 1})

    both = np.vstack([person, drone])
    low, high = both.min(axis=0) - 8, both.max(axis=0) + 8
    centre, half = (low + high) / 2, (high - low).max() / 2
    ax.set_xlim(centre[0] - half, centre[0] + half)
    ax.set_ylim(centre[1] - half, centre[1] + half)
    failed = score["failed_parts"]
    if title is None:
        title = (f"run {scene['run']}: {story}\nrho = {float(score['robustness']):.2f}"
                 + ("" if failed == "none" else f" ({failed})"))
    plotting.label_axes(ax, "x (east) [m]", None, title)


def main():
    config = default_config()
    out_dir = config["results"] / "tracking" / "baseline"
    scores = {row["run"]: row for row in read_csv_rows(out_dir / "robustness.csv")}
    fig, axes, s = plotting.new_figure(1, len(RUNS), size=(3.5 * len(RUNS), 4.0))
    for ax, (run, story, failed_parts) in zip(axes, RUNS):
        name = f"run_{run:03d}"
        # The captions are written by hand: stop if a re-run changed what the run shows.
        if scores[name]["failed_parts"] != failed_parts:
            raise ValueError(f"{name} now fails {scores[name]['failed_parts']!r}, caption expects {failed_parts!r}")
        draw_run(ax, out_dir / "runs" / name, scores[name], story, s)
    axes[0].set_ylabel("y (north) [m]")
    plotting.note(fig, "Green: target path (dot = start). Drone path blue while it sees the target, "
                       "orange while a building hides it (square = start). Numbers: building heights.", s)
    print(plotting.save(fig, config, "tracking_runs.png", s, bottom_space=0.05))


if __name__ == "__main__":
    main()
