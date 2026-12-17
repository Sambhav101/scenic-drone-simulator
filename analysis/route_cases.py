"""Route corner points and the route flip, drawn from the logs of two lead-3.0 flights.

Run from the project root:   PYTHONPATH=. ./venv/bin/python -m analysis.route_cases [figure | anim]
Reads:  results/tracking/<batch>/runs/run_NNN/{controller_input.json, controller.csv, trace.csv, scene.json}
Writes: results/figures/route_cases.png                       (top-down maps and time series)
        results/media/route_<case>_<batch>_run_NNN.{mp4,gif}   (3D animation, 2x real time)

Words used in the report and in these pictures:
  corner point   a node of the planner's visibility graph: a point 1.8 m diagonally outside a building corner.
  route          the shortest chain of straight legs between corner points from the drone to the goal.
  waypoint       the next point of the route, route[1]: the position hold aims at it, and at nothing else.
  route flip     the waypoint alternating between a near corner point and a far one between replans.

Nothing is simulated: the route is recomputed with FollowPlanner.path from the logged drone position and the
logged goal, so it is what the planner computed, drawn again. The logged waypoint is what the drone aimed at.
"""

import math
import sys

import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Polygon as PolygonPatch

from analysis import anim_tracking_3d as base
from analysis import plotting
from analysis.animation import mp4_to_gif, write_mp4
from analysis.config import default_config
from analysis.data_io import column, read_csv_rows
from analysis.geometry import footprint_corners
from drone.follow_planner import FollowPlanner
from drone.scene_io import read_json

CASES = {
    "corner_stop": {
        "batch": "L30", "run": 31, "start_s": 42.0, "end_s": 56.5,
        "title": "Corner-point stop (seed 5001)",
        "moments": [(44.6, "44.6 s: 2.0 m/s, aims at the corner point"),
                    (46.8, "46.8 s: 0.15 m/s, 0.4 m from it"),
                    (49.1, "49.1 s: target lost, 0.6 m/s, goal 13 m away")],
    },
    "route_flip": {
        "batch": "L30_new", "run": 12, "start_s": 44.0, "end_s": 70.0,
        "title": "Route flip (seed 6012)",
        "moments": [(58.0, "58.0 s: aims at the near corner point"),
                    (59.2, "59.2 s: replan, far corner point (11 m)"),
                    (59.6, "59.6 s: replan, straight to the goal"),
                    (60.8, "60.8 s: replan, near corner point again")],
    },
}
NODE_TOLERANCE_M = 0.05      # a waypoint this close to a corner point is that corner point
# 2x real time (the stops last seconds), a closer and higher view than the other 3D videos (the action is 10-20 m wide)
PLAYBACK = {"seconds_per_frame": 0.1, "fps": 20, "view_half_width_m": 13.0, "view_height_m": 12.0, "elevation_deg": 55}


# ---- pure helpers (tested in tests/test_route_cases.py) ----

def node_index(waypoint, nodes, tolerance=NODE_TOLERANCE_M):
    """Index of the corner point the waypoint is, or None when it is the goal or another point."""
    if not nodes:
        return None
    best = min(range(len(nodes)), key=lambda j: math.dist(nodes[j], waypoint))
    return best if math.dist(nodes[best], waypoint) <= tolerance else None


def hidden_spans(times, seen):
    """[(start, end)] of the stretches where seen is False."""
    spans, start = [], None
    for t, flag in zip(times, seen):
        if not flag and start is None:
            start = t
        if flag and start is not None:
            spans.append((start, t))
            start = None
    if start is not None:
        spans.append((start, times[-1]))
    return spans


def waypoint_changes(times, node_ids):
    """Times at which the waypoint changes from one corner point to another point (or back)."""
    return [times[k] for k in range(1, len(times)) if node_ids[k] != node_ids[k - 1]]


# ---- loading ----

def load_case(spec, results):
    folder = results / "tracking" / spec["batch"] / "runs" / f"run_{spec['run']:03d}"
    given = read_json(folder / "controller_input.json")
    planner = FollowPlanner(given["buildings"], given["follow_settings"])
    rows = read_csv_rows(folder / "controller.csv")
    wanted = [r for r in rows if r["goal_x"] != "" and spec["start_s"] <= float(r["controller_time"]) <= spec["end_s"]]
    data = {name: column(wanted, name) for name in ("controller_time", "x", "y", "goal_x", "goal_y", "waypoint_x", "waypoint_y")}
    data["seen"] = column(wanted, "seen") > 0
    # The speed is the slope of the logged position over 0.4 s (the log is a row every 8 ms).
    all_t, all_x, all_y = (column(rows, n) for n in ("controller_time", "x", "y"))
    gap = 25
    speed = np.hypot(all_x[gap:] - all_x[:-gap], all_y[gap:] - all_y[:-gap]) / (all_t[gap:] - all_t[:-gap])
    data["speed"] = np.interp(data["controller_time"], all_t[gap // 2: -(gap - gap // 2)], speed)
    waypoint = np.column_stack([data["waypoint_x"], data["waypoint_y"]])
    data["node_id"] = [node_index(tuple(w), planner.nodes) for w in waypoint]
    data["d_waypoint"] = np.hypot(data["waypoint_x"] - data["x"], data["waypoint_y"] - data["y"])
    data["d_goal"] = np.hypot(data["goal_x"] - data["x"], data["goal_y"] - data["y"])
    return {"folder": folder, "planner": planner, "boxes": given["buildings"], "data": data, "spec": spec, "log": rows}


def route_at(case, k):
    """The route [drone, corner points..., goal] the planner chose at log row k of the case data."""
    d = case["data"]
    return case["planner"].path((d["x"][k], d["y"][k]), (d["goal_x"][k], d["goal_y"][k]))


# ---- static figure ----

def draw_map(ax, case, s):
    d, spec = case["data"], case["spec"]
    for box in case["boxes"]:
        ax.add_patch(PolygonPatch(footprint_corners(box), closed=True, facecolor=s["building"], edgecolor=s["ink_soft"],
                                  linewidth=0.8, zorder=1))
    nodes = np.array(case["planner"].nodes)
    ax.plot(nodes[:, 0], nodes[:, 1], "D", color=s["muted"], markersize=11, zorder=3)
    points = np.column_stack([d["x"], d["y"]]).reshape(-1, 1, 2)
    segments = np.concatenate([points[:-1], points[1:]], axis=1)
    line = LineCollection(segments, array=d["speed"][:-1], cmap="viridis", linewidths=3.5, zorder=5)
    line.set_clim(0, 2.6)
    ax.add_collection(line)
    shown = [(d["x"].min(), d["y"].min()), (d["x"].max(), d["y"].max())]
    key, at_star = [], {}
    for number, (t, label) in enumerate(spec["moments"], start=1):
        k = int(np.argmin(np.abs(d["controller_time"] - t)))
        route = route_at(case, k)
        ax.plot([p[0] for p in route], [p[1] for p in route], "--", color=s["ink"], linewidth=1.1, zorder=4)
        ax.plot(d["goal_x"][k], d["goal_y"][k], "o", markerfacecolor="none", markeredgecolor=s["target"], markeredgewidth=2,
                markersize=11, zorder=6)
        ax.plot(d["waypoint_x"][k], d["waypoint_y"][k], "*", color=s["fail"], markersize=12, markeredgecolor=s["ink"], zorder=7)
        ax.plot(d["x"][k], d["y"][k], "o", color=s["drone"], markersize=7, markeredgecolor=s["ink"], zorder=8)
        at_star.setdefault((round(d["waypoint_x"][k], 1), round(d["waypoint_y"][k], 1)), []).append(str(number))
        shown += [(d["goal_x"][k], d["goal_y"][k]), (d["waypoint_x"][k], d["waypoint_y"][k])]
        key.append(f"{number}  {label}")
    for star, numbers in at_star.items():       # the number of each moment sits on its waypoint
        ax.annotate(",".join(numbers), star, xytext=(9, 7), textcoords="offset points", fontsize=s["font_size"] + 1,
                    fontweight="bold", color=s["ink"], zorder=9)
    for node in nodes:      # keep the corner points next to the action in view
        if min(math.dist(node, p) for p in shown) < 12:
            shown.append(tuple(node))
    xs, ys = zip(*shown)
    pad = 4
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_aspect("equal")
    ax.text(0.02, 0.02, "\n".join(key), transform=ax.transAxes, va="bottom", fontsize=s["font_size"] - 2, zorder=10,
            bbox={"facecolor": "white", "edgecolor": s["axis"], "alpha": 0.92, "pad": 3})
    plotting.label_axes(ax, "x [m]", "y [m]", spec["title"])
    return line


def draw_series(speed_ax, dist_ax, case, s):
    d = case["data"]
    t = d["controller_time"]
    for ax in (speed_ax, dist_ax):
        for start, end in hidden_spans(t, d["seen"]):
            ax.axvspan(start, end, color=s["fail"], alpha=0.15, linewidth=0)
    for time in waypoint_changes(t, d["node_id"]):
        dist_ax.axvline(time, color=s["ink_soft"], linewidth=0.6, alpha=0.6)
    speed_ax.plot(t, d["speed"], color=s["drone"], linewidth=1.6)
    dist_ax.plot(t, d["d_goal"], color=s["muted"], linewidth=1.4, label="to the goal")
    dist_ax.plot(t, d["d_waypoint"], color=s["ink"], linewidth=1.6, label="to the waypoint")
    plotting.label_axes(speed_ax, None, "drone speed [m/s]")
    plotting.label_axes(dist_ax, "time [s]", "distance [m]")
    dist_ax.legend(loc="upper left", frameon=False, fontsize=s["font_size"] - 2)
    speed_ax.text(0.99, 0.93, "orange band: target hidden", transform=speed_ax.transAxes, ha="right", va="top",
                  fontsize=s["font_size"] - 2, color=s["fail"])


def make_figure(config):
    s = plotting.apply_style()
    fig = plotting.plt.figure(figsize=(11.5, 9.2))
    grid = fig.add_gridspec(2, 2, width_ratios=[1.3, 1], hspace=0.3, wspace=0.22, left=0.06, right=0.97, top=0.96, bottom=0.17)
    line = None
    for row, spec in enumerate(CASES.values()):
        case = load_case(spec, config["results"])
        line = draw_map(fig.add_subplot(grid[row, 0]), case, s)
        inner = grid[row, 1].subgridspec(2, 1, hspace=0.12)
        speed_ax = fig.add_subplot(inner[0])
        dist_ax = fig.add_subplot(inner[1], sharex=speed_ax)
        draw_series(speed_ax, dist_ax, case, s)
        plotting.plt.setp(speed_ax.get_xticklabels(), visible=False)
    fig.colorbar(line, cax=fig.add_axes([0.08, 0.095, 0.3, 0.012]), orientation="horizontal", label="drone speed on the path [m/s]")
    plotting.note(fig, "Grey diamonds: corner points (1.8 m outside a building corner). Numbers: the moments listed on each map, at their waypoint. At each "
                       "moment: purple dot = drone, dashed = the route the planner chose, orange star = waypoint (the only point the "
                       "drone aims at), green ring = goal (where the lead puts it relative to the target).\n"
                       "Top: lead-3.0 flight, seed 5001. Bottom: seed 6012. Orange bands: the target is hidden. Vertical lines: the "
                       "waypoint changes between a corner point and another point. Source: logged flights.", s)
    path = config["figures_dir"] / "route_cases.png"
    config["figures_dir"].mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=s["dpi"])
    plotting.plt.close(fig)
    return path


# ---- 3D animation ----

def build_case_animation(case, score, settings):
    """The 3D scene of anim_tracking_3d plus the corner points, the route, the waypoint and the speed."""
    fig, draw_base, rows, run = base.build_animation(case["folder"], read_json(case["folder"] / "scene.json"), score, settings)
    s = plotting.style()
    ax = fig.axes[0]
    d, planner = case["data"], case["planner"]
    log = case["log"]
    clock = column(log, "controller_time")
    # The base animation's clock is the 2D text at the top left (empty until its first frame is drawn).
    time_text = next(text for text in ax.texts if text.get_position() == (0.02, 0.97))
    node_plot, = ax.plot([], [], [], "D", color=s["muted"], markersize=5, zorder=6)
    route_plot, = ax.plot([], [], [], "--", color=s["ink"], linewidth=1.6, zorder=26)
    waypoint_plot, = ax.plot([], [], [], "*", color=s["fail"], markersize=16, markeredgecolor=s["ink"], zorder=27)
    aim_plot, = ax.plot([], [], [], ":", color=s["fail"], linewidth=1.6, zorder=26)
    shadow_plot, = ax.plot([], [], [], "-", color=s["muted"], linewidth=1, zorder=18)
    goal_plot, = ax.plot([], [], [], "o", markerfacecolor="none", markeredgecolor=s["target"], markeredgewidth=2.5, markersize=13, zorder=26)
    plotting.note(fig, "Grey diamonds: corner points. Orange star: the waypoint (dotted line to it). Dashed: planned route. "
                       "Green ring: goal. On the ground; buildings cut at 12 m.", s)
    fig.texts[-1].set_position((0.01, 0.07))
    fig.subplots_adjust(bottom=0.12)
    labels = {key: ax.text2D(0.02, y, "", transform=ax.transAxes, fontsize=s["font_size"], family="monospace")
              for key, y in (("speed", 0.81), ("aim", 0.77))}
    nodes = np.array(planner.nodes)
    ground = 0.15

    def draw_frame(n):
        draw_base(n)
        row = rows[min(n, len(rows) - 1)]
        k = min(max(int(np.searchsorted(clock, run["webots_time"][row], side="right")) - 1, 0), len(log) - 1)
        entry = log[k]
        time_text.set_text(f"flight t = {clock[k]:5.1f} s")
        x, y, z = float(entry["x"]), float(entry["y"]), float(entry["z"])
        xlim, ylim = ax.get_xlim(), ax.get_ylim()
        inside = nodes[(nodes[:, 0] > xlim[0]) & (nodes[:, 0] < xlim[1]) & (nodes[:, 1] > ylim[0]) & (nodes[:, 1] < ylim[1])]
        node_plot.set_data_3d(inside[:, 0], inside[:, 1], np.full(len(inside), ground))
        shadow_plot.set_data_3d([x, x], [y, y], [0, z])
        if entry["goal_x"] == "":
            return
        waypoint = (float(entry["waypoint_x"]), float(entry["waypoint_y"]))
        goal = (float(entry["goal_x"]), float(entry["goal_y"]))
        route = planner.path((x, y), goal)
        route_plot.set_data_3d([p[0] for p in route], [p[1] for p in route], [ground] * len(route))
        waypoint_plot.set_data_3d([waypoint[0]], [waypoint[1]], [ground])
        goal_plot.set_data_3d([goal[0]], [goal[1]], [ground])
        aim_plot.set_data_3d([x, waypoint[0]], [y, waypoint[1]], [ground, ground])
        found = node_index(waypoint, planner.nodes)
        speed = float(np.interp(clock[k], d["controller_time"], d["speed"])) if clock[k] >= d["controller_time"][0] else 0.0
        labels["speed"].set_text(f"drone speed   {speed:4.2f} m/s")
        labels["aim"].set_text(f"waypoint is   {'a corner point' if found is not None else 'the goal'}, "
                               f"{math.dist((x, y), waypoint):4.1f} m away")

    return fig, draw_frame, rows, run


def make_animation(name, config):
    spec = CASES[name]
    case = load_case(spec, config["results"])
    scores = {row["run"]: row for row in read_csv_rows(config["results"] / "tracking" / spec["batch"] / "robustness.csv")}
    settings = {**base.animation_settings(), **PLAYBACK}
    fig, draw_frame, rows, run = build_case_animation(case, scores[f"run_{spec['run']:03d}"], settings)
    # Only the part of the flight that shows the case; the first frame of the window is the first drawn.
    times = run["webots_time"][rows]
    window = np.flatnonzero((times >= spec["start_s"]) & (times <= spec["end_s"]))
    first, count = int(window[0]), len(window)
    out = config["media_dir"] / f"route_{name}_{spec['batch']}_run_{spec['run']:03d}.mp4"
    write_mp4(fig, out, count + settings["hold_end_s"] * settings["fps"], lambda n: draw_frame(first + min(n, count - 1)),
              settings["fps"])
    return out, mp4_to_gif(out, settings["gif_width_px"])


def main():
    config = default_config()
    what = sys.argv[1] if len(sys.argv) > 1 else "figure"
    if what == "figure":
        print(make_figure(config))
    elif what == "anim":
        for name in (sys.argv[2:] or CASES):
            print(*make_animation(name, config))
    else:
        raise SystemExit("usage: python -m analysis.route_cases [figure | anim [corner_stop route_flip]]")


if __name__ == "__main__":
    main()
