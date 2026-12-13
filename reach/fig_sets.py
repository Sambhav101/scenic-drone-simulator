"""Figure of the reachable position sets (zonotopes) around one Follow -> Reacquire switch.

For one switch of the baseline (default: run 6 at 52.8 s, a real wall approach to 0.16 m) it draws, from above:
  * the buildings, with the 0.5 m safety margin outlined,
  * the path the drone really flew (from 1 s before the switch to its first wall contact),
  * the sound position sets of the grey-box model 0, 1, 2, 3 and 4 s after the logged switch, for two cases:
    left with the disturbance bound W (what reach/greybox_reach.py uses for its proofs), right with no disturbance (e = 0).
The sets are for the MODEL, not for Webots; the Reacquire setpoint schedule is the logged routed waypoint.

Run:  python -m reach.fig_sets [run walk_time_s]      writes results/reach/zonotope_sets.png
"""

import sys

import numpy as np
from matplotlib.patches import Polygon as PolygonPatch
from shapely.geometry import Polygon

from analysis import plotting
from analysis.config import default_config
from reach import greybox as gb
from reach import greybox_reach as gr
from reach import switches as sw
from reach.zonotope import Zonotope

SECONDS_AFTER_SWITCH = (0.0, 1.0, 2.0, 3.0, 4.0)
SECONDS_BEFORE_SWITCH_SHOWN = 1.0
MARGIN_M = gr.CLEAR_MIN_M          # the 0.5 m rule


def set_polygons(model, case, w, seconds=SECONDS_AFTER_SWITCH, routed=True):
    """{seconds after the logged switch: vertices (k, 2) of the position set}, the set the sound analysis holds then.

    w: disturbance bound (2,); zeros gives the e = 0 sets. The initial set is the one of the analysis (2 s before the switch).
    """
    schedule = sw.schedule(case, 0, None, dt=gr.DT, routed=routed)
    c, G = gr.initial_set(case, w)
    wanted = {case.j_sw + int(round(t / gr.DT)): t for t in seconds}
    polygons = {}
    for k, ck, Gk in gr.reach_branch(model, case, c, G, schedule, 0):
        if k in wanted:
            polygons[wanted[k]] = Zonotope(ck[:2], Gk[:2]).vertices_2d()
    return polygons


def real_path(case):
    """(positions from SECONDS_BEFORE_SWITCH_SHOWN before the switch to the first contact or the end, contact xy or None)."""
    start = case.j_sw - int(SECONDS_BEFORE_SWITCH_SHOWN / gr.DT)
    end = min(case.contact_row, len(case.real_p) - 1)
    contact = case.real_p[end] if case.contact_row < len(case.real_p) else None
    return case.real_p[start:end + 1], contact


def draw_panel(ax, case, polygons, title, s, limits):
    for foot in case.feet:
        ax.add_patch(PolygonPatch(foot, closed=True, facecolor=s["building"], edgecolor=s["ink_soft"], linewidth=0.8, zorder=1))
        margin = Polygon(foot).buffer(MARGIN_M, join_style=2)
        ax.plot(*margin.exterior.xy, color=s["fail"], linewidth=1.0, linestyle="--", zorder=2)
    colours = plotting.plt.cm.viridis(np.linspace(0.05, 0.85, len(polygons)))
    for (t, vertices), colour in zip(sorted(polygons.items()), colours):
        ax.add_patch(PolygonPatch(vertices, closed=True, facecolor=colour, alpha=0.30, edgecolor=colour, linewidth=1.6, zorder=3,
                                  label=f"{t:.0f} s after the switch"))
    path, contact = real_path(case)
    ax.plot(path[:, 0], path[:, 1], color=s["ink"], linewidth=1.6, zorder=5, label="path really flown")
    ax.plot(*case.real_p[case.j_sw], "o", color="white", markeredgecolor=s["ink"], markersize=7, zorder=6, label="logged switch")
    if contact is not None:
        ax.plot(*contact, "X", color=s["fail"], markersize=10, markeredgecolor="white", zorder=7, label="first wall contact")
    ax.set_xlim(*limits[0])
    ax.set_ylim(*limits[1])
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=s["font_size"])
    ax.grid(color=s["grid"], linewidth=0.6)
    ax.tick_params(labelsize=s["font_size"] - 2)


def figure_limits(case, polygon_sets, pad=1.0):
    points = [case.real_p[case.j_sw - int(SECONDS_BEFORE_SWITCH_SHOWN / gr.DT):min(case.contact_row, len(case.real_p) - 1) + 1]]
    points += [v for polygons in polygon_sets for v in polygons.values()]
    points = np.vstack(points)
    low, high = points.min(axis=0) - pad, points.max(axis=0) + pad
    return (low[0], high[0]), (low[1], high[1])


def make_figure(config, run=6, walk_time=52.8):
    model = gb.load()
    cases, _ = gr.load_cases(model)
    case = next(c for c in cases if c.run == run and abs(c.walk_time - walk_time) < 0.2)
    with_w = set_polygons(model, case, model.w_corr)
    without = set_polygons(model, case, np.zeros(2))
    s = plotting.apply_style()
    fig, axes = plotting.plt.subplots(1, 2, figsize=(11, 5.2))
    limits = figure_limits(case, (with_w,))
    draw_panel(axes[0], case, with_w, "Sound sets with the disturbance bound W (what the proofs use)", s, limits)
    draw_panel(axes[1], case, without, "Sound sets with no disturbance (e = 0)", s, limits)
    axes[1].legend(loc="lower right", fontsize=s["font_size"] - 3, framealpha=0.9)
    contact_s = (case.contact_row - case.j_sw) * gr.DT
    plotting.note(fig, f"Baseline run {run}, switch at {walk_time:.1f} s, from above (metres). The sets are the grey-box model's, not Webots'. "
                       f"Dashed orange: 0.5 m from the building. The drone really touched the wall {contact_s:.1f} s after the switch "
                       f"(closest approach {case.real_min:.2f} m). The model has no walls, so its sets pass through the building. "
                       "A switch is proven safe only if no set ever reaches the dashed line: with W the sets grow to several metres and "
                       "reach it by 2 s; with e = 0 they stay small but also reach the line by 2 s. Neither case proves safety here.", s)
    return plotting.save(fig, config, "reach_zonotope_sets.png", s, bottom_space=0.09)


def main(argv):
    run, walk_time = (int(argv[0]), float(argv[1])) if len(argv) >= 2 else (6, 52.8)
    print(make_figure(default_config(), run, walk_time))


if __name__ == "__main__":
    main(sys.argv[1:])
