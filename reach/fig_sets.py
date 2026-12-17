"""Figure of the reachable position sets (zonotopes) around one Follow -> Reacquire switch.

For one switch of the baseline (default: run 6 at 52.8 s, a real wall approach to 0.16 m) it draws, from above:
  * the building with its 0.5 m danger zone,
  * the drone's real path (from 1 s before the switch to its first wall contact) and its real position at that time,
  * the sound position set of the grey-box model (with the disturbance bound W, as in reach/greybox_reach.py) at 0, 1, 2 and 3 s
    after the logged switch, one panel per time, in one common frame.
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
PANEL_SECONDS = (0.0, 1.0, 2.0, 3.0)
SET_COLOUR = "#2a78d6"
DANGER_COLOUR = "#eb6834"
DANGER_TEXT = "#b4400f"
OK_TEXT = "#1f6f4a"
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


def reaches_danger_zone(vertices, foot, margin=MARGIN_M):
    """True if the position set comes closer than `margin` to the building."""
    return Polygon(vertices).distance(Polygon(foot)) < margin


def draw_panel(ax, case, t, vertices, s, limits):
    """One snapshot: the building, its 0.5 m danger zone, the position set at time t, the drone (path so far)."""
    for foot in case.feet:
        zone = Polygon(foot).buffer(MARGIN_M, join_style=2)
        ax.add_patch(PolygonPatch(np.array(zone.exterior.coords), closed=True, facecolor=DANGER_COLOUR, alpha=0.35,
                                  edgecolor="none", zorder=1))
        ax.add_patch(PolygonPatch(foot, closed=True, facecolor=s["building"], edgecolor=s["ink_soft"], linewidth=1.0, zorder=2))
    ax.add_patch(PolygonPatch(vertices, closed=True, facecolor=SET_COLOUR, alpha=0.40, edgecolor=SET_COLOUR, linewidth=2.0, zorder=3))
    row = case.j_sw + int(round(t / gr.DT))
    touched = row >= case.contact_row
    here = case.real_p[min(row, case.contact_row, len(case.real_p) - 1)]
    start = case.j_sw - int(SECONDS_BEFORE_SWITCH_SHOWN / gr.DT)
    trail = case.real_p[start:min(row, case.contact_row, len(case.real_p) - 1) + 1]
    ax.plot(trail[:, 0], trail[:, 1], color=s["ink"], linewidth=1.2, zorder=4)
    ax.plot(*here, "X" if touched else "o", color=s["ink"], markersize=11 if touched else 9, markeredgecolor="white", zorder=5)
    unsafe = any(reaches_danger_zone(vertices, foot) for foot in case.feet)
    when = "switch happens" if t == 0 else f"{t:.0f} s later"
    ax.set_title(f"{when}", fontsize=s["font_size"] + 1, fontweight="bold", loc="left")
    ax.text(0.02, 0.03, "set reaches the danger zone:\ncannot prove safe" if unsafe else "set is clear of the wall",
            transform=ax.transAxes, va="bottom", fontsize=s["font_size"] - 1, color=DANGER_TEXT if unsafe else OK_TEXT, zorder=6,
            bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.85, "pad": 2})
    if touched:
        ax.text(0.02, 0.17, "the real drone has touched the wall", transform=ax.transAxes, fontsize=s["font_size"] - 2,
                color=s["ink"], bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.85, "pad": 2}, zorder=6)
    ax.set_xlim(*limits[0])
    ax.set_ylim(*limits[1])
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ax.spines.values():
        side.set_color(s["axis"])


def figure_limits(case, polygons, pad=0.8):
    start = case.j_sw - int(SECONDS_BEFORE_SWITCH_SHOWN / gr.DT)
    points = np.vstack([case.real_p[start:min(case.contact_row, len(case.real_p) - 1) + 1], *polygons.values()])
    low, high = points.min(axis=0) - pad, points.max(axis=0) + pad
    return (low[0], high[0]), (low[1], high[1])


def make_figure(config, run=6, walk_time=52.8):
    model = gb.load()
    cases, _ = gr.load_cases(model)
    case = next(c for c in cases if c.run == run and abs(c.walk_time - walk_time) < 0.2)
    polygons = set_polygons(model, case, model.w_corr, PANEL_SECONDS)
    s = plotting.apply_style()
    fig, axes = plotting.plt.subplots(1, len(PANEL_SECONDS), figsize=(13, 4.6))
    limits = figure_limits(case, polygons)
    for ax, t in zip(axes, PANEL_SECONDS):
        draw_panel(ax, case, t, polygons[t], s, limits)
    fig.suptitle("Where could the drone be after the switch? The blue shape holds every position the model allows", x=0.01, ha="left",
                 fontsize=s["font_size"] + 2)
    plotting.note(fig, f"Baseline run {run}, seen from above; the same frame in every panel. Grey: a building. Red band: closer than 0.5 m to it "
                       "(the safety rule). Blue: all positions the drone's model allows, given small unknowns in the start and in the drone's "
                       "response (a 'zonotope'); black dot: where the drone really was. "
                       f"The shape grows with time; once it touches the red band we cannot prove the drone stays safe. "
                       f"Here the real drone touched the wall {(case.contact_row - case.j_sw) * gr.DT:.1f} s after the switch. "
                       "The model has no walls, so late shapes overlap the building.", s)
    return plotting.save(fig, config, "reach_zonotope_sets.png", s, bottom_space=0.14, top_space=0.05)


def main(argv):
    run, walk_time = (int(argv[0]), float(argv[1])) if len(argv) >= 2 else (6, 52.8)
    print(make_figure(default_config(), run, walk_time))


if __name__ == "__main__":
    main(sys.argv[1:])
