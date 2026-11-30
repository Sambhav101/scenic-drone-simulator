"""Animated 3D view of a target-tracking run, drawn from the logs.

Run from the project root:   ./venv/bin/python -m analysis.anim_tracking_3d [batch] [run numbers...]
Reads:  results/tracking/<batch>/runs/run_NNN/{scene.json, trace.csv, controller.csv}, robustness.csv
        (batch default: baseline_contacts, the baseline re-flown with contact logging)
Writes: results/media/tracking_3d_<batch>_run_NNN.mp4 and .gif (default runs: 27, 15, 9)

In the style of AeroBench's anim3d (github.com/stanleybak/AeroBenchVVPython): the view
window follows the action, the vehicle is a small 3D model with a trail, and text shows
the time, the controller's mode and the signals. Here the text is the hybrid automaton
of the report: mode (Follow / Reacquire), hidden-time clock c (limit 5 s) and the three
signals of the rule (d_o, d_h, s). The line of sight from the drone to the target's sight
point is solid while it is visible and dashed while a building hides it.
When the drone comes closer than 0.5 m to a building, that building and the drone turn
red, a red line shows the distance to the wall, and the video slows to real time around
the closest approach, which stays marked with a red X.

No simulator is run. The drone's heading is not logged, so the model points along its
direction of travel; it is drawn 8 times its real size so it can be seen.
"""

import sys

import numpy as np
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection
from shapely.geometry import Polygon, box as square

from analysis import plotting
from analysis.animation import frame_rows, mp4_to_gif, write_mp4
from analysis.config import default_config
from analysis.data_io import column, read_csv_rows, walking_rows
from analysis.geometry import footprint_corners
from drone.geometry import closest_point_on_box, nearest_obstacle
from drone.scene_io import read_json
from stl_robustness import TRACKING_MAX_DISTANCE_M, TRACKING_MAX_HIDDEN_S, TRACKING_SAFE_MARGIN_M

DEFAULT_BATCH = "baseline_contacts"
DEFAULT_RUNS = (27, 15, 9)


def animation_settings():
    return {
        # DESIGN CHOICE: one frame per 1/5 s, played at 20 frames/s -> 4x real speed,
        # the same speed as the Webots videos.
        "seconds_per_frame": 0.2,
        "fps": 20,
        "hold_end_s": 2,
        "view_half_width_m": 22.0,     # the window shows 44 m x 44 m around the action
        "view_height_m": 40.0,
        "elevation_deg": 28,
        # DESIGN CHOICE: a fixed view per run (AeroBench's default; its chase view is optional),
        # looking from behind the target's overall direction of travel (path start -> end).
        # A view that turned with the drone swung round at every corner.
        "trail_s": 12.0,
        "model_scale": 8.0,            # drone drawn 8x life size
        "person_height_m": 1.8,
        # DESIGN CHOICE: if the drone breaks the 0.5 m rule, the video slows to real time from
        # 2 s before to 1 s after its closest approach and holds that moment for 1.5 s.
        "slow_before_s": 2.0,
        "slow_after_s": 1.0,
        "slow_seconds_per_frame": 0.05,
        "hold_closest_s": 1.5,
        "gif_width_px": 640,
    }


# ---- pure helpers (tested in tests/test_anim_tracking.py) ----

def hidden_clock(times, visible):
    """c(t): seconds the target has been hidden without a break (0 while visible)."""
    clock = np.zeros(len(times))
    for k in range(1, len(times)):
        clock[k] = 0.0 if visible[k] else clock[k - 1] + (times[k] - times[k - 1])
    return clock


def travel_headings(times, xs, ys, window_s=0.5, min_speed=0.3):
    """Direction of travel (radians) at each row, from the motion over the last window_s.

    While slower than min_speed the previous heading is kept (0 before the first move).
    """
    headings = np.zeros(len(times))
    start = 0
    for k in range(len(times)):
        while times[k] - times[start] > window_s:
            start += 1
        dt = times[k] - times[start]
        dx, dy = xs[k] - xs[start], ys[k] - ys[start]
        moving = dt > 0 and np.hypot(dx, dy) / dt >= min_speed
        headings[k] = np.arctan2(dy, dx) if moving else (headings[k - 1] if k else 0.0)
    return headings


def frame_plan(times, settings, focus=None):
    """(log rows to draw, which of them are slow motion).

    One row per seconds_per_frame of log time; if `focus` (a log time) is given, one row per
    slow_seconds_per_frame from slow_before_s before it to slow_after_s after it, with the
    focus row repeated for hold_closest_s.
    """
    if focus is None:
        rows = frame_rows(times, settings["seconds_per_frame"])
        return rows, np.zeros(len(rows), dtype=bool)
    normal, slow = settings["seconds_per_frame"], settings["slow_seconds_per_frame"]
    start, end = max(times[0], focus - settings["slow_before_s"]), min(times[-1], focus + settings["slow_after_s"])
    hold = int(round(settings["hold_closest_s"] * settings["fps"]))
    wanted = np.concatenate([np.arange(times[0], start, normal), np.arange(start, focus, slow),
                             np.full(hold + 1, focus), np.arange(focus + slow, end, slow),
                             np.append(np.arange(end, times[-1], normal), times[-1])])
    rows = np.minimum(np.searchsorted(times, wanted), len(times) - 1)
    return rows, (wanted >= start) & (wanted < end)


def view_azimuth(xs, ys):
    """matplotlib azimuth (degrees) of a viewer behind the overall travel from the first to the last point."""
    return float(np.degrees(np.arctan2(ys[-1] - ys[0], xs[-1] - xs[0]))) + 180


def modes_at(times, controller_times, controller_modes):
    """The controller's mode at each trace time (its latest log row at or before that time)."""
    index = np.searchsorted(controller_times, times, side="right") - 1
    return [controller_modes[max(i, 0)] for i in index]


def clipped_box_faces(box, window, top):
    """Faces of a building cut to the square view window and to height `top` (no faces if outside).

    matplotlib does not clip 3D polygons to the axes, so buildings are cut here.
    """
    part = Polygon(footprint_corners(box)).intersection(window)
    if part.is_empty or part.geom_type != "Polygon":
        return []
    ring = list(part.exterior.coords)[:-1]
    height = min(box["size"][2], top)
    faces = [[(x, y, 0) for x, y in ring], [(x, y, height) for x, y in ring]]
    for (x1, y1), (x2, y2) in zip(ring, ring[1:] + ring[:1]):
        faces.append([(x1, y1, 0), (x2, y2, 0), (x2, y2, height), (x1, y1, height)])
    return faces


def quadrotor_faces(centre, heading, scale):
    """A simple quadrotor: two crossed arms and four rotor discs, turned to `heading`."""
    arm, rotor, thick = 0.18 * scale, 0.09 * scale, 0.02 * scale
    cx, cy, cz = centre
    faces = []
    for k in range(4):
        angle = heading + np.pi / 4 + k * np.pi / 2
        hub = (cx + arm * np.cos(angle), cy + arm * np.sin(angle))
        side = (-np.sin(angle) * thick, np.cos(angle) * thick)
        faces.append([(cx + side[0], cy + side[1], cz), (hub[0] + side[0], hub[1] + side[1], cz),
                      (hub[0] - side[0], hub[1] - side[1], cz), (cx - side[0], cy - side[1], cz)])
        ring = np.linspace(0, 2 * np.pi, 13)[:-1]
        faces.append([(hub[0] + rotor * np.cos(a), hub[1] + rotor * np.sin(a), cz + thick) for a in ring])
    return faces


# ---- drawing ----

def load_run(folder, boxes):
    rows = walking_rows(folder)
    run = {name: column(rows, name) for name in
           ("walk_time", "webots_time", "person_x", "person_y", "drone_x", "drone_y", "drone_z",
            "drone_margin", "dist_nearest_building", "dist_horizontal_to_person")}
    controller = read_csv_rows(folder / "controller.csv")
    run["mode"] = modes_at(run["webots_time"], column(controller, "controller_time"),
                           [row["mode"] for row in controller])
    run["visible"] = run["drone_margin"] > 0
    run["clock"] = hidden_clock(run["walk_time"], run["visible"])
    run["heading"] = travel_headings(run["walk_time"], run["drone_x"], run["drone_y"])
    # Logged since contact tracking was added; computed the same way for older runs.
    run["nearest"] = [row["nearest_building"] if "nearest_building" in row else
                      nearest_obstacle((float(row["drone_x"]), float(row["drone_y"]), float(row["drone_z"])), boxes)[1]
                      for row in rows]
    run["too_close"] = run["dist_nearest_building"] < TRACKING_SAFE_MARGIN_M
    return run


def build_animation(folder, scene, score, settings, still=False):
    """(figure, draw_frame(n), log rows of the frames, run data); nothing is written.

    still=True: for a single picture (no playback-speed label).
    """
    boxes = {box["name"]: box for box in scene["obstacles"]}
    run = load_run(folder, scene["obstacles"])
    closest = int(np.argmin(run["dist_nearest_building"]))
    too_close = run["too_close"][closest]
    rows, slow = frame_plan(run["walk_time"], settings, run["walk_time"][closest] if too_close else None)
    fig, s = plotting.new_empty_figure(size=(8, 7))
    ax = fig.add_subplot(1, 1, 1, projection="3d", computed_zorder=False)
    ax.set_xlabel("x (east) [m]")
    ax.set_ylabel("y (north) [m]")
    ax.set_zlabel("height [m]")
    half, top = settings["view_half_width_m"], settings["view_height_m"]
    ax.set_box_aspect((2 * half, 2 * half, top))
    mode_colour = {"follow": s["ok"], "reacquire": s["fail"]}

    ground = Poly3DCollection([], facecolor=s["grid"], edgecolor="none", zorder=1)
    buildings = Poly3DCollection([], facecolor=s["building"], edgecolor=s["ink_soft"], linewidth=0.5,
                                 alpha=0.55, zorder=2)
    drone_model = Poly3DCollection([], facecolor=s["drone"], edgecolor=s["ink"], linewidth=0.4, zorder=30)
    trail = Line3DCollection([], linewidths=2.2, zorder=20)
    for artist in (ground, buildings, trail):
        ax.add_collection3d(artist, autolim=False)
    person_trail, = ax.plot([], [], [], color=s["target"], linewidth=1.4, alpha=0.7, zorder=19)
    person, = ax.plot([], [], [], color=s["target"], linewidth=5, solid_capstyle="round", zorder=25)
    sight, = ax.plot([], [], [], linewidth=1.4, zorder=24)
    ax.add_collection3d(drone_model, autolim=False)
    wall_line, = ax.plot([], [], [], color=s["fail"], linewidth=2.5, zorder=31)
    wall_label = ax.text(0, 0, 0, "", color=s["ink"], fontsize=s["font_size"], fontweight="bold", zorder=32,
                         bbox={"facecolor": "white", "edgecolor": s["fail"], "alpha": 0.9, "pad": 2})
    closest_mark, = ax.plot([], [], [], "X", color=s["fail"], markersize=13, markeredgecolor=s["ink"], zorder=33)
    speed = fig.text(0.98, 0.965, "", ha="right", fontsize=s["font_size"], color=s["ink_soft"], visible=not still)

    outcome = "satisfies the rule" if score["failed_parts"] == "none" else f"violates {score['failed_parts']}"
    fig.suptitle(f"Run {int(scene['run'])} (seed {scene['seed']}): {outcome}, "
                 f"rho = {float(score['robustness']):.2f}", x=0.02, ha="left")
    texts = {key: ax.text2D(x, y, "", transform=ax.transAxes, fontsize=s["font_size"], ha=ha, family="monospace")
             for key, x, y, ha in (("time", 0.02, 0.97, "left"), ("mode", 0.98, 0.97, "right"),
                                   ("clock", 0.98, 0.93, "right"), ("d_o", 0.02, 0.93, "left"),
                                   ("d_h", 0.02, 0.89, "left"), ("s", 0.02, 0.85, "left"))}
    plotting.note(fig, f"Purple: drone, drawn {settings['model_scale']:.0f}x life size, pointing along its travel. "
                       "Green: the moving target and its path. Drone trail and sight line blue while it sees the "
                       f"target, orange while a building hides it. Red: drone and building closer than "
                       f"{TRACKING_SAFE_MARGIN_M} m (X: closest approach).", s)
    ax.view_init(elev=settings["elevation_deg"], azim=view_azimuth(run["person_x"], run["person_y"]))

    def draw_frame(frame_number):
        row = rows[min(frame_number, len(rows) - 1)]
        drone = np.array([run["drone_x"][row], run["drone_y"][row], run["drone_z"][row]])
        walker = np.array([run["person_x"][row], run["person_y"][row]])
        centre = (drone[:2] + walker) / 2
        window = square(centre[0] - half, centre[1] - half, centre[0] + half, centre[1] + half)
        ax.set_xlim(centre[0] - half, centre[0] + half)
        ax.set_ylim(centre[1] - half, centre[1] + half)
        ax.set_zlim(0, top)
        ground.set_verts([[(x, y, 0) for x, y in list(window.exterior.coords)[:-1]]])
        d_o, danger, nearest_name = run["dist_nearest_building"][row], run["too_close"][row], run["nearest"][row]
        faces, colours = [], []
        for box in boxes.values():
            box_faces = clipped_box_faces(box, window, top)
            faces += box_faces
            colours += [s["fail"] if danger and box["name"] == nearest_name else s["building"]] * len(box_faces)
        buildings.set_verts(faces)
        buildings.set_facecolor(colours)

        first = np.searchsorted(run["walk_time"], run["walk_time"][row] - settings["trail_s"])
        points = np.column_stack([run["drone_x"], run["drone_y"], run["drone_z"]])[first:row + 1]
        trail.set_segments(np.stack([points[:-1], points[1:]], axis=1) if len(points) > 1 else [])
        trail.set_color([s["ok"] if seen else s["fail"] for seen in run["visible"][first + 1:row + 1]])
        person_trail.set_data_3d(run["person_x"][first:row + 1], run["person_y"][first:row + 1],
                                 np.zeros(row + 1 - first))
        person.set_data_3d([walker[0]] * 2, [walker[1]] * 2, [0, settings["person_height_m"]])
        visible = run["visible"][row]
        sight.set_data_3d([drone[0], walker[0]], [drone[1], walker[1]], [drone[2], 1.0])
        sight.set_color(s["ok"] if visible else s["fail"])
        sight.set_linestyle("-" if visible else (0, (3, 3)))
        drone_model.set_verts(quadrotor_faces(drone, run["heading"][row], settings["model_scale"]))
        drone_model.set_facecolor(s["fail"] if danger else s["drone"])
        if danger:
            wall = closest_point_on_box(drone, boxes[nearest_name])
            wall_line.set_data_3d([drone[0], wall[0]], [drone[1], wall[1]], [drone[2], wall[2]])
            wall_label.set_position_3d((wall[0], wall[1], wall[2] + 2.5))
            wall_label.set_text(f"{d_o:.2f} m")
        else:
            wall_line.set_data_3d([], [], [])
            wall_label.set_text("")
        if too_close and row >= closest:
            closest_mark.set_data_3d([run["drone_x"][closest]], [run["drone_y"][closest]], [run["drone_z"][closest]])
        speed.set_text("slow motion: real time" if slow[min(frame_number, len(rows) - 1)] else "4x real time")

        mode, clock = run["mode"][row], run["clock"][row]
        texts["time"].set_text(f"t = {run['walk_time'][row]:5.1f} s")
        texts["mode"].set_text(f"Mode: {mode.capitalize()}")
        texts["mode"].set_color(mode_colour.get(mode, s["ink_soft"]))
        texts["clock"].set_text(f"hidden c = {clock:4.1f} s (limit {TRACKING_MAX_HIDDEN_S})")
        texts["clock"].set_color(s["fail"] if clock > TRACKING_MAX_HIDDEN_S else s["ink"])
        d_h = run["dist_horizontal_to_person"][row]
        texts["d_o"].set_text(f"to building d_o = {d_o:5.2f} m (>= {TRACKING_SAFE_MARGIN_M})")
        texts["d_o"].set_color(s["fail"] if danger else s["ink"])
        texts["d_h"].set_text(f"to target   d_h = {d_h:5.1f} m (<= {TRACKING_MAX_DISTANCE_M})")
        texts["d_h"].set_color(s["fail"] if d_h > TRACKING_MAX_DISTANCE_M else s["ink"])
        texts["s"].set_text(f"visibility  s   = {run['drone_margin'][row]:5.2f} m")

    fig.subplots_adjust(left=0, right=1, top=0.94, bottom=0.05)
    return fig, draw_frame, rows, run


def make_animation(folder, scene, score, out_path, settings):
    fig, draw_frame, rows, _ = build_animation(folder, scene, score, settings)
    total_frames = len(rows) + settings["hold_end_s"] * settings["fps"]
    return write_mp4(fig, out_path, total_frames, draw_frame, settings["fps"])


def main():
    config = default_config()
    settings = animation_settings()
    args = sys.argv[1:]
    batch = args.pop(0) if args and not args[0].isdigit() else DEFAULT_BATCH
    out_dir = config["results"] / "tracking" / batch
    scores = {row["run"]: row for row in read_csv_rows(out_dir / "robustness.csv")}
    for run in [int(arg) for arg in args] or DEFAULT_RUNS:
        name = f"run_{run:03d}"
        folder = out_dir / "runs" / name
        mp4_path = make_animation(folder, read_json(folder / "scene.json"), scores[name],
                                  config["media_dir"] / f"tracking_3d_{batch}_{name}.mp4", settings)
        print(mp4_path, mp4_to_gif(mp4_path, settings["gif_width_px"]))


if __name__ == "__main__":
    main()
