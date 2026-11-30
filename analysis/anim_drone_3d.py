"""Animated 3D plot: the drone flying through its city, drawn from the logs.

Run from the project root:   ./venv/bin/python -m analysis.anim_drone_3d
Reads:  results/drone/direct/flights/flight_NNN/{scene.json, trace.csv}, results/drone/direct/robustness.csv
Writes: results/media/drone_3d_seed_<seed>.mp4 and .gif (one per flight in config "animation_flights")

No simulator is run: every frame is the logged position (trace.csv) over the
sampled buildings (scene.json). Needs ffmpeg.
"""

import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from analysis import plotting
from analysis.animation import frame_rows, mp4_to_gif, write_mp4
from analysis.config import default_config
from analysis.data_io import as_bool, load_scene, load_trace, read_csv_rows
from analysis.fig_drone_scenes import box_colour, touch_index
from analysis.geometry import box_faces


def animation_settings():
    return {
        # DESIGN CHOICE: one frame per 1/4 s of flight, played at 20 frames/s
        # -> 5x real speed (a 70 s flight is a 14 s video).
        "seconds_per_frame": 0.25,
        "fps": 20,
        # DESIGN CHOICE: hold the last frame 2 s so the ending can be seen.
        "hold_end_s": 2,
        # DESIGN CHOICE: the camera turns slowly (40 degrees over the flight),
        # which makes the 3D layout easier to read than a fixed view.
        "camera_turn_deg": 40,
        "elevation_deg": 26,
        "gif_width_px": 640,
    }


def draw_city(ax, scene, delivery_building, s):
    for box in scene["obstacles"]:
        ax.add_collection3d(Poly3DCollection(box_faces(box), facecolor=box_colour(box, delivery_building, s),
                                             edgecolor=s["ink_soft"], linewidth=0.5, alpha=0.6))
    start, goal = scene["drone_start"]["position"], scene["goal"]
    ax.plot([start[0]], [start[1]], [start[2]], "o", color=s["ink"], markersize=7, label="start", zorder=19)
    ax.plot([goal[0]], [goal[1]], [goal[2]], "*", color=s["ink"], markersize=13, zorder=19,
            markeredgecolor="white", markeredgewidth=0.8, label="goal (1 m above the balcony)")
    ax.set_xlim(-55, 55)
    ax.set_ylim(-55, 55)
    ax.set_zlim(0, 45)
    # True proportions, as in fig_drone_scenes; zoom so the block fills the frame.
    ax.set_box_aspect((110, 110, 45), zoom=1.2)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("height [m]")


def outcome_text(score):
    if as_bool(score["satisfied"]):
        return "delivered"
    where = "the delivery building" if score["hit_group"] == "delivery_building" else "another building"
    return f"crashed into {where}"


def make_animation(config, batch, flight, score, settings):
    scene = load_scene(config, batch, flight)
    trace = load_trace(config, batch, flight)
    rows = frame_rows(trace["sim_time"], settings["seconds_per_frame"])
    touch = touch_index(trace)

    fig, s = plotting.new_empty_figure(size=(8, 6.4))
    # DESIGN CHOICE: no automatic depth sorting; the path and the drone are drawn
    # last (on top), so a building in front never hides them. Buildings are see-through.
    ax = fig.add_subplot(1, 1, 1, projection="3d", computed_zorder=False)
    draw_city(ax, scene, score["delivery_building"], s)
    colour = s["ok"] if as_bool(score["satisfied"]) else s["fail"]
    path, = ax.plot([], [], [], color=colour, linewidth=2.5, label="flown path", zorder=20)
    drone, = ax.plot([], [], [], "o", color=colour, markersize=9, markeredgecolor=s["ink"], label="drone",
                     zorder=21)
    touch_mark, = ax.plot([], [], [], "X", color=s["fail"], markersize=12, markeredgecolor=s["ink"],
                          label="first touch" if touch is not None else None, zorder=22)
    fig.legend(loc="lower left", ncol=5, fontsize=s["font_size"] - 1)
    fig.suptitle(f"Seed {score['seed']}, direct route: {outcome_text(score)}", x=0.02, ha="left")
    status = fig.text(0.02, 0.92, "", fontsize=s["font_size"] - 1, color=s["ink_soft"], family="monospace")

    start, goal = scene["drone_start"]["position"], scene["goal"]
    route_angle = np.degrees(np.arctan2(goal[1] - start[1], goal[0] - start[0]))
    first_azimuth = route_angle - 90 - settings["camera_turn_deg"] / 2

    def draw_frame(frame_number):
        row = rows[min(frame_number, len(rows) - 1)]
        path.set_data_3d(trace["x"][:row + 1], trace["y"][:row + 1], trace["z"][:row + 1])
        drone.set_data_3d([trace["x"][row]], [trace["y"][row]], [trace["z"][row]])
        if touch is not None and row >= touch:
            touch_mark.set_data_3d([trace["x"][touch]], [trace["y"][touch]], [trace["z"][touch]])
        progress = min(frame_number, len(rows) - 1) / max(len(rows) - 1, 1)
        ax.view_init(elev=settings["elevation_deg"], azim=first_azimuth + settings["camera_turn_deg"] * progress)
        status.set_text(f"t = {trace['sim_time'][row]:5.1f} s   height {trace['z'][row]:5.1f} m   "
                        f"nearest building {trace['dist_nearest_obstacle'][row]:5.2f} m   "
                        f"to goal {trace['dist_goal'][row]:5.1f} m")

    total_frames = len(rows) + settings["hold_end_s"] * settings["fps"]
    fig.subplots_adjust(left=0, right=1, top=0.93, bottom=0.08)
    mp4_path = config["media_dir"] / f"drone_3d_seed_{score['seed']}.mp4"
    return write_mp4(fig, mp4_path, total_frames, draw_frame, settings["fps"])


def main():
    config = default_config()
    settings = animation_settings()
    batch = "direct"
    scores = {int(r["flight"]): r for r in read_csv_rows(config["drone_dir"] / batch / "robustness.csv")}
    for flight in config["animation_flights"]:
        mp4_path = make_animation(config, batch, flight, scores[flight], settings)
        print(mp4_path, mp4_to_gif(mp4_path, settings["gif_width_px"]))


if __name__ == "__main__":
    main()
