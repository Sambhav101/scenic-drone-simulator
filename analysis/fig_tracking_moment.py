"""One moment of run 15 (the drone pressed against a wall after the person turned a corner),
as Webots filmed it and as the 3D log animation draws it.

Run from the project root:   ./venv/bin/python -m analysis.fig_tracking_moment
Reads:  results/tracking/videos/runs/run_015/frames/ (the Webots recording, far camera),
        results/tracking/baseline/runs/run_015/ and robustness.csv (the logs)
Writes: results/figures/tracking_moment_webots.png, results/figures/tracking_moment_3d.png

The recording is a re-flight of baseline run 15 with the camera on; it gives the
same robustness as the baseline run (results/tracking/videos/robustness.csv).
"""

import numpy as np
from PIL import Image

from analysis import plotting
from analysis.anim_tracking_3d import animation_settings, build_animation
from analysis.config import default_config
from analysis.data_io import read_csv_rows
from drone.scene_io import read_json

RUN = "run_015"
TIME_STEP_S = 0.008         # basicTimeStep of drone/worlds/city*.wbt
WALK_TIME_S = 48.0          # the closest approach to the wall is at 48.4 s
# DESIGN CHOICE: crop of the 1996 x 1076 Webots frame that holds the drone, the wall and
# the person at this moment (chosen by looking at the frame).
CROP_PX = (380, 120, 1500, 900)
DRONE_PX, PERSON_PX = (333, 241), (887, 545)     # where they are in the crop (looked up the same way)
# The pixels above belong to the recording made from this camera place; stop if it changed.
CAMERA_POSITION = [-11.064023451330424, 105.0836020947931, 50.0]


def webots_frame(config, walk_start_s):
    folder = config["results"] / "tracking" / "videos" / "runs" / RUN / "frames"
    video = read_json(folder / "video_settings.json")
    if video.get("camera_position") != CAMERA_POSITION:
        raise ValueError("the recording was made from another camera place: look up CROP_PX and the arrows again")
    seconds_per_frame = video["steps_per_frame"] * TIME_STEP_S
    frame = round((walk_start_s + WALK_TIME_S) / seconds_per_frame)
    return Image.open(folder / f"frame_{frame:05d}.jpg").crop(CROP_PX)


def main():
    config = default_config()
    out_dir = config["results"] / "tracking" / "baseline"
    folder = out_dir / "runs" / RUN
    summary = read_json(folder / "summary.json")
    figures = config["figures_dir"]
    figures.mkdir(parents=True, exist_ok=True)
    picture = webots_frame(config, summary["walk_start_s"])
    fig, ax, s = plotting.new_figure(size=(6, 6 * picture.height / picture.width))
    ax.imshow(picture)
    ax.set_axis_off()
    for label, xy, text_xy in (("drone, 0.2 m from the wall", DRONE_PX, (60, 470)),
                               ("person, around the corner", PERSON_PX, (560, 120))):
        ax.annotate(label, xy=xy, xytext=text_xy, color="white", fontsize=s["font_size"] + 1,
                    arrowprops={"arrowstyle": "->", "color": "white", "linewidth": 1.5},
                    bbox={"facecolor": s["ink"], "edgecolor": "none", "alpha": 0.7, "pad": 3})
    fig.subplots_adjust(left=0, right=1, top=1, bottom=0)
    fig.savefig(figures / "tracking_moment_webots.png", dpi=s["dpi"])
    plotting.plt.close(fig)

    scores = {row["run"]: row for row in read_csv_rows(out_dir / "robustness.csv")}
    settings = animation_settings()
    fig, draw_frame, rows, run = build_animation(folder, read_json(folder / "scene.json"), scores[RUN], settings, still=True)
    draw_frame(int(np.searchsorted(run["walk_time"][rows], WALK_TIME_S)))
    fig.savefig(figures / "tracking_moment_3d.png", dpi=plotting.style()["dpi"])
    plotting.plt.close(fig)
    print(figures / "tracking_moment_webots.png", figures / "tracking_moment_3d.png")


if __name__ == "__main__":
    main()
