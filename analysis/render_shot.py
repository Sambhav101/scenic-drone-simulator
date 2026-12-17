"""Rendered 3D replay of a grid-city tracking run (Blender), drawn from the logs.

Run from the project root:   ./venv/bin/python -m analysis.render_shot [batch] [run numbers...] [--still]
Reads:  results/tracking/<batch>/runs/run_NNN/{scene.json, trace.csv, controller.csv}, robustness.csv
        (default: city_L30 runs 17 and 11, the 3 s pursuit lead on the grid city: one success, one failure)
Writes: results/media/render_<batch>_run_NNN.mp4 (and render_<batch>_run_NNN_still.png with --still)

Three steps:
  1. shot(): everything Blender needs, as plain numbers (buildings, ground slabs, and per frame the
     drone, the target, the end of the light beam, the camera and the text of the overlay).
  2. tools/blender_tracking.py (run inside Blender, needs Blender 4.2 or newer) draws the frames.
  3. overlay(): the text panel is drawn on each frame; ffmpeg joins them into an mp4.

No simulator is run: positions, visibility and modes are the logged ones. Picture choices that are
NOT in the simulation: colours, windows, road markings, the dusk light, and the sizes of the drone
(DRONE_SCALE times life size) and the target figure (TARGET_SCALE), enlarged so they can be seen.
The light beam is a picture of the logged line of sight: it ends at the target while the drone sees
it (drone_margin > 0) and at the first wall on the way while it does not.
"""

import functools
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

from analysis.anim_tracking_3d import animation_settings, frame_plan, load_run, travel_headings
from analysis.config import default_config
from analysis.data_io import read_csv_rows
from drone.city_grid import ground_slabs
from drone.geometry import segment_box_entry, segment_hits_box
from drone.scene_io import read_json
from stl_robustness import TRACKING_MAX_DISTANCE_M, TRACKING_MAX_HIDDEN_S, TRACKING_SAFE_MARGIN_M

DEFAULT_BATCH = "city_L30"
DEFAULT_RUNS = (17, 11)
BLENDER = os.environ.get("BLENDER") or shutil.which("blender") or "/Applications/Blender.app/Contents/MacOS/Blender"
BLENDER_SCRIPT = Path(__file__).resolve().parent.parent / "tools" / "blender_tracking.py"
SIGHT_HEIGHT_M = 1.0               # the sight point of the target (drone/follow_planner.py)
DRONE_SCALE = 3.0
TARGET_SCALE = 1.5


def render_settings():
    settings = animation_settings()
    settings.update({
        # DESIGN CHOICE: one frame per 1/12 s at 24 frames/s -> 2x real speed (the matplotlib replays run at 4x;
        # this one is for showing a single flight, so it is slower), real time around a wall approach.
        "seconds_per_frame": 1 / 12,
        "fps": 24,
        "slow_seconds_per_frame": 1 / 24,
        "hold_closest_s": 1.5,
        "hold_end_s": 2.0,
        "width_px": 1280,
        "height_px": 720,
        # Camera: fixed direction per run, moving with the action (a turning camera swung round at corners).
        "camera_distance_m": 46.0,
        "camera_elevations_deg": (50, 55, 60, 66),
        "camera_azimuth_step_deg": 10,
        "camera_blocked_share_ok": 0.03,
        "camera_smooth_s": 2.5,
        "lens_mm": 30.0,
    })
    return settings


# ---- pure helpers (tested in tests/test_render_shot.py) ----

def first_wall_fraction(a, b, boxes):
    """Smallest entry fraction of the segment a -> b over all boxes (None if it is clear)."""
    hits = [f for f in (segment_box_entry(a, b, box) for box in boxes) if f is not None]
    return min(hits) if hits else None


def beam_end(drone, sight_point, visible, boxes):
    """Where the light beam stops: the target's sight point if it is visible, else the first wall on the way
    (the sight point itself if the straight line is clear although the log says hidden)."""
    drone, sight_point = np.asarray(drone, dtype=float), np.asarray(sight_point, dtype=float)
    if visible:
        return sight_point
    fraction = first_wall_fraction(drone, sight_point, boxes)
    return sight_point if fraction is None else drone + fraction * (sight_point - drone)


def smooth_path(times, points, time_constant_s):
    """First-order low-pass of a path over (possibly uneven, possibly repeated) times; starts at the first point."""
    points = np.asarray(points, dtype=float)
    out = points.copy()
    for k in range(1, len(points)):
        gain = 1 - np.exp(-max(times[k] - times[k - 1], 0.0) / time_constant_s)
        out[k] = out[k - 1] + gain * (points[k] - out[k - 1])
    return out


def camera_offset(azimuth_deg, elevation_deg, distance_m):
    azimuth, elevation = np.radians(azimuth_deg), np.radians(elevation_deg)
    return distance_m * np.array([np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth),
                                  np.sin(elevation)])


def blocked_share(focus, subjects, offset, boxes):
    """Share of frames in which a building stands between the camera (focus + offset) and any of the subjects."""
    blocked = 0
    for k in range(len(focus)):
        camera = focus[k] + offset
        blocked += any(segment_hits_box(camera, subject[k], box) for subject in subjects for box in boxes)
    return blocked / len(focus)


def choose_camera(focus, subjects, boxes, settings):
    """(azimuth, elevation, blocked share): the lowest elevation whose best azimuth is blocked in at most
    camera_blocked_share_ok of the frames, else the least blocked view of all."""
    best = None
    for elevation in settings["camera_elevations_deg"]:
        for azimuth in range(0, 360, settings["camera_azimuth_step_deg"]):
            share = blocked_share(focus, subjects, camera_offset(azimuth, elevation, settings["camera_distance_m"]), boxes)
            if best is None or share < best[2]:
                best = (azimuth, elevation, share)
        if best[2] <= settings["camera_blocked_share_ok"]:
            break
    return best


def district_of_building(box, blocks):
    x, y = box["centre"][:2]
    for block in blocks:
        if block["x0"] <= x <= block["x1"] and block["y0"] <= y <= block["y1"]:
            return block["district"]
    return "mid"


def overlay_lines(frame):
    """The three rule read-outs of a frame: [(label, value text, broken?)]."""
    return [("wall distance", f"{frame['d_o']:.2f} m", frame["d_o"] < TRACKING_SAFE_MARGIN_M),
            ("target distance", f"{frame['d_h']:.1f} m", frame["d_h"] > TRACKING_MAX_DISTANCE_M),
            ("out of sight", f"{frame['clock']:.1f} s", frame["clock"] > TRACKING_MAX_HIDDEN_S)]


# ---- step 1: the shot ----

def speed_label(seconds_per_frame, fps):
    speed = seconds_per_frame * fps
    return "real time" if abs(speed - 1) < 0.01 else f"{speed:g}x speed"


def controller_title(follow_settings):
    lead, advance = follow_settings.get("lead_s"), follow_settings.get("advance_radius_m")
    return (f"{lead:g} s pursuit lead" if lead else "Baseline controller") + (" + corner advance" if advance else "")


def shot(folder, scene, score, settings):
    if "city" not in scene:
        raise ValueError(f"{folder}: render_shot draws grid-city runs only (scene.json has no 'city' plan)")
    boxes = scene["obstacles"]
    run = load_run(folder, boxes)
    closest = int(np.argmin(run["dist_nearest_building"]))
    too_close = bool(run["too_close"][closest])
    rows, slow = frame_plan(run["walk_time"], settings, run["walk_time"][closest] if too_close else None)
    hold_frames = int(settings["hold_end_s"] * settings["fps"])
    rows = np.append(rows, np.full(hold_frames, rows[-1]))
    slow = np.append(slow, np.zeros(len(rows) - len(slow), dtype=bool))

    drone = np.column_stack([run["drone_x"], run["drone_y"], run["drone_z"]])[rows]
    target = np.column_stack([run["person_x"], run["person_y"], np.zeros(len(run["person_x"]))])[rows]
    sight = target + [0, 0, SIGHT_HEIGHT_M]
    times = run["walk_time"][rows]
    focus = smooth_path(times, (drone * [1, 1, 0] + target) / 2, settings["camera_smooth_s"])
    azimuth, elevation, share = choose_camera(focus[::6], (drone[::6], sight[::6]), boxes, settings)
    camera = focus + camera_offset(azimuth, elevation, settings["camera_distance_m"])

    target_heading = travel_headings(run["walk_time"], run["person_x"], run["person_y"])
    frames = []
    for n, row in enumerate(rows):
        visible = bool(run["visible"][row])
        frames.append({
            "t": float(times[n]), "drone": drone[n].tolist(), "drone_heading": float(run["heading"][row]),
            "target": target[n].tolist(), "target_heading": float(target_heading[row]), "visible": visible,
            "beam_end": beam_end(drone[n], sight[n], visible, boxes).tolist(),
            "mode": run["mode"][row], "d_o": float(run["dist_nearest_building"][row]),
            "d_h": float(run["dist_horizontal_to_person"][row]), "clock": float(run["clock"][row]),
            "slow": bool(slow[n]), "too_close": bool(run["too_close"][row]), "camera": camera[n].tolist(), "look_at": focus[n].tolist()})
    city = scene["city"]
    return {
        "run": int(scene["run"]), "seed": scene["seed"], "title": controller_title(scene["follow_settings"]),
        "failed_parts": score["failed_parts"], "failed": score["failed_parts"] != "none",
        "walk_s": float(run["walk_time"][-1]), "hold_frames": hold_frames,
        "speed_labels": {"normal": speed_label(settings["seconds_per_frame"], settings["fps"]),
                         "slow": speed_label(settings["slow_seconds_per_frame"], settings["fps"])},
        "closest_m": float(run["dist_nearest_building"][closest]), "closest_t": float(run["walk_time"][closest]),
        "fps": settings["fps"], "size_px": [settings["width_px"], settings["height_px"]], "lens_mm": settings["lens_mm"],
        "camera": {"azimuth_deg": azimuth, "elevation_deg": elevation, "blocked_share": share},
        "drone_scale": DRONE_SCALE, "target_scale": TARGET_SCALE, "city_size_m": city["city_size_m"],
        "buildings": [{"centre": box["centre"], "size": box["size"], "yaw": box["yaw"],
                       "district": district_of_building(box, city["blocks"])} for box in boxes],
        "slabs": [list(slab) for slab in ground_slabs(city)],
        "streets": {"x": city["streets_x"], "y": city["streets_y"]},
        "frames": frames,
    }


# ---- step 3: text overlay and mp4 ----

MODE_LOOK = {"follow": ("FOLLOW", (64, 150, 255, 255)), "reacquire": ("REACQUIRE (target hidden)", (255, 150, 40, 255))}
FONT_FILES = {False: (("/System/Library/Fonts/HelveticaNeue.ttc", 0), ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 0)),
              True: (("/System/Library/Fonts/HelveticaNeue.ttc", 1), ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 0))}


@functools.lru_cache(maxsize=None)
def font(size, bold=False):
    from PIL import ImageFont
    for path, index in FONT_FILES[bold]:
        try:
            return ImageFont.truetype(path, size, index=index)
        except OSError:
            continue
    return ImageFont.load_default(size)


def banner(data, frame, last):
    """(text, failed?) of the bottom banner of a frame, or None: the broken safety rule while it is broken,
    the outcome of the run on the last (held) frames."""
    if data["failed"] and frame["too_close"]:
        return f"{frame['d_o']:.2f} m from the wall: closer than {TRACKING_SAFE_MARGIN_M} m, safety rule broken", True
    if not last:
        return None
    if data["failed"]:
        return f"Rule broken ({data['failed_parts']}): closest approach {data['closest_m']:.2f} m", True
    return f"All three rules held for the whole {data['walk_s']:.0f} s walk", False


def overlay(image, data, frame, last):
    """Draw the text panel on one rendered frame (a PIL image, changed in place)."""
    from PIL import ImageDraw
    draw = ImageDraw.Draw(image, "RGBA")
    width, height = image.size
    white, soft, red, panel = (255, 255, 255, 255), (205, 210, 220, 255), (255, 96, 80, 255), (10, 14, 24, 190)
    mode_text, mode_colour = MODE_LOOK.get(frame["mode"], (frame["mode"].upper(), soft))

    draw.rounded_rectangle((24, 24, 372, 262), 14, fill=panel)
    draw.text((44, 38), data["title"], font=font(24, True), fill=white)
    draw.text((44, 70), f"grid city scene {data['seed']}   t = {frame['t']:4.1f} s", font=font(17), fill=soft)
    draw.rounded_rectangle((44, 102, 352, 136), 8, fill=mode_colour)
    draw.text((198, 119), mode_text, font=font(17, True), fill=(10, 14, 24, 255), anchor="mm")
    for k, (label, value, broken) in enumerate(overlay_lines(frame)):
        y = 150 + 26 * k
        draw.text((44, y), label, font=font(17), fill=soft)
        draw.text((352, y), value + ("  rule broken" if broken else ""), font=font(17, True), fill=red if broken else white,
                  anchor="ra")
    draw.text((44, 232), "light: white = sees the target, red = view blocked", font=font(13), fill=soft)
    if not last:                                    # the last frames are a held picture: no playback speed
        draw.text((width - 28, 30), data["speed_labels"]["slow" if frame["slow"] else "normal"], font=font(17), fill=soft,
                  anchor="ra")

    note = banner(data, frame, last)
    if note:
        draw.rounded_rectangle((width / 2 - 330, height - 84, width / 2 + 330, height - 40), 10,
                               fill=(170, 30, 20, 230) if note[1] else (20, 110, 70, 230))
        draw.text((width / 2, height - 62), note[0], font=font(19, True), fill=white, anchor="mm")


def run_blender(shot_path, frames_dir, only_frame=None):
    command = [BLENDER, "-b", "--factory-startup", "-P", str(BLENDER_SCRIPT), "--", str(shot_path), str(frames_dir)]
    if only_frame is not None:
        command += ["--frame", str(only_frame)]
    subprocess.run(command, check=True, stdout=subprocess.DEVNULL)


def finished_frame(data, frames_dir, n):
    """Rendered frame n with its text panel, as a PIL image."""
    from PIL import Image
    image = Image.open(frames_dir / f"frame_{n:04d}.png").convert("RGB")
    overlay(image, data, data["frames"][n], last=n >= len(data["frames"]) - data["hold_frames"])
    return image


def write_mp4(data, frames_dir, out_path):
    """Overlay every rendered frame and send it straight to ffmpeg (no second set of image files)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    width, height = data["size_px"]
    encoder = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                "-s", f"{width}x{height}", "-framerate", str(data["fps"]), "-i", "-", "-c:v", "libx264",
                                "-pix_fmt", "yuv420p", "-crf", "18", "-movflags", "+faststart", str(out_path)],
                               stdin=subprocess.PIPE)
    try:
        for n in range(len(data["frames"])):
            encoder.stdin.write(finished_frame(data, frames_dir, n).tobytes())
    finally:
        encoder.stdin.close()
        status = encoder.wait()
    if status != 0:
        raise RuntimeError(f"ffmpeg failed writing {out_path}")
    return out_path


def still_frame(data):
    """The frame for a single picture: the closest wall approach of a failed run, else the middle of the run."""
    if data["failed"]:
        return int(np.argmin([abs(frame["t"] - data["closest_t"]) for frame in data["frames"]]))
    return len(data["frames"]) // 2


def render_run(config, batch, run, settings, still=False, work_dir=None):
    """Render one run. Frames go to work_dir (kept), or to a temporary folder that is removed afterwards."""
    folder = config["results"] / "tracking" / batch / "runs" / f"run_{run:03d}"
    scores = {row["run"]: row for row in read_csv_rows(config["results"] / "tracking" / batch / "robustness.csv")}
    data = shot(folder, read_json(folder / "scene.json"), scores[folder.name], settings)
    work = Path(work_dir or tempfile.mkdtemp(prefix=f"render_{batch}_{run:03d}_"))
    work.mkdir(parents=True, exist_ok=True)
    try:
        shot_path = work / "shot.json"
        shot_path.write_text(json.dumps(data))
        name = f"render_{batch}_run_{run:03d}"
        if still:
            n = still_frame(data)
            run_blender(shot_path, work, only_frame=n)
            out = config["media_dir"] / f"{name}_still.png"
            finished_frame(data, work, n).save(out)
            return out
        run_blender(shot_path, work)
        return write_mp4(data, work, config["media_dir"] / f"{name}.mp4")
    finally:
        if work_dir is None:
            shutil.rmtree(work, ignore_errors=True)


def main(argv):
    still = "--still" in argv
    words = [word for word in argv if not word.startswith("--")]
    batch = words[0] if words else DEFAULT_BATCH
    runs = [int(word) for word in words[1:]] or DEFAULT_RUNS
    config, settings = default_config(), render_settings()
    for run in runs:
        print(render_run(config, batch, run, settings, still))


if __name__ == "__main__":
    main(sys.argv[1:])
