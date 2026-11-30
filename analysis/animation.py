"""Shared pieces of the animated figures (analysis/anim_drone_3d.py, analysis/anim_tracking_3d.py):
which log rows become frames, writing the mp4, and a small GIF copy. Needs ffmpeg.
"""

import subprocess

import numpy as np
from matplotlib.animation import FFMpegWriter

from analysis import plotting


def frame_rows(times, seconds_per_frame):
    """Log rows to draw: one every seconds_per_frame of logged time, plus the last row."""
    wanted = np.arange(times[0], times[-1], seconds_per_frame)
    rows = np.searchsorted(times, wanted)
    return np.unique(np.append(rows, len(times) - 1))


def write_mp4(fig, path, total_frames, draw_frame, fps, dpi=110):
    """Draw frames 0 .. total_frames-1 with draw_frame(n) and save them as an H.264 mp4."""
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = FFMpegWriter(fps=fps, codec="libx264",
                          extra_args=["-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "23"])
    with writer.saving(fig, str(path), dpi=dpi):
        for frame_number in range(total_frames):
            draw_frame(frame_number)
            writer.grab_frame()
    plotting.plt.close(fig)
    return path


def mp4_to_gif(mp4_path, width_px):
    """Small GIF next to the mp4 (same frames, scaled down, 10 frames/s)."""
    gif_path = mp4_path.with_suffix(".gif")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp4_path), "-vf",
                    f"fps=10,scale={width_px}:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse",
                    str(gif_path)], check=True)
    return gif_path
