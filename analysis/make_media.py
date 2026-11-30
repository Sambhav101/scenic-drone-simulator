"""Copy the existing videos into results/media/ and make small GIFs with ffmpeg.

Run from the project root:   ./venv/bin/python -m analysis.make_media
Reads:  results/vacuum/vacuum_run.mp4,
        results/drone/videos/direct/{success_seed_1007,crash_seed_1000}.mp4
Writes: results/media/*.mp4 (unchanged copies), *_brightened.mp4, *.gif
The originals are never touched.
"""

import shutil
import subprocess

from analysis.config import default_config


def run_ffmpeg(arguments):
    """Run ffmpeg quietly; stop with an error if it fails."""
    subprocess.run(["ffmpeg", "-v", "error", "-y"] + arguments, check=True)


def brighten(source, target):
    """A brightened copy of a dim video.

    DESIGN CHOICE: gamma 1.8 and contrast 1.15 (ffmpeg's `eq` filter). Gamma
    lifts the dark and middle tones without burning the light ones; 2.2
    looked washed out, 1.8 keeps the checkered floor visible. This changes
    how the video LOOKS only; it is labelled "brightened" in the file name.
    """
    run_ffmpeg(["-i", str(source), "-vf", "eq=gamma=1.8:contrast=1.15",
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", str(target)])


def make_gif(source, target, width, fps):
    """A small GIF of a whole video.

    DESIGN CHOICE: 400 px wide, 8 frames per second, with a colour palette
    made from the video itself (ffmpeg palettegen/paletteuse) - small enough
    to embed in slides or a web page, same playing time as the mp4.
    """
    filters = (f"fps={fps},scale={width}:-1:flags=lanczos,split[a][b];"
               "[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4")
    run_ffmpeg(["-i", str(source), "-filter_complex", filters, str(target)])


def main():
    config = default_config()
    media = config["media_dir"]
    media.mkdir(parents=True, exist_ok=True)
    for name, source in config["media_sources"].items():
        copy = media / f"{name}.mp4"
        shutil.copyfile(source, copy)
        gif_source = copy
        if name == "vacuum_run":
            bright = media / "vacuum_run_brightened.mp4"
            brighten(copy, bright)
            gif_source = bright
        gif = media / f"{gif_source.stem}.gif"
        make_gif(gif_source, gif, width=400, fps=8)
        print(copy.name, "->", gif.name)


if __name__ == "__main__":
    main()
