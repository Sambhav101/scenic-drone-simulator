#!/bin/bash
# Turn the frames saved by drone/video.py into an mp4.
# Usage: tools/frames_to_video.sh FRAMES_FOLDER OUT.mp4
# 20 frames per second; frames are 1/5 s of flight apart, so the video plays at 4x real speed.
set -eu
frames="$1"; out="$2"
ffmpeg -y -loglevel error -framerate 20 -i "$frames/frame_%05d.jpg" \
    -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -c:v libx264 -pix_fmt yuv420p "$out"
echo "wrote $out"
