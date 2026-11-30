#!/bin/bash
# Record the videos with the new looks (asphalt floor, outlined buildings; wooden
# floor for the vacuum). Run from anywhere:  bash tools/make_new_videos.sh
# Drone: seeds 1007 (delivered), 1000 (crash), 1001/1014/1021 (straight line hits a
#        building, curved path missed it) -> results/drone/videos/direct/new_look_seed_<seed>.mp4
# Vacuum: seed 44, 4 toys, create_video.wbt -> results/vacuum/movie_run_v2/vacuum_run_webots.mp4
# Webots opens a window and must stay open until each part finishes.
set -eu
cd "$(dirname "$0")/.."
mkdir -p results/drone/videos/direct/logs results/vacuum/movie_run_v2/logs

echo "== drone (5 flights, about 10-20 minutes) =="
DRONE_JOB_FILE=drone/jobs/new_look_videos.json WEBOTS_EXTRA_FLAGS="" \
    tools/run_webots.sh drone/worlds/city_video.wbt 3600 results/drone/videos/direct/logs/new_look
cat drone/jobs/new_look_videos.error.txt 2>/dev/null || true
for seed in 1007 1000 1001 1014 1021; do
    frames=results/drone/videos/direct/new_look/flights/flight_$seed/frames
    [ -d "$frames" ] && tools/frames_to_video.sh "$frames" results/drone/videos/direct/new_look_seed_$seed.mp4
done
cat results/drone/videos/direct/new_look/flights.csv

echo "== vacuum (1 episode) =="
./venv/bin/python vacuum/run_sweep.py results/vacuum/movie_run_v2/config.json results/vacuum/movie_run_v2/logs \
    --render --world vacuum/worlds/create_video.wbt
ls -la results/vacuum/movie_run_v2/
