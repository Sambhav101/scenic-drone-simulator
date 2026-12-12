#!/bin/bash
cd /Users/sambhav/projects/scenic-drone-simulator
until grep -q "base ALLDONE" /private/tmp/claude-501/s/105780584847/scratchpad/famq.log 2>/dev/null; do sleep 20; done
name=fam_narrow_base
mkdir -p results/tracking/$name/logs
DRONE_JOB_FILE=drone/jobs/tracking_$name.json tools/run_webots.sh drone/worlds/city.wbt 4000 results/tracking/$name/logs/run >/dev/null 2>&1
./venv/bin/python -m analysis.score_tracking results/tracking/$name > results/tracking/$name/score.txt 2>&1
echo "$name done $(date +%T)" >> /private/tmp/claude-501/s/105780584847/scratchpad/famq.log
