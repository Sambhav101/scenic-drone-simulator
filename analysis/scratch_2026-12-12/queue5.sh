#!/bin/bash
cd /Users/sambhav/projects/scenic-drone-simulator/../scenic-run-v1
for name in r29 r37 r44; do
  mkdir -p results/tracking/$name/logs
  DRONE_JOB_FILE=drone/jobs/tracking_$name.json tools/run_webots.sh drone/worlds/city.wbt 2000 results/tracking/$name/logs/run >/dev/null 2>&1
  ./venv/bin/python -m analysis.score_tracking results/tracking/$name > results/tracking/$name/score.txt 2>&1
  echo "$name done $(date +%T)" >> /private/tmp/claude-501/s/105780584847/scratchpad/queue5.log
done
echo ALLDONE >> /private/tmp/claude-501/s/105780584847/scratchpad/queue5.log
