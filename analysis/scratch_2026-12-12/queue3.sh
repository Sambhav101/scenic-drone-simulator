#!/bin/bash
cd /Users/sambhav/projects/scenic-drone-simulator
for name in g1_n1p5_r4 g2_n1p0_r6 g3_n2p0_r4; do
  mkdir -p results/tracking/$name/logs
  DRONE_JOB_FILE=drone/jobs/tracking_$name.json tools/run_webots.sh drone/worlds/city.wbt 1200 results/tracking/$name/logs/run >/dev/null 2>&1
  ./venv/bin/python -m analysis.score_tracking results/tracking/$name > results/tracking/$name/score.txt 2>&1
  echo "$name done $(date +%T)" >> /private/tmp/claude-501/s/105780584847/scratchpad/queue3.log
done
echo ALLDONE >> /private/tmp/claude-501/s/105780584847/scratchpad/queue3.log
