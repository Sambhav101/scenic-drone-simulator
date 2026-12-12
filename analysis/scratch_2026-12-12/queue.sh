#!/bin/bash
# wait for the v1_full batch (in the worktree) to end, then run the variant jobs one after another
cd /Users/sambhav/projects/scenic-drone-simulator
while pgrep -f "Webots.app/Contents/MacOS/webots" >/dev/null; do sleep 10; done
for name in v1c_brake_only v2_predict v1d_slew3 v1b_filter; do
  mkdir -p results/tracking/$name/logs
  DRONE_JOB_FILE=drone/jobs/tracking_$name.json tools/run_webots.sh drone/worlds/city.wbt 1200 results/tracking/$name/logs/run >/dev/null 2>&1
  ./venv/bin/python -m analysis.score_tracking results/tracking/$name > results/tracking/$name/score.txt 2>&1
  echo "$name done $(date +%T)" >> /private/tmp/claude-501/s/105780584847/scratchpad/queue.log
done
echo ALLDONE >> /private/tmp/claude-501/s/105780584847/scratchpad/queue.log
