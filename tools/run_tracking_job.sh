#!/bin/bash
# Fly one tracking job (drone/jobs/tracking_NAME.json) to the end in Webots, then score it.
# Usage: tools/run_tracking_job.sh NAME [TIMEOUT_SECONDS]      (default timeout 14000 s)
# Resumable: a run with a summary.json is skipped, so starting it again continues where it stopped.
set -u
name="$1"; timeout_s="${2:-14000}"
cd "$(dirname "$0")/.." || exit 1
mkdir -p "results/tracking/$name/logs"
DRONE_JOB_FILE="drone/jobs/tracking_$name.json" tools/run_webots.sh drone/worlds/city.wbt "$timeout_s" "results/tracking/$name/logs/run" > /dev/null 2>&1
status=$?
./venv/bin/python -m analysis.score_tracking "results/tracking/$name" > "results/tracking/$name/score.txt" 2>&1
echo "$name finished $(date +%T) (webots exit status $status)"
exit "$status"
