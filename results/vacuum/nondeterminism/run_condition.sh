#!/bin/bash
# Usage: run_condition.sh NAME REPS 'EXTRA_JSON_FIELDS' [ENV=VALUE ...]
# Runs REPS separate Webots launches of the same short episode (seed 44, 0 toys, 1 minute)
# and prints how many distinct trace files (by md5) came out.
set -u
name="$1"; reps="$2"; extra="$3"; shift 3
root="$(cd "$(dirname "$0")" && pwd)"; proj="$(cd "$root/../../.." && pwd)"
for k in $(seq 1 "$reps"); do
  d="$root/$name/rep$k"; mkdir -p "$d"
  [ -f "$d/traces/vacuum_d01_t000_i01.json" ] && continue
  cat > "$d/config.json" <<JSON
{"seed": 44, "iterations": 1, "duration_min": 1, "num_toys_list": [0], "timestep_s": 0.25,
 "output_dir": "$d/traces", "meta_dir": "$d/meta", "skip": [], "movie": null,
 "sleep_before_reload_s": 1 $extra}
JSON
  env "$@" "$proj/venv/bin/python" "$proj/vacuum/run_sweep.py" "$d/config.json" "$d/logs" \
      --launch-timeout 180 --stall-timeout 90 > "$d/driver.log" 2>&1
done
echo "== $name: distinct traces (count md5)"
md5 -q "$root/$name"/rep*/traces/*.json | sort | uniq -c
