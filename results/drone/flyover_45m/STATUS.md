# Fly-over route (45 m) batch: 30 of 30 flown

Kept as the comparison for the direct-route batch in `results/drone/direct/`. Moved here from
`results/drone/` unchanged (flights/, flights.csv, logs/); only the paths in this file were updated.
In this table `crashed` means "a contact point on an obstacle at any time" (the direct batch calls that `touched`).

Run on 2026-11-21, Webots R2025a + Scenic 3.1.1, fast mode, no rendering. Random sampling only.
Job: `drone/jobs/batch_flyover_45m.json` (scenario `city_drone.scenic`, `numBuildings` 6, `routeMode` flyover,
seeds 1000-1029 = 1000 + flight number). One Webots launch, 2120 s wall-clock in total,
Webots quit by itself with exit code 0.

Counts, straight from `flights.csv`:

| | |
|---|---|
| Flights | 30 |
| Arrived (within 1 m of the goal at any time) | 30 |
| Crashed (contact point on an obstacle) | 0 |
| Came within 1/2 m of an obstacle (centre distance) | 0 |
| Centre within 1/6 m of an obstacle | 0 |
| End reason | `arrived` for all 30 (15 s after first arrival) |
| Smallest distance to an obstacle | 0.759 m (flight 9, a building wall); 0.796 m in the other 29 (balcony slab) |
| Smallest distance to the goal | 0.108 m in every flight |
| First arrival | 82-120 s (median 99 s) |
| Simulated duration | 97-135 s (median 114 s) |
| Wall-clock per flight | 45-83 s (median 68 s); noisy, another Webots was running |

Read this with `drone/AUTOPILOT.md` ("What the random batch showed"): the baseline flies over
every building, so random scenes almost never trouble it. 30 identical-looking successes are
the real result, not a bug in the logging: the closest approach differs by flight only in the
5th decimal because the last part of every flight is the same slow descent onto the same
shape of balcony.

Files:

- `flights.csv` - one row per flight.
- `flights/flight_NNN/scene.json` - obstacle boxes (centre, size, yaw), goal, drone start,
  seed, scenario parameters, limits used, sampling tries.
- `flights/flight_NNN/trace.csv` - one row per 8 ms step (columns: `checkpoints/cp5_logging/STATUS.md`).
- `flights/flight_NNN/summary.json` - end-of-flight facts; its presence marks the flight as done.
- `logs/batch_run1.*` - Webots output.

Resume or extend: raise `num_flights` in the job file and run the same command again; flights
with a `summary.json` are skipped.

    DRONE_JOB_FILE=$PWD/drone/jobs/batch_flyover_45m.json tools/run_webots.sh drone/worlds/city.wbt 5400 results/drone/flyover_45m/logs/batch_run2

(Flights flown now would get the newer summary columns and the newer crash stop rule.)

## Videos (`results/drone/videos/flyover_45m/`)

Frames saved with `exportImage` every 1/5 s of flight, camera following the drone from 12 m,
joined with `tools/frames_to_video.sh` (20 frames/s, so 4x real speed). Rendering on
(`WEBOTS_EXTRA_FLAGS="--minimize"`), world `drone/worlds/city_video.wbt`.

- `success_seed_1004.mp4` (24 s) - batch flight 4 flown again. Same result as in the batch to
  all printed digits (closest 0.7959 m, 97.088 s).
- `margin_violation_seed_2089.mp4` - **not from the random batch and not a crash.** Seed picked
  with `tools/find_blocked_seed.py` because the drone starts next to a wall. It climbs past
  the wall at 0.24 m (centre distance; under 1/2 m for the first 23 s), touches nothing, and
  delivers. No crash video exists because no scene has produced a crash.
- `near_wall_starts/` - three such hand-picked seeds flown without video (2089, 2261, 3192):
  closest 0.240, 0.296, 0.284 m; all arrived, none touched.
- `predicted_blocked_seeds_*.json` - output of the offline scan (seeds 1000-1029: 0 of 30;
  2000-3999: 9 of 2000; 4000-11999: 46 of 8000).
- The frame folders (about 55 MB each) are kept next to each flight's files.

Not checked: nobody watched the two videos from start to end; three frames of the first and one of the second were
looked at (drone visible, camera follows, ends over the balcony slab).
